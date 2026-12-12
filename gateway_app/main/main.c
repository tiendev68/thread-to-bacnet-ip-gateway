/*
 * P1
 *   1. Init OpenThread host qua RCP UART1 (H2 là radio co-processor).
 *   2. Log EUI64 + radio version đọc được từ RCP để xác nhận kết nối.
 *   3. Điều khiển LED_H2 theo trạng thái Thread (tắt=detached, sáng=attached).
 *   4. Hard-reset H2 qua GPIO21 (CHIP_EN) khi khởi động.
 *
 * esp_rcp_update (tự động nạp firmware H2):
 *   Component espressif__esp_rcp_update đã tích hợp. Luồng:
 *     1. rcp_firmware_update() khởi tạo subsystem + đăng ký error handler.
 *     2. Sau khi OT start, esp_ot_update_rcp_if_different() so sánh version.
 *     3. Nếu khác → nạp firmware H2 từ SPIFFS partition "rcp_fw" → esp_restart().
 *     4. Nếu khớp → mark verified + tiếp tục bình thường.
 *
 * RTS/CTS: chéo trên PCB — S3 GPIO16 (RTS-out) -> H2 GPIO0 (CTS-in),
 *          S3 GPIO15 (CTS-in)  <- H2 GPIO1 (RTS-out).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_openthread.h"
#include "esp_openthread_lock.h"
#include "esp_openthread_netif_glue.h"
#include "esp_openthread_types.h"
#include "esp_openthread_spinel.h"
#include "esp_rcp_update.h"
#include "esp_spiffs.h"
#include "esp_vfs_eventfd.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "openthread/dataset.h"
#include "openthread/instance.h"
#include "openthread/ip6.h"
#include "openthread/link.h"
#include "openthread/thread.h"

/* esp_openthread_task_queue_post() is in private_include — forward declare
 * instead of including the private header. Signature must match exactly. */
typedef void (*esp_openthread_task_t)(void *);
esp_err_t esp_openthread_task_queue_post(esp_openthread_task_t task, void *arg);

#include "board_pins.h"
#include "bridge.h"
#include "eth_manager.h"
#include "metrics.h"
#include "net_manager.h"
#include "provision_server.h"
#include "thread_coap.h"

#define TAG "gw_p1"

static SemaphoreHandle_t s_ot_started_sem;

/* Định nghĩa cờ khai báo trong bridge.h*/
bool g_thread_disabled = false;

/* -----------------------------------------------------------------------
 * LED_H2 (GPIO4) — sáng khi Thread attached
 * ----------------------------------------------------------------------- */

/* -----------------------------------------------------------------------
 * Thread start callback — runs INSIDE the OT task (from task queue).
 * OT lock is already held by OT task at this point.
 * Safe to call Spinel-touching APIs (otIp6SetEnabled → otPlatRadioReceive).
 * ----------------------------------------------------------------------- */
#if CONFIG_GATEWAY_THREAD_AUTO_START
static void thread_start_cb(void *arg)
{
    otInstance *inst = esp_openthread_get_instance();
    otIp6SetEnabled(inst, true);
    otError err = otThreadSetEnabled(inst, true);
    if (err != OT_ERROR_NONE)
        ESP_LOGW(TAG, "otThreadSetEnabled: %d", (int)err);
    else
        ESP_LOGI(TAG, "Thread started from OT task");
}
#endif

static void led_h2_set(bool on)
{
    gpio_set_level(LED_H2_PIN, on ? 1 : 0);
}

static void led_h2_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = BIT64(LED_H2_PIN),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    led_h2_set(false);
}

/* -----------------------------------------------------------------------
 * Hard-reset H2 qua CHIP_EN (GPIO21, active-low)
 * Gọi trước esp_openthread_start() để H2 boot sạch.
 * ----------------------------------------------------------------------- */

#if CONFIG_GATEWAY_WIFI_DEBUG_PROV
/* Ghi SSID/pass vào NVS một lần nếu chưa có.
 * Chỉ compile khi CONFIG_GATEWAY_WIFI_DEBUG_PROV=y (menuconfig). */
static void wifi_debug_provision(void)
{
    nvs_handle_t h;
    if (nvs_open("wifi_cfg", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "wifi_debug_provision: nvs_open failed");
        return;
    }
    size_t len = 0;
    if (nvs_get_str(h, "ssid", NULL, &len) == ESP_OK) {
        ESP_LOGI(TAG, "DEBUG PROV: Wi-Fi creds already in NVS — skip");
    } else {
        nvs_set_str(h, "ssid", CONFIG_GATEWAY_WIFI_DEBUG_SSID);
        nvs_set_str(h, "pass", CONFIG_GATEWAY_WIFI_DEBUG_PASS);
        nvs_commit(h);
        ESP_LOGW(TAG, "DEBUG PROV: wrote ssid=\"%s\" to NVS wifi_cfg",
                 CONFIG_GATEWAY_WIFI_DEBUG_SSID);
    }
    nvs_close(h);
}
#endif

static void rcp_hard_reset(void)
{
    gpio_config_t io = {
        .pin_bit_mask = BIT64(RCP_PIN_RESET),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    gpio_set_level(RCP_PIN_RESET, 0);       /* assert reset */
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(RCP_PIN_RESET, 1);       /* release */
    vTaskDelay(pdMS_TO_TICKS(100));         /* H2 boot time */
    ESP_LOGI(TAG, "H2 hard-reset done");
}

/* -----------------------------------------------------------------------
 * OpenThread event handler (chạy trong event loop task)
 *
 * Chú ý: mọi API otXxx() phải bọc trong lock_acquire/release.
 * ----------------------------------------------------------------------- */

static void ot_event_handler(void *arg, esp_event_base_t base,
                             int32_t event_id, void *event_data)
{
    if (base != OPENTHREAD_EVENT) {
        return;
    }

    switch ((esp_openthread_event_t)event_id) {

    case OPENTHREAD_EVENT_START: {
        /* OT stack vừa khởi động — đọc EUI64 + radio version từ RCP */
        esp_openthread_lock_acquire(portMAX_DELAY);
        otInstance *inst = esp_openthread_get_instance();

        otExtAddress eui64;
        otLinkGetFactoryAssignedIeeeEui64(inst, &eui64);
        ESP_LOGI(TAG, "RCP EUI64: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x",
                 eui64.m8[0], eui64.m8[1], eui64.m8[2], eui64.m8[3],
                 eui64.m8[4], eui64.m8[5], eui64.m8[6], eui64.m8[7]);

        const char *radio_ver = otGetRadioVersionString(inst);
        ESP_LOGI(TAG, "RCP radio version: %s", radio_ver ? radio_ver : "(null)");

        /* P4 */
        thread_coap_init(inst);

#if CONFIG_GATEWAY_THREAD_AUTO_START
        /* Tạo dataset mới nếu NVS chưa có (first boot).
         * otDatasetSetActive() chỉ ghi NVS — an toàn khi giữ lock trong sys_evt. */
        otOperationalDatasetTlvs _existing;
        if (otDatasetGetActiveTlvs(inst, &_existing) != OT_ERROR_NONE) {
            otOperationalDataset ds;
            memset(&ds, 0, sizeof(ds));

            static const uint8_t s_net_key[16] = {
                /* YOUR_NETWORK_KEY */
            };
            memcpy(ds.mNetworkKey.m8, s_net_key, sizeof(ds.mNetworkKey.m8));
            ds.mComponents.mIsNetworkKeyPresent = true;

            static const uint8_t s_epid[8] = {
                0xde,0xad,0x00,0xbe,0xef,0x00,0xca,0xfe
            };
            memcpy(ds.mExtendedPanId.m8, s_epid, sizeof(ds.mExtendedPanId.m8));
            ds.mComponents.mIsExtendedPanIdPresent = true;

            static const uint8_t s_mlp[8] = {
                0xfd,0x11,0x00,0x22,0x00,0x00,0x00,0x00
            };
            memcpy(ds.mMeshLocalPrefix.m8, s_mlp, sizeof(ds.mMeshLocalPrefix.m8));
            ds.mComponents.mIsMeshLocalPrefixPresent = true;

            strncpy(ds.mNetworkName.m8, CONFIG_GATEWAY_THREAD_NETWORK_NAME,
                    sizeof(ds.mNetworkName.m8) - 1);
            ds.mComponents.mIsNetworkNamePresent = true;

            ds.mChannel = CONFIG_GATEWAY_THREAD_CHANNEL;
            ds.mComponents.mIsChannelPresent = true;

            ds.mPanId = CONFIG_GATEWAY_THREAD_PAN_ID;
            ds.mComponents.mIsPanIdPresent = true;

            ds.mActiveTimestamp.mSeconds       = 1;
            ds.mActiveTimestamp.mTicks         = 0;
            ds.mActiveTimestamp.mAuthoritative = false;
            ds.mComponents.mIsActiveTimestampPresent = true;

            otDatasetSetActive(inst, &ds);
            ESP_LOGI(TAG, "Thread: dataset created (ch=%d, PAN=0x%04x, name=%s)",
                     CONFIG_GATEWAY_THREAD_CHANNEL, (unsigned)CONFIG_GATEWAY_THREAD_PAN_ID,
                     CONFIG_GATEWAY_THREAD_NETWORK_NAME);
        }
#endif

        esp_openthread_lock_release();

#if CONFIG_GATEWAY_THREAD_AUTO_START
        /* otIp6SetEnabled() → MeshForwarder::Start() → otPlatRadioReceive() → Spinel.
         * KHÔNG gọi từ sys_evt task (giữ OT lock → OT task không xử lý được Spinel
         * response → deadlock/crash). Post vào OT task queue: callback thread_start_cb
         * chạy trong OT task, OT lock đã giữ bởi OT task, UART ISR + eventfd OK. */
        esp_openthread_task_queue_post(thread_start_cb, NULL);
#endif
        led_h2_set(false);
        xSemaphoreGive(s_ot_started_sem);
        break;
    }

    case OPENTHREAD_EVENT_ROLE_CHANGED: {
        const esp_openthread_role_changed_event_t *ev = event_data;
        static const char *const role_name[] = {
            [OT_DEVICE_ROLE_DISABLED] = "disabled",
            [OT_DEVICE_ROLE_DETACHED] = "detached",
            [OT_DEVICE_ROLE_CHILD]    = "child",
            [OT_DEVICE_ROLE_ROUTER]   = "router",
            [OT_DEVICE_ROLE_LEADER]   = "leader",
        };
        ESP_LOGI(TAG, "Thread role: %s -> %s",
                 role_name[ev->previous_role],
                 role_name[ev->current_role]);

        bool attached = (ev->current_role == OT_DEVICE_ROLE_CHILD   ||
                         ev->current_role == OT_DEVICE_ROLE_ROUTER  ||
                         ev->current_role == OT_DEVICE_ROLE_LEADER);
        led_h2_set(attached);

        /* Khi trở thành Leader: in Active Dataset TLVs hex cho end_device */
        if (ev->current_role == OT_DEVICE_ROLE_LEADER) {
            esp_openthread_lock_acquire(portMAX_DELAY);
            otOperationalDatasetTlvs tlvs;
            if (otDatasetGetActiveTlvs(esp_openthread_get_instance(), &tlvs) == OT_ERROR_NONE
                && tlvs.mLength > 0) {
                /* Heap-allocated: avoid large stack buffer in sys_evt task */
                char *hex = malloc(tlvs.mLength * 2 + 1);
                if (hex) {
                    for (uint8_t i = 0; i < tlvs.mLength; i++)
                        snprintf(hex + i * 2, 3, "%02x", tlvs.mTlvs[i]);
                    ESP_LOGI(TAG, "Active Dataset TLVs: %s", hex);
                    ESP_LOGI(TAG, "  → copy to end_device menuconfig: CONFIG_ENDDEV_DATASET_HEX");
                    free(hex);
                }
            }
            esp_openthread_lock_release();
        }
        break;
    }

    case OPENTHREAD_EVENT_ATTACHED:
        ESP_LOGI(TAG, "Thread: attached");
        led_h2_set(true);
        break;

    case OPENTHREAD_EVENT_DETACHED:
        ESP_LOGI(TAG, "Thread: detached");
        led_h2_set(false);
        break;

    default:
        break;
    }
}

/* -----------------------------------------------------------------------
 * Mount SPIFFS partition "rcp_fw" — phải gọi trước rcp_firmware_update().
 * esp_rcp_update dùng fopen() trực tiếp nên cần VFS sẵn sàng.
 * format_if_mount_failed=false: không xóa partition nếu mount lỗi
 * (tránh mất firmware vừa flash).
 * ----------------------------------------------------------------------- */

static void rcp_spiffs_mount(void)
{
    esp_vfs_spiffs_conf_t conf = {
        .base_path              = "/" CONFIG_RCP_PARTITION_NAME,
        .partition_label        = CONFIG_RCP_PARTITION_NAME,
        .max_files              = 5,
        .format_if_mount_failed = false,
    };
    esp_err_t ret = esp_vfs_spiffs_register(&conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPIFFS mount failed (%s) — RCP update sẽ không hoạt động",
                 esp_err_to_name(ret));
    } else {
        ESP_LOGI(TAG, "SPIFFS '%s' mounted at %s",
                 CONFIG_RCP_PARTITION_NAME, conf.base_path);
    }
}

/* -----------------------------------------------------------------------
 * RCP failure callback — tắt Thread an toàn, không còn thử auto-flash.
 *
 * Không thử reflash nữa.
 *
 * OpenThread core (SpinelDriver::ResetCoprocessor(), spinel_driver.cpp:187)
 * LUÔN gọi DieNow()/abort() ngay sau khi callback này return — không có
 * cách nào "hủy" lời gọi đó từ callback. Do đó vẫn phải esp_restart() bên
 * trong callback (nó không quay lại nữa nên DieNow() không có cơ hội chạy),
 * nhưng chỉ restart ĐÚNG 1 LẦN rồi tắt hẳn Thread từ đó — không lặp lại.
 *
 * s_rcp_thread_disabled_magic dùng RTC_NOINIT_ATTR để sống sót qua
 * esp_restart() (software reset) nhưng reset về giá trị rác sau power-on
 * thật — cắt nguồn thật (không chỉ nhấn reset) sẽ cho Thread thử lại từ đầu
 * ở lần boot kế tiếp (hữu ích nếu sau này H2 được flash bằng cách khác).
 * ----------------------------------------------------------------------- */

#define RCP_THREAD_DISABLED_MAGIC 0x52435046u   /* "RCPF" */

RTC_NOINIT_ATTR static uint32_t s_rcp_thread_disabled_magic;

static void rcp_failure_disable_thread(void)
{
    s_rcp_thread_disabled_magic = RCP_THREAD_DISABLED_MAGIC;
    ESP_LOGW(TAG, "RCP co-processor failure — H2 chua co firmware hop le/khong "
             "phan hoi. Restart 1 lan de tat Thread an toan; BACnet tiep tuc "
             "chay doc lap qua Ethernet/Wi-Fi.");
    esp_restart();   /* Không return — DieNow() phía sau sẽ không kịp chạy */
}

/* -----------------------------------------------------------------------
 * Khởi tạo subsystem RCP update (esp_rcp_update + SPIFFS rcp_fw).
 * Gọi TRƯỚC esp_openthread_start(). Không tự nạp ở đây; việc so sánh
 * version và nạp thực sự xảy ra trong app_main sau khi OT đã khởi động.
 * ----------------------------------------------------------------------- */

static void rcp_firmware_update(void)
{
    /* ESP_RCP_UPDATE_DEFAULT_CONFIG() fills firmware_dir, target_chip, uart_baudrate
     * from Kconfig (CONFIG_RCP_PARTITION_NAME, CONFIG_RCP_PATH_NAME, etc.).
     * We override pins from board_pins.h to stay in sync with the hardware. */
    esp_rcp_update_config_t cfg = ESP_RCP_UPDATE_DEFAULT_CONFIG();
    cfg.uart_rx_pin     = RCP_PIN_RX;     /* S3 UART RX (GPIO17) → H2 TX (GPIO5) */
    cfg.uart_tx_pin     = RCP_PIN_TX;     /* S3 UART TX (GPIO18) → H2 RX (GPIO4) */
    cfg.uart_port       = RCP_UART_PORT;
    cfg.reset_pin       = RCP_PIN_RESET;  /* GPIO21 → H2 CHIP_EN (board có nối, xem board_pins.h) */
    cfg.boot_pin        = RCP_PIN_BOOT;   /* GPIO38 → H2 GPIO9 (strap chọn chế độ nạp) */
    cfg.update_baudrate = 460800;

    ESP_ERROR_CHECK(esp_rcp_update_init(&cfg));

    /* Ba callback bắt buộc phải khác NULL (assert trong esp_radio_spinel).
     * Cả ba đều trỏ về rcp_failure_disable_thread() — xem comment ở đó. */
    esp_openthread_register_rcp_failure_handler(rcp_failure_disable_thread);
    esp_openthread_set_compatibility_error_callback(rcp_failure_disable_thread);
    esp_openthread_set_coprocessor_reset_failure_callback(rcp_failure_disable_thread);

    ESP_LOGI(TAG, "RCP subsystem ready (firmware_dir=%s)", cfg.firmware_dir);
}

/* -----------------------------------------------------------------------
 * OpenThread config (S3 host — kết nối RCP H2 qua UART1)
 * ----------------------------------------------------------------------- */

static const esp_openthread_config_t s_ot_config = {
    .netif_config    = ESP_NETIF_DEFAULT_OPENTHREAD(),
    .platform_config = {
        .radio_config = {
            .radio_mode       = RADIO_MODE_UART_RCP,
            .radio_uart_config = {
                .port       = RCP_UART_PORT,    /* UART_NUM_1 */
                .uart_config = {
                    .baud_rate           = RCP_UART_BAUD,   /* 460800 */
                    .data_bits           = UART_DATA_8_BITS,
                    .parity              = UART_PARITY_DISABLE,
                    .stop_bits           = UART_STOP_BITS_1,
                    .flow_ctrl           = UART_HW_FLOWCTRL_CTS_RTS,
                    .rx_flow_ctrl_thresh = 122,
                    .source_clk          = UART_SCLK_DEFAULT,
                },
                .rx_pin     = RCP_PIN_RX,       /* GPIO17 */
                .tx_pin     = RCP_PIN_TX,       /* GPIO18 */
            },
        },
        .host_config = {
            .host_connection_mode = HOST_CONNECTION_MODE_NONE,
        },
        .port_config = {
            .storage_partition_name = "nvs",
            .netif_queue_size       = 10,
            .task_queue_size        = 10,
        },
    },
};

/* -----------------------------------------------------------------------
 * Failover callback — called by net_manager whenever the active netif
 * changes (Eth → Wi-Fi, Wi-Fi → Eth, or → NULL on total loss).
 * Enqueues the new netif into g_netif_change_q so bacnet_task can
 * rebind its UDP socket on the new interface.
 * ----------------------------------------------------------------------- */

static void netif_failover_cb(esp_netif_t *new_netif)
{
    if (new_netif) metrics_record_failover();
    xQueueSend(g_netif_change_q, &new_netif, 0);
}

/* -----------------------------------------------------------------------
 * app_main
 * ----------------------------------------------------------------------- */

void app_main(void)
{
    /* eventfd — cần trước esp_netif_init:
     *   2 = netif-glue + task-queue (UART RCP không cần thêm) */
    esp_vfs_eventfd_config_t efd_cfg = { .max_fds = 3 };
    ESP_ERROR_CHECK(esp_vfs_eventfd_register(&efd_cfg));

    ESP_ERROR_CHECK(nvs_flash_init());

#if CONFIG_GATEWAY_WIFI_DEBUG_PROV
    wifi_debug_provision();
#endif

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    led_h2_init();

    /* Performance counters — init before any task starts recording. */
    metrics_init();

    /* Queues bridge — must exist before any task or callback touches them. */
    bridge_init();

    /* P6 */
    bridge_provision_from_nvs();

    /* GPIO ISR service dùng chung cho W5500 INT và các driver khác */
    ESP_ERROR_CHECK(gpio_install_isr_service(0));

    /* P2 */
    ESP_ERROR_CHECK(eth_manager_init());

    /* P3 */
    ESP_ERROR_CHECK(net_manager_init());

    /* Optional: HTTP provisioning server — GET/POST /api/map */
    provision_server_start();

    /*
     * Pre-configure RTS/CTS trên UART1 trước khi OT driver init.
     * esp_openthread_uart_config_t chỉ có rx_pin/tx_pin; driver gọi
     * uart_set_pin(..., UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) cho
     * RTS/CTS => assignment của chúng ta được giữ nguyên.
     *
     * Thứ tự chân (xem board_pins.h + schematic):
     *   S3 TX  GPIO18 -> H2 GPIO4  (RX)
     *   S3 RX  GPIO17 <- H2 GPIO5  (TX)
     *   S3 RTS GPIO16 -> H2 GPIO0  (CTS)  ← chéo
     *   S3 CTS GPIO15 <- H2 GPIO1  (RTS)  ← chéo
     */
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_1,
                                 RCP_PIN_TX,   /* TX  = GPIO18 */
                                 RCP_PIN_RX,   /* RX  = GPIO17 */
                                 RCP_PIN_RTS,  /* RTS = GPIO16 */
                                 RCP_PIN_CTS   /* CTS = GPIO15 */));

    /* Hard-reset H2 để đảm bảo H2 boot sạch */
    rcp_hard_reset();

    /* Mount SPIFFS trước — esp_rcp_update cần fopen() VFS hoạt động */
    rcp_spiffs_mount();

    /* Khởi tạo RCP update subsystem (trước khi OT start) */
    rcp_firmware_update();

    /* Semaphore báo hiệu OT stack đã khởi động (xem OPENTHREAD_EVENT_START) */
    s_ot_started_sem = xSemaphoreCreateBinary();
    configASSERT(s_ot_started_sem);

    /* Nếu lần boot trước RCP đã thất bại (xem rcp_failure_disable_thread()),
     * BỎ QUA hoàn toàn việc khởi động OpenThread — gọi esp_openthread_start()
     * lúc này chắc chắn sẽ crash lại ngay (DieNow() trong OT core không thể
     * chặn từ callback). g_thread_disabled báo cho các module khác
     * (thread_app_task) không được đụng API OT nữa. */
    bool rcp_gave_up = (s_rcp_thread_disabled_magic == RCP_THREAD_DISABLED_MAGIC);

    if (rcp_gave_up) {
        g_thread_disabled = true;
        ESP_LOGW(TAG, "Bo qua khoi dong OpenThread — RCP da that bai o lan boot "
                 "truoc. BACnet chay doc lap, khong co Thread.");
    } else {
        /* Đăng ký handler cho mọi OT event */
        ESP_ERROR_CHECK(esp_event_handler_register(OPENTHREAD_EVENT,
                                                   ESP_EVENT_ANY_ID,
                                                   ot_event_handler,
                                                   NULL));

        /* Khởi động OpenThread (tạo task riêng, không block app_main) */
        ESP_ERROR_CHECK(esp_openthread_start(&s_ot_config));
        ESP_LOGI(TAG, "OpenThread task started — waiting for events");

        /* Chờ OT stack lên (OPENTHREAD_EVENT_START). Nếu Spinel handshake với
         * H2 thất bại, rcp_failure_disable_thread() tự esp_restart() từ bên
         * trong callback trước khi chạy tới được đây — semaphore timeout ở
         * nhánh else chỉ còn xảy ra với lỗi UART kiểu khác. */
        if (xSemaphoreTake(s_ot_started_sem, pdMS_TO_TICKS(10000)) == pdTRUE) {
            esp_rcp_mark_image_verified(true);
        } else {
            ESP_LOGW(TAG, "OT start timeout — H2 chưa flash hoặc UART config sai");
        }
    }
    vSemaphoreDelete(s_ot_started_sem);

    /* P4
     * Vẫn start bình thường kể cả khi g_thread_disabled=true: task loop tự
     * kiểm tra cờ này trước khi đụng API OT (xem thread_coap.c). */
    thread_app_task_start();

    /*
     * P6
     *
     * The callback is registered AFTER net_manager_init() to avoid a race
     * where the callback fires before bridge queues exist.  After registering,
     * we also enqueue the *current* active netif in case Ethernet already
     * acquired an IP during init (handles the fast-link case).
     */
    net_manager_set_failover_cb(netif_failover_cb);

    esp_netif_t *cur_netif = net_manager_get_active_netif();
    if (cur_netif) {
        xQueueSend(g_netif_change_q, &cur_netif, 0);
    }

    /* P5/P6 */
    bacnet_start();

    /*
     * app_main returns here.  The FreeRTOS scheduler continues running the OT,
     * BACnet, CoAP, and net-manager tasks.
     */
}
