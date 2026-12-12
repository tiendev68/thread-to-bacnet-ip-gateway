/*
 * end_device/main/main.c — Thread end-device simulator for P4 testing.
 *
 * Joins the gateway's Thread network and periodically POSTs a simulated
 * temperature to the gateway's CoAP resource /s/temp.
 *
 * Setup
 * -----
 * 1. Flash the gateway, watch for the log line:
 *      "I (xxx) thread_coap: Active Dataset TLVs: xxxxxxxx..."
 * 2. Copy that hex string.
 * 3. Run: idf.py menuconfig → "End Device Configuration" →
 *         "Active Dataset TLVs hex" → paste hex → save.
 * 4. Build and flash this firmware to the second ESP32-H2.
 * 5. Watch gateway monitor: "sensor s/temp value=XX.XXX" confirms P4 works.
 *
 * Payload encoding (matches gateway thread_coap.c):
 *   4-byte IEEE 754 float32, little-endian.
 *
 * Gateway destination: leader RLOC (RLOC16=0x0000), always reachable once
 * attached.  Leader RLOC IID = 0x0000:00ff:fe00:0000.
 */

#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_vfs_eventfd.h"
#include "nvs_flash.h"
#include "esp_netif.h"

#include "esp_openthread.h"
#include "esp_openthread_lock.h"
#include "esp_openthread_netif_glue.h"
#include "esp_openthread_types.h"

#include "openthread/coap.h"
#include "openthread/dataset.h"
#include "openthread/instance.h"
#include "openthread/ip6.h"
#include "openthread/link.h"
#include "openthread/message.h"
#include "openthread/thread.h"
#include "openthread/thread_ftd.h"
#include "driver/gpio.h"

#define TAG "end_device"

/* ---- Actuator GPIO ------------------------------------------------------- */

static void hw_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << CONFIG_ENDDEV_GPIO_RELAY,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(CONFIG_ENDDEV_GPIO_RELAY, 0);
    ESP_LOGI(TAG, "relay GPIO%d initialised (OFF)", CONFIG_ENDDEV_GPIO_RELAY);
}

/* ---- CoAP server: /a/relay ----------------------------------------------- */

static otCoapResource s_relay_res;
static otCoapResource s_fan_res;
static otCoapResource s_wkc_res;

/* Resource paths, built once at startup by appending CONFIG_ENDDEV_URI_SUFFIX
 * (empty for the original device — keeps "s/temp" etc. unchanged). Needed so
 * a second physical end-device doesn't collide with the first one's entry in
 * the gateway's provisioning map (see bridge.c auto-register re-association
 * logic — same URI + different EUI64 is treated as "device re-identified",
 * silently stealing the first device's BACnet object instead of getting its
 * own). Gateway must already have these URIs provisioned (POST /api/map,
 * wildcard EUI64) before this device's first boot, since thread_coap_init()
 * only registers CoAP resources for URIs already in the map at gateway boot. */
static char s_uri_temp[24];
static char s_uri_motion[24];
static char s_uri_relay[24];
static char s_uri_fan[24];
static char s_wkc_body[160];

static void build_uris(void)
{
    snprintf(s_uri_temp,   sizeof(s_uri_temp),   "s/temp%s",   CONFIG_ENDDEV_URI_SUFFIX);
    snprintf(s_uri_motion, sizeof(s_uri_motion), "s/motion%s", CONFIG_ENDDEV_URI_SUFFIX);
    snprintf(s_uri_relay,  sizeof(s_uri_relay),  "a/relay%s",  CONFIG_ENDDEV_URI_SUFFIX);
    snprintf(s_uri_fan,    sizeof(s_uri_fan),    "a/fan%s",    CONFIG_ENDDEV_URI_SUFFIX);
    snprintf(s_wkc_body, sizeof(s_wkc_body),
             "</%s>;rt=\"f32\",</%s>;rt=\"bool\",</%s>;rt=\"bool\",</%s>;rt=\"f32\"",
             s_uri_temp, s_uri_motion, s_uri_relay, s_uri_fan);
}

/* GET /.well-known/core — RFC 6690 resource discovery.
 * Format: </uri>;rt="f32"|"bool"
 *   f32  = 4-byte IEEE 754 float32 LE payload
 *   bool = 1-byte uint8 payload
 * s/ prefix = sensor (gateway → AI/BI), a/ prefix = actuator (gateway → AO/BO).
 * Thiết bị không biết BACnet — mapping là việc của gateway. */
static void wellknown_core_handler(void *ctx, otMessage *msg,
                                    const otMessageInfo *info)
{
    (void)ctx;
    if (otCoapMessageGetCode(msg) != OT_COAP_CODE_GET) return;

    otInstance *inst = esp_openthread_get_instance();
    otMessage  *resp = otCoapNewMessage(inst, NULL);
    if (!resp) return;
    if (otCoapMessageInitResponse(resp, msg,
                                  OT_COAP_TYPE_ACKNOWLEDGMENT,
                                  OT_COAP_CODE_CONTENT) != OT_ERROR_NONE ||
        otCoapMessageSetPayloadMarker(resp) != OT_ERROR_NONE ||
        otMessageAppend(resp, s_wkc_body, (uint16_t)strlen(s_wkc_body)) != OT_ERROR_NONE ||
        otCoapSendResponse(inst, resp, info) != OT_ERROR_NONE)
        otMessageFree(resp);
}

static void coap_send_ack(const otMessage *req, const otMessageInfo *info,
                          otCoapCode code)
{
    otInstance *inst = esp_openthread_get_instance();
    otMessage  *resp = otCoapNewMessage(inst, NULL);
    if (!resp) return;
    if (otCoapMessageInitResponse(resp, req, OT_COAP_TYPE_ACKNOWLEDGMENT, code)
            != OT_ERROR_NONE ||
        otCoapSendResponse(inst, resp, info) != OT_ERROR_NONE)
        otMessageFree(resp);
}

/* PUT /a/relay  payload: 1-byte uint8 (0=off, 1=on) */
static void relay_handler(void *ctx, otMessage *msg, const otMessageInfo *info)
{
    (void)ctx;
    if (otCoapMessageGetCode(msg) != OT_COAP_CODE_PUT) {
        ESP_LOGW(TAG, "/a/relay: unexpected method");
        return;
    }
    uint16_t offset = otMessageGetOffset(msg);
    if (otMessageGetLength(msg) - offset < 1) {
        coap_send_ack(msg, info, OT_COAP_CODE_BAD_REQUEST);
        return;
    }
    uint8_t val = 0;
    otMessageRead(msg, offset, &val, 1);
    gpio_set_level(CONFIG_ENDDEV_GPIO_RELAY, val ? 1 : 0);
    ESP_LOGI(TAG, "relay → %s", val ? "ON" : "OFF");
    coap_send_ack(msg, info, OT_COAP_CODE_CHANGED);
}

/* PUT /a/fan  payload: 4-byte float32 LE (setpoint 0–100 %) */
static void fan_handler(void *ctx, otMessage *msg, const otMessageInfo *info)
{
    (void)ctx;
    if (otCoapMessageGetCode(msg) != OT_COAP_CODE_PUT) {
        ESP_LOGW(TAG, "/a/fan: unexpected method");
        return;
    }
    uint16_t offset = otMessageGetOffset(msg);
    if (otMessageGetLength(msg) - offset < 4) {
        coap_send_ack(msg, info, OT_COAP_CODE_BAD_REQUEST);
        return;
    }
    uint8_t buf[4];
    otMessageRead(msg, offset, buf, 4);
    float setpoint;
    memcpy(&setpoint, buf, 4);
    /* TODO: apply to PWM/LEDC; for now log only */
    ESP_LOGI(TAG, "fan setpoint → %.1f%%", (double)setpoint);
    coap_send_ack(msg, info, OT_COAP_CODE_CHANGED);
}

static float   s_temp           = 20.0f;
static uint8_t s_motion         = 0;    /* PIR: 0=clear, 1=detected */
static int     s_motion_tick    = 0;    /* toggles motion every 3 ticks */
static bool    s_attached       = false;
static bool    s_timer_started  = false;

/* CoAP delivery counters for packet-loss measurement (sensor POST direction).
 * Incremented in send_temp()/send_motion() (sent) and on_coap_resp() (outcome). */
static uint32_t s_coap_sent           = 0;
static uint32_t s_coap_acked          = 0;
static uint32_t s_coap_timeout        = 0;
static uint32_t s_coap_error          = 0;
static int64_t  s_stat_last_report_us = 0;

/* --------------------------------------------------------------------------
 * Decode hex ASCII string → byte array.
 * Returns byte count on success, -1 on bad input.
 * -------------------------------------------------------------------------- */
static int hex_decode(const char *hex, uint8_t *out, int max_len)
{
    int slen = (int)strlen(hex);
    if (slen == 0 || slen % 2 != 0 || slen / 2 > max_len) return -1;
    for (int i = 0; i < slen / 2; i++) {
        char b[3] = { hex[i * 2], hex[i * 2 + 1], '\0' };
        char *end;
        long v = strtol(b, &end, 16);
        if (*end != '\0') return -1;
        out[i] = (uint8_t)v;
    }
    return slen / 2;
}

/* --------------------------------------------------------------------------
 * CoAP response callback (logging only).
 * -------------------------------------------------------------------------- */
static void on_coap_resp(void *ctx, otMessage *msg,
                         const otMessageInfo *info, otError err)
{
    (void)ctx; (void)info;
    if (err == OT_ERROR_NONE) {
        otCoapCode code = otCoapMessageGetCode(msg);
        if (code == OT_COAP_CODE_CHANGED) {
            s_coap_acked++;
            ESP_LOGI(TAG, "CoAP 2.04 Changed — gateway ACK");
        } else {
            s_coap_error++;
            ESP_LOGW(TAG, "CoAP resp %d.%02d (unexpected)", code >> 5, code & 0x1f);
        }
    } else if (err == OT_ERROR_RESPONSE_TIMEOUT) {
        s_coap_timeout++;
        ESP_LOGW(TAG, "CoAP timeout (gateway not reachable yet?)");
    } else {
        s_coap_error++;
        ESP_LOGW(TAG, "CoAP error %d", (int)err);
    }
}

/* --------------------------------------------------------------------------
 * Build and send one confirmable CoAP POST <uri> to the gateway (leader RLOC),
 * with payload [data, len). Must be called with OT lock held.
 * Increments s_coap_sent in exactly one place so every sensor resource that
 * goes through here is counted consistently (see 5.2.2 packet-loss stats).
 * Returns OT_ERROR_NONE only if the request was actually handed to OpenThread.
 * -------------------------------------------------------------------------- */
static otError send_sensor_post(otInstance *inst, const char *uri,
                                 const void *data, uint16_t len)
{
    if (!s_attached) return OT_ERROR_INVALID_STATE;

    otMessage *msg = otCoapNewMessage(inst, NULL);
    if (!msg) { ESP_LOGE(TAG, "CoapNewMessage OOM"); return OT_ERROR_NO_BUFS; }

    otCoapMessageInit(msg, OT_COAP_TYPE_CONFIRMABLE, OT_COAP_CODE_POST);
    otCoapMessageGenerateToken(msg, OT_COAP_DEFAULT_TOKEN_LENGTH);

    if (otCoapMessageAppendUriPathOptions(msg, uri) != OT_ERROR_NONE) {
        ESP_LOGE(TAG, "%s: AppendUriPath failed", uri); goto fail;
    }
    if (otCoapMessageSetPayloadMarker(msg) != OT_ERROR_NONE) {
        ESP_LOGE(TAG, "%s: SetPayloadMarker failed", uri); goto fail;
    }
    if (otMessageAppend(msg, data, len) != OT_ERROR_NONE) {
        ESP_LOGE(TAG, "%s: MessageAppend failed", uri); goto fail;
    }

    otMessageInfo info;
    memset(&info, 0, sizeof(info));
    otThreadGetLeaderRloc(inst, &info.mPeerAddr);
    /* Dùng ML-EID làm source (không để Thread tự chọn RLOC).
     * RLOC-to-RLOC routing khiến gateway nhận RLOC IID thay vì EUI64-based IID
     * → extract_eui64_from_iid() ra EUI64 giả, không khớp hardware EUI64. */
    info.mSockAddr = *otThreadGetMeshLocalEid(inst);
    info.mPeerPort = OT_DEFAULT_COAP_PORT;

    otError err = otCoapSendRequest(inst, msg, &info, on_coap_resp, NULL);
    if (err != OT_ERROR_NONE) {
        ESP_LOGE(TAG, "%s: CoapSendRequest error %d", uri, (int)err); goto fail;
    }
    s_coap_sent++;
    return OT_ERROR_NONE;

fail:
    otMessageFree(msg);
    return OT_ERROR_FAILED;
}

/* --------------------------------------------------------------------------
 * Send one CoAP POST /s/temp to the gateway. Must be called with OT lock held.
 * -------------------------------------------------------------------------- */
static void send_temp(otInstance *inst)
{
    uint8_t payload[4];
    memcpy(payload, &s_temp, sizeof(float));
    if (send_sensor_post(inst, s_uri_temp, payload, sizeof(payload)) != OT_ERROR_NONE)
        return;

    ESP_LOGI(TAG, "POST /%s %.2f °C → gateway", s_uri_temp, s_temp);
    s_temp += 0.5f;
    if (s_temp > 35.0f) s_temp = 20.0f;
}

/* --------------------------------------------------------------------------
 * Send one CoAP POST /s/motion to the gateway.
 * Payload: 1-byte uint8 (0=clear, 1=detected). Maps to BI in BACnet.
 * Simulates a PIR sensor: toggles state every 3 timer ticks.
 * Must be called with OT lock held.
 * -------------------------------------------------------------------------- */
static void send_motion(otInstance *inst)
{
    if (send_sensor_post(inst, s_uri_motion, &s_motion, 1) != OT_ERROR_NONE)
        return;

    ESP_LOGI(TAG, "POST /%s %s → gateway", s_uri_motion, s_motion ? "DETECTED" : "CLEAR");
    if (++s_motion_tick >= 3) { s_motion_tick = 0; s_motion ^= 1; }
}

/* --------------------------------------------------------------------------
 * esp_timer periodic callback — fires every ENDDEV_COAP_INTERVAL_MS.
 * -------------------------------------------------------------------------- */
static void timer_cb(void *arg)
{
    esp_openthread_lock_acquire(portMAX_DELAY);
    otInstance *inst = esp_openthread_get_instance();

    /* RF signal quality for coverage measurement (5.2.3): link to parent.
     * otRouterInfo (otThreadGetParentInfo) has mLinkQualityIn but no RSSI
     * field — that's on the separate otThreadGetParentLastRssi() call.
     * Both fail with OT_ERROR_INVALID_STATE while detached (no parent).
     * Only the OT reads happen under the lock; the ESP_LOGI (slow UART
     * write) is deferred until after release so it doesn't extend how long
     * other tasks wait on the OT lock (e.g. an actuator PUT on the gateway
     * side sharing this same lock discipline). */
    otRouterInfo parent_info;
    otError pe = otThreadGetParentInfo(inst, &parent_info);
    int8_t  parent_rssi = 0;
    otError re = (pe == OT_ERROR_NONE) ? otThreadGetParentLastRssi(inst, &parent_rssi)
                                        : pe;
    otDeviceRole role = otThreadGetDeviceRole(inst);

    send_temp(inst);
    send_motion(inst);
    esp_openthread_lock_release();

    if (pe == OT_ERROR_NONE && re == OT_ERROR_NONE) {
        ESP_LOGI(TAG, "RF rssi=%d lqi=%u role=%d",
                 (int)parent_rssi, (unsigned)parent_info.mLinkQualityIn, (int)role);
    } else {
        ESP_LOGI(TAG, "RF rssi=n/a lqi=n/a role=%d (no parent, err=%d)",
                 (int)role, (int)pe);
    }

    /* Packet-loss report every 30s (5.2.2) — elapsed-time based so it stays
     * correct regardless of CONFIG_ENDDEV_COAP_INTERVAL_MS. */
    int64_t now_us = esp_timer_get_time();
    if (now_us - s_stat_last_report_us >= 30000000LL) {
        uint32_t drop_num = s_coap_timeout + s_coap_error;
        float drop_pct = s_coap_sent ? (drop_num * 100.0f / s_coap_sent) : 0.0f;
        ESP_LOGI(TAG, "STAT sent=%lu acked=%lu timeout=%lu error=%lu drop=%.1f%%",
                 (unsigned long)s_coap_sent, (unsigned long)s_coap_acked,
                 (unsigned long)s_coap_timeout, (unsigned long)s_coap_error,
                 (double)drop_pct);
        s_stat_last_report_us = now_us;
    }
}

static void start_coap_timer(void)
{
    static esp_timer_handle_t s_timer;
    esp_timer_create_args_t cfg = {
        .callback = timer_cb,
        .name     = "coap",
    };
    ESP_ERROR_CHECK(esp_timer_create(&cfg, &s_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(
        s_timer, (uint64_t)CONFIG_ENDDEV_COAP_INTERVAL_MS * 1000ULL));
    ESP_LOGI(TAG, "CoAP timer: %d ms interval", CONFIG_ENDDEV_COAP_INTERVAL_MS);
}

/* --------------------------------------------------------------------------
 * OpenThread event handler.
 * -------------------------------------------------------------------------- */
static void ot_event_handler(void *arg, esp_event_base_t base,
                              int32_t event_id, void *data)
{
    if (base != OPENTHREAD_EVENT) return;

    switch ((esp_openthread_event_t)event_id) {

    case OPENTHREAD_EVENT_START: {
        esp_openthread_lock_acquire(portMAX_DELAY);
        otInstance *inst = esp_openthread_get_instance();

        /* Log own EUI64 — useful if gateway NVS provisioning needs real EUI64 */
        otExtAddress eui;
        otLinkGetFactoryAssignedIeeeEui64(inst, &eui);
        ESP_LOGI(TAG, "EUI64: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x",
                 eui.m8[0], eui.m8[1], eui.m8[2], eui.m8[3],
                 eui.m8[4], eui.m8[5], eui.m8[6], eui.m8[7]);

        /* Apply Active Dataset from menuconfig */
        const char *hex = CONFIG_ENDDEV_DATASET_HEX;
        if (hex[0] != '\0') {
            otOperationalDatasetTlvs tlvs = {0};
            int n = hex_decode(hex, tlvs.mTlvs, OT_OPERATIONAL_DATASET_MAX_LENGTH);
            if (n > 0) {
                tlvs.mLength = (uint8_t)n;
                otError e = otDatasetSetActiveTlvs(inst, &tlvs);
                if (e == OT_ERROR_NONE)
                    ESP_LOGI(TAG, "Active Dataset applied (%d bytes)", n);
                else
                    ESP_LOGE(TAG, "Dataset set error %d", (int)e);
            } else {
                ESP_LOGE(TAG, "Bad ENDDEV_DATASET_HEX — run: idf.py menuconfig");
            }
        } else {
            ESP_LOGW(TAG, "ENDDEV_DATASET_HEX is empty — device will not join any network");
            ESP_LOGW(TAG, "Get hex from gateway log: 'Active Dataset TLVs: ...'");
        }

        /* Start CoAP engine */
        otError ce = otCoapStart(inst, OT_DEFAULT_COAP_PORT);
        if (ce != OT_ERROR_NONE && ce != OT_ERROR_ALREADY)
            ESP_LOGE(TAG, "otCoapStart: %d", (int)ce);

        /* Register actuator resources — gateway gửi PUT đến đây */
        s_relay_res = (otCoapResource){
            .mUriPath = s_uri_relay,
            .mHandler = relay_handler,
            .mContext  = NULL,
            .mNext     = NULL,
        };
        otCoapAddResource(inst, &s_relay_res);

        s_fan_res = (otCoapResource){
            .mUriPath = s_uri_fan,
            .mHandler = fan_handler,
            .mContext  = NULL,
            .mNext     = NULL,
        };
        otCoapAddResource(inst, &s_fan_res);
        s_wkc_res = (otCoapResource){
            .mUriPath = ".well-known/core",
            .mHandler = wellknown_core_handler,
            .mContext  = NULL,
            .mNext     = NULL,
        };
        otCoapAddResource(inst, &s_wkc_res);
        ESP_LOGI(TAG, "CoAP server up — sensors: /%s /%s | actuators: /%s (GPIO%d) /%s",
                 s_uri_temp, s_uri_motion, s_uri_relay, CONFIG_ENDDEV_GPIO_RELAY, s_uri_fan);

        /* Remain a Full End Device (child only) — never promote to router/leader.
         * Actuators must receive CoAP PUT at any time, so FED (FTD build +
         * router-ineligible) is correct: receiver always on, no routing duty. */
        otThreadSetRouterEligible(inst, false);

        /* Enable Thread */
        otIp6SetEnabled(inst, true);
        otError te = otThreadSetEnabled(inst, true);
        if (te != OT_ERROR_NONE)
            ESP_LOGW(TAG, "otThreadSetEnabled: %d (no dataset?)", (int)te);

        esp_openthread_lock_release();
        break;
    }

    case OPENTHREAD_EVENT_ROLE_CHANGED: {
        const esp_openthread_role_changed_event_t *ev = data;
        static const char *const roles[] = {
            "disabled", "detached", "child", "router", "leader"
        };
        ESP_LOGI(TAG, "Thread role: %s → %s",
                 roles[ev->previous_role], roles[ev->current_role]);
        break;
    }

    case OPENTHREAD_EVENT_ATTACHED:
        ESP_LOGI(TAG, "Thread attached to gateway network");
        s_attached = true;
        if (!s_timer_started) {
            start_coap_timer();
            s_timer_started = true;
        }
        break;

    case OPENTHREAD_EVENT_DETACHED:
        ESP_LOGW(TAG, "Thread detached — pausing CoAP sends");
        s_attached = false;
        break;

    default: break;
    }
}

/* --------------------------------------------------------------------------
 * OpenThread config — native 802.15.4 radio on ESP32-H2 (no UART RCP).
 * -------------------------------------------------------------------------- */
static const esp_openthread_config_t s_ot_cfg = {
    .netif_config    = ESP_NETIF_DEFAULT_OPENTHREAD(),
    .platform_config = {
        .radio_config = {
            .radio_mode = RADIO_MODE_NATIVE,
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

void app_main(void)
{
    build_uris();
    hw_init();

    /* eventfd needed by esp_openthread netif glue */
    /* Native 802.15.4 radio needs 3 eventfds: task-queue + netif + ieee802154 driver */
    esp_vfs_eventfd_config_t efd = { .max_fds = 3 };
    ESP_ERROR_CHECK(esp_vfs_eventfd_register(&efd));

    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    ESP_ERROR_CHECK(esp_event_handler_register(
        OPENTHREAD_EVENT, ESP_EVENT_ANY_ID, ot_event_handler, NULL));

    ESP_ERROR_CHECK(esp_openthread_start(&s_ot_cfg));
    ESP_LOGI(TAG, "end_device started — waiting for Thread network...");
}
