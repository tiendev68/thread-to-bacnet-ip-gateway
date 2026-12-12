/*
 * bridge.h  —  "Hợp đồng" giữa thế giới Thread/CoAP (IPv6) và BACnet/IP (IPv4).
 *
 * Hai thế giới CHỈ gặp nhau ở đây, KHÔNG ở tầng IP. Mọi trao đổi qua queue,
 * không gọi chéo task (BACnet ở 1 task, CoAP ở task khác).
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "esp_err.h"
#include "esp_netif.h"
/* BACnet enum types: BACNET_OBJECT_TYPE, OBJECT_ANALOG_INPUT, etc.
 * Values in bacenum.h match the placeholders previously defined here. */
#include "bacnet/bacenum.h"

typedef union { float f; bool b; } value_u;

typedef enum { THREAD_TO_BACNET, BACNET_TO_THREAD } bridge_dir_t;

/* Một message chạy giữa hai task. */
typedef struct {
    bridge_dir_t dir;
    uint8_t  eui64[8];         /* định danh end-device Thread */
    char     uri[24];          /* resource CoAP, vd "s/temp", "a/relay" (không có / đầu) */
    value_u  value;
    uint8_t  retries;          /* số lần đã retry (0 = lần gửi đầu); tăng trong on_actuator_response */
    int64_t  ts_enqueued_us;   /* esp_timer_get_time() khi enqueue — dùng đo độ trễ */
} bridge_msg_t;

/* Tham chiếu tới 1 object BACnet. */
typedef struct {
    BACNET_OBJECT_TYPE type;   /* AI/BI/AO/BO/AV/BV */
    uint32_t           instance;
} obj_ref_t;

/* Event từ bridge → bacnet_task: tạo BACnet object mới và/hoặc save NVS. */
typedef struct {
    BACNET_OBJECT_TYPE type;
    uint32_t           instance;
    bool               need_create; /* true = object chưa tồn tại, cần tạo mới */
} bacnet_obj_event_t;

/* Queues toàn cục (tạo trong bridge_init). */
extern QueueHandle_t g_thread_to_bacnet_q;   /* CoAP -> BACnet (sensor) */
extern QueueHandle_t g_bridge_to_thread_q;   /* BACnet -> CoAP (actuator) */
extern QueueHandle_t g_netif_change_q;       /* net_mgr -> BACnet (failover) */
extern QueueHandle_t g_bacnet_obj_create_q;  /* bridge -> BACnet (auto-discover) */

/* True nếu esp_openthread_start() bị BỎ QUA ở app_main (RCP auto-flash hết
 * lượt thử — xem rcp_failure_reflash_and_restart() trong main.c). Khi true,
 * esp_openthread_get_instance()/lock đều KHÔNG hợp lệ (OT chưa từng init) —
 * mọi nơi gọi API OT (vd thread_app_task trong thread_coap.c) phải kiểm tra
 * cờ này trước và bỏ qua, nếu không sẽ crash khi dereference instance NULL. */
extern bool g_thread_disabled;

void bridge_init(void);

/* --- Bảng ánh xạ (provision từ NVS/JSON lúc khởi động) --- */

/* Load from NVS namespace "gw_map", key "entries" (JSON array).
 * Falls back silently to the hardcoded table if key is absent.
 * Call at boot before tasks start (no mutex needed). */
void bridge_provision_from_nvs(void);

/* Hot-reload: parse json, write to NVS, swap live table under mutex.
 * json must be a null-terminated UTF-8 string.
 * Returns ESP_OK, ESP_ERR_INVALID_ARG (bad JSON), or ESP_ERR_NO_MEM. */
esp_err_t bridge_update_map_from_json(const char *json);

/* Serialize current map to a JSON string (malloc'd by cJSON — caller must free()).
 * Returns NULL on OOM. */
char *bridge_get_map_json(void);

bool obj_map_lookup_by_device(const uint8_t eui64[8], const char *uri, obj_ref_t *out);
bool obj_map_resolve_device(const obj_ref_t *o, uint8_t eui64_out[8],
                            char *uri_out, size_t uri_cap);

/* Enumerate sensor (AI/BI) entries. cb returns false to stop early. */
typedef bool (*obj_map_sensor_cb_t)(const char *uri, void *ctx);
void obj_map_for_each_sensor(obj_map_sensor_cb_t cb, void *ctx);

/* Enumerate ALL map entries (sensors + actuators). Used by bacnet_task at boot
 * to create BACnet objects for every entry loaded from NVS. */
typedef bool (*obj_map_all_cb_t)(BACNET_OBJECT_TYPE type, uint32_t instance, void *ctx);
void obj_map_for_each(obj_map_all_cb_t cb, void *ctx);

/* Auto-discovery: học EUI64 + URI từ traffic sensor lần đầu nhận.
 * payload_len: 4 = float → AI, 1 = bool → BI.
 * - Nếu đã có entry exact (EUI64+URI): no-op, return false.
 * - Nếu có entry wildcard (EUI64=0) cùng URI: promote EUI64, giữ instance.
 * - Nếu hoàn toàn mới: thêm entry với instance kế tiếp.
 * Enqueue bacnet_obj_event_t → g_bacnet_obj_create_q để bacnet_task xử lý. */
bool obj_map_auto_register(const uint8_t eui64[8], const char *uri, uint8_t payload_len);

/* Serialize map hiện tại sang JSON rồi ghi NVS "gw_map"/"entries".
 * Gọi từ bacnet_task (sau khi tạo BACnet object mới). */
void bridge_save_to_nvs(void);

/* True nếu eui64 có ít nhất 1 actuator entry với EUI64 thật (không wildcard). */
bool obj_map_has_actuator(const uint8_t eui64[8]);

/* Đăng ký actuator entry từ /.well-known/core auto-discovery.
 * type phải là AO/BO/AV/BV (sensor type bị reject).
 * Áp dụng promote/re-assoc/new giống obj_map_auto_register; instance tự cấp. */
bool obj_map_auto_register_actuator(const uint8_t eui64[8], const char *uri,
                                     BACNET_OBJECT_TYPE type);

/* Hook do object AO/BO gọi khi WriteProperty thành công — implemented in bacnet_task.c. */
void bacnet_on_output_written(BACNET_OBJECT_TYPE type, uint32_t instance, value_u v);

/* Port datalink (bacnet_port.c) */
void bacnet_bip_set_active_netif(esp_netif_t *netif);
bool bacnet_bip_reinit_on_failover(esp_netif_t *new_netif);
void bacnet_start(void);

/* =====================================================================
 *  HỢP ĐỒNG CoAP cho END-DEVICE (thiết kế đầu kia)
 *
 *  Mỗi end-device (MTD, có thể sleepy) chạy otCoap server với các resource:
 *
 *    Sensor (Thread -> Gateway):
 *      GET  /s/<name>        -> trả giá trị hiện tại (CBOR hoặc 4-byte LE float /
 *                               1 byte bool). HỖ TRỢ Observe.
 *      Gateway gửi GET Observe=0 để đăng ký; thiết bị notify khi đổi/định kỳ.
 *      Gateway nhận notify -> enqueue THREAD_TO_BACNET -> cập nhật AI/BI + COV.
 *
 *    Actuator (Gateway -> Thread):
 *      PUT  /a/<name>        confirmable, payload = giá trị mới (cùng định dạng).
 *      GET  /a/<name>        đọc lại trạng thái (để verify/đồng bộ).
 *      Gateway gửi PUT khi có WriteProperty trên AO/BO; chờ ACK; rồi cập nhật
 *      present-value của object.
 *
 *  Định danh: EUI64 của thiết bị (hoặc device-id provision). Bảng map liên kết
 *  (eui64, uri) <-> (object type, instance) — bắt đầu hardcode/JSON trong NVS.
 *
 *  Payload gợi ý (tiết kiệm cho MTD): CBOR 1 phần tử, hoặc nhị phân cố định:
 *      analog : float32 little-endian (4 byte)
 *      binary : uint8 (0/1)
 *  Thống nhất ENDIANNESS hai đầu ngay từ đầu.
 *
 *  Sleepy end-device: dùng Observe + max-age hợp lý; actuator PUT có thể phải
 *  chờ thiết bị thức (poll period). Cân nhắc để actuator là non-sleepy.
 * ===================================================================== */
