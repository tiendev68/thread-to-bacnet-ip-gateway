/*
 * metrics.h — Runtime performance counters for the Thread↔BACnet gateway.
 *
 * Measurement points:
 *   Thread→BACnet latency : sensor_resource_handler (enqueue) → apply_sensor_update (dequeue)
 *   BACnet→Thread latency : bacnet_on_output_written (enqueue) → on_actuator_response (ACK)
 *   CoAP stats            : PUT sent/acked/timeout/error in thread_coap.c
 *   Thread RSSI           : otMessageGetRss() in sensor_resource_handler
 *   Heap / uptime         : sampled inside metrics_get_json()
 *   Stack high-water mark : uxTaskGetStackHighWaterMark(NULL), sampled by each
 *                           task on itself (bacnet_task, thread_app_task,
 *                           bridge_nvs_writer_task) and reported here
 *
 * Thread safety: all record_* functions are protected by an internal mutex.
 * metrics_get_json() takes a snapshot under the same mutex then releases it
 * before calling cJSON (which may malloc).
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

/* One entry per task tracked for 5.2.5 resource usage.
 * GW_TASK_ESP_TIMER/GW_TASK_SYS_EVT are ESP-IDF system tasks we don't own
 * the loop of — sampled from bacnet_task's periodic block via
 * xTaskGetHandle("esp_timer"/"sys_evt") + uxTaskGetStackHighWaterMark(handle)
 * instead of the task calling metrics_record_stack_hwm() on itself. */
typedef enum {
    GW_TASK_BACNET = 0,
    GW_TASK_THREAD_APP,
    GW_TASK_NVS_WRITER,
    GW_TASK_ESP_TIMER,
    GW_TASK_SYS_EVT,
    GW_TASK_COUNT,
} gw_task_id_t;

typedef struct {
    /* Thread → BACnet latency (μs, gateway-internal: queue enqueue → dequeue) */
    uint32_t t2b_count;
    uint32_t t2b_min_us;
    uint32_t t2b_max_us;
    uint64_t t2b_sum_us;
    uint64_t t2b_sum_sq_us;   /* Σx² — used for std-dev: σ = sqrt(Σx²/n − (Σx/n)²) */

    /* BACnet → Thread round-trip latency (ms: WriteProperty → CoAP PUT ACK) */
    uint32_t b2t_count;
    uint32_t b2t_min_ms;
    uint32_t b2t_max_ms;
    uint64_t b2t_sum_ms;
    uint64_t b2t_sum_sq_ms;   /* Σx² — used for std-dev */

    /* CoAP sensor notifications received from Thread side */
    uint32_t coap_sensor_rx;

    /* CoAP actuator PUT statistics */
    uint32_t coap_put_sent;
    uint32_t coap_put_acked;
    uint32_t coap_put_timeout;
    uint32_t coap_put_error;

    /* Thread link signal quality (RSS of received CoAP frames). thread_rssi_valid
     * is false until the first non-sentinel sample arrives (OT_RADIO_RSSI_INVALID
     * frames are excluded — see metrics_record_sensor_rx). */
    int8_t  thread_rssi_last;
    int8_t  thread_rssi_min;
    int8_t  thread_rssi_max;
    bool    thread_rssi_valid;

    /* Bridge queue overflow events */
    uint32_t queue_t2b_full;   /* g_thread_to_bacnet_q */
    uint32_t queue_b2t_full;   /* g_bridge_to_thread_q */

    /* Network events */
    uint32_t failover_count;

    /* Auto-discovery events */
    uint32_t autodiscovery_learned;   /* brand-new device registered */
    uint32_t autodiscovery_promoted;  /* wildcard entry promoted to real EUI64 */

    /* Stack high-water mark, in bytes — lowest value observed since boot,
     * per task. uxTaskGetStackHighWaterMark() returns a count of StackType_t
     * units; on this project's ESP32 FreeRTOS port StackType_t is uint8_t
     * (see portmacro.h), so that count already IS bytes — do not scale it.
     * stack_hwm_valid[i] is false until that task's first sample arrives
     * (avoids reporting a bogus 0 before then). */
    uint32_t stack_hwm_min_bytes[GW_TASK_COUNT];
    bool     stack_hwm_valid[GW_TASK_COUNT];
} gw_metrics_t;

/* Call once before any task starts (from app_main or bridge_init). */
void metrics_init(void);

/* --- Called from thread_coap.c (OT task context) --- */
void metrics_record_sensor_rx(int8_t rssi);
void metrics_record_t2b_latency(uint32_t us);
void metrics_record_coap_put_sent(void);
void metrics_record_coap_put_acked(void);
void metrics_record_coap_put_timeout(void);
void metrics_record_coap_put_error(void);
void metrics_record_b2t_latency(uint32_t ms);
void metrics_record_queue_full(bool is_t2b);

/* --- Called from net_mgr or bacnet_task --- */
void metrics_record_failover(void);

/* --- Called from bridge.c auto-discovery path --- */
void metrics_record_autodiscovery(bool promoted);

/* --- Called by each of our own tasks on itself, e.g.:
 *   metrics_record_stack_hwm(GW_TASK_BACNET, uxTaskGetStackHighWaterMark(NULL));
 * For system tasks we don't own (GW_TASK_ESP_TIMER/GW_TASK_SYS_EVT), pass a
 * real handle instead of NULL: uxTaskGetStackHighWaterMark(handle) can query
 * any task, not just the caller — NULL is just shorthand for "myself".
 * hwm_bytes is passed through as-is — see the stack_hwm_min_bytes comment
 * above. --- */
void metrics_record_stack_hwm(gw_task_id_t task, uint32_t hwm_bytes);

/* Returns a heap-allocated JSON string (caller must free). Returns NULL on OOM.
 * Includes live heap and uptime sampled at call time. */
char *metrics_get_json(void);

/* Atomic snapshot of all counters (for periodic ESP_LOGI reporting). */
gw_metrics_t metrics_snapshot(void);
