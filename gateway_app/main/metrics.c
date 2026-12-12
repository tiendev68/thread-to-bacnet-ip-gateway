/*
 * metrics.c — Implementation of gateway performance counters.
 */
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "cJSON.h"
#include "metrics.h"

static const char     *TAG = "metrics";
static gw_metrics_t   s_m;
static SemaphoreHandle_t s_mx;

void metrics_init(void)
{
    memset(&s_m, 0, sizeof s_m);
    /* memset already zeroed thread_rssi_valid/stack_hwm_valid[] to false —
     * _update_rssi()/metrics_record_stack_hwm() seed the real min/max/last
     * values from each field's first real sample. */
    s_mx = xSemaphoreCreateMutex();
    configASSERT(s_mx);
    ESP_LOGI(TAG, "metrics module ready");
}

/* ---- Internal helpers ---- */

/* A/B test kết luận (xem log crash 2026-07-08): tắt hẳn mutex này vẫn
 * không loại bỏ được TG1WDT_SYS_RST — metrics.c không phải nguyên nhân,
 * cả nội dung record_*() lẫn cơ chế khoá. Giữ mutex bật bình thường. */
static inline void _lock(void)
{
    xSemaphoreTake(s_mx, portMAX_DELAY);
}
static inline void _unlock(void)
{
    xSemaphoreGive(s_mx);
}

static void _update_rssi(int8_t rssi)
{
    s_m.thread_rssi_last = rssi;
    if (!s_m.thread_rssi_valid || rssi < s_m.thread_rssi_min)
        s_m.thread_rssi_min = rssi;
    if (!s_m.thread_rssi_valid || rssi > s_m.thread_rssi_max)
        s_m.thread_rssi_max = rssi;
    s_m.thread_rssi_valid = true;
}

/* ---- Public API ---- */

void metrics_record_sensor_rx(int8_t rssi)
{
    _lock();
    /* 127 is OpenThread's OT_RADIO_RSSI_INVALID sentinel (no RSS available
     * for this frame) — still count the packet, just don't let it corrupt
     * the min/max/last RSSI stats. */
    if (rssi != 127)
        _update_rssi(rssi);
    s_m.coap_sensor_rx++;
    _unlock();
}

void metrics_record_t2b_latency(uint32_t us)
{
    _lock();
    if (s_m.t2b_count == 0 || us < s_m.t2b_min_us) s_m.t2b_min_us = us;
    if (us > s_m.t2b_max_us) s_m.t2b_max_us = us;
    s_m.t2b_sum_us    += us;
    s_m.t2b_sum_sq_us += (uint64_t)us * us;
    s_m.t2b_count++;
    _unlock();
}

void metrics_record_coap_put_sent(void)
{
    _lock(); s_m.coap_put_sent++;    _unlock();
}

void metrics_record_coap_put_acked(void)
{
    _lock(); s_m.coap_put_acked++;   _unlock();
}

void metrics_record_coap_put_timeout(void)
{
    _lock(); s_m.coap_put_timeout++; _unlock();
}

void metrics_record_coap_put_error(void)
{
    _lock(); s_m.coap_put_error++;   _unlock();
}

void metrics_record_b2t_latency(uint32_t ms)
{
    _lock();
    if (s_m.b2t_count == 0 || ms < s_m.b2t_min_ms) s_m.b2t_min_ms = ms;
    if (ms > s_m.b2t_max_ms) s_m.b2t_max_ms = ms;
    s_m.b2t_sum_ms    += ms;
    s_m.b2t_sum_sq_ms += (uint64_t)ms * ms;
    s_m.b2t_count++;
    _unlock();
}

void metrics_record_queue_full(bool is_t2b)
{
    _lock();
    if (is_t2b) s_m.queue_t2b_full++;
    else         s_m.queue_b2t_full++;
    _unlock();
}

void metrics_record_failover(void)
{
    _lock(); s_m.failover_count++; _unlock();
}

void metrics_record_autodiscovery(bool promoted)
{
    _lock();
    if (promoted) s_m.autodiscovery_promoted++;
    else          s_m.autodiscovery_learned++;
    _unlock();
}

void metrics_record_stack_hwm(gw_task_id_t task, uint32_t hwm_bytes)
{
    if (task >= GW_TASK_COUNT) return;
    _lock();
    if (!s_m.stack_hwm_valid[task] || hwm_bytes < s_m.stack_hwm_min_bytes[task]) {
        s_m.stack_hwm_min_bytes[task] = hwm_bytes;
        s_m.stack_hwm_valid[task]     = true;
    }
    _unlock();
}

gw_metrics_t metrics_snapshot(void)
{
    _lock();
    gw_metrics_t snap = s_m;
    _unlock();
    return snap;
}

char *metrics_get_json(void)
{
    gw_metrics_t m = metrics_snapshot();

    uint32_t uptime_s  = (uint32_t)(esp_timer_get_time() / 1000000ULL);
    uint32_t heap_free = esp_get_free_heap_size();
    uint32_t heap_min  = esp_get_minimum_free_heap_size();
    uint32_t heap_internal_free = esp_get_free_internal_heap_size();
    /* Must match esp_get_free_internal_heap_size()'s exact cap mask
     * (MALLOC_CAP_8BIT | MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL — see
     * esp_system_chip.c) or "min ever" and "current free" measure different
     * memory pools and can show min > current, which looks like nonsense. */
    uint32_t heap_internal_min  = heap_caps_get_minimum_free_size(
        MALLOC_CAP_8BIT | MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);

    uint32_t t2b_avg = m.t2b_count ? (uint32_t)(m.t2b_sum_us / m.t2b_count) : 0;
    uint32_t b2t_avg = m.b2t_count ? (uint32_t)(m.b2t_sum_ms / m.b2t_count) : 0;
    uint32_t loss_pct = m.coap_put_sent ?
        (m.coap_put_timeout + m.coap_put_error) * 100 / m.coap_put_sent : 0;

    /* σ = sqrt(E[x²] − E[x]²).  Clamp to 0 on floating-point rounding noise. */
    uint32_t t2b_std = 0;
    if (m.t2b_count > 1) {
        double mean = (double)m.t2b_sum_us / m.t2b_count;
        double var  = (double)m.t2b_sum_sq_us / m.t2b_count - mean * mean;
        if (var > 0.0) t2b_std = (uint32_t)sqrt(var);
    }
    uint32_t b2t_std = 0;
    if (m.b2t_count > 1) {
        double mean = (double)m.b2t_sum_ms / m.b2t_count;
        double var  = (double)m.b2t_sum_sq_ms / m.b2t_count - mean * mean;
        if (var > 0.0) b2t_std = (uint32_t)sqrt(var);
    }

    cJSON *root = cJSON_CreateObject();
    if (!root) return NULL;

    cJSON_AddNumberToObject(root, "uptime_s", uptime_s);

    /* Thread→BACnet latency */
    cJSON *t2b = cJSON_CreateObject();
    cJSON_AddNumberToObject(t2b, "samples", m.t2b_count);
    cJSON_AddNumberToObject(t2b, "min_us",  m.t2b_min_us);
    cJSON_AddNumberToObject(t2b, "max_us",  m.t2b_max_us);
    cJSON_AddNumberToObject(t2b, "avg_us",  t2b_avg);
    cJSON_AddNumberToObject(t2b, "std_us",  t2b_std);
    cJSON_AddItemToObject(root, "latency_thread_to_bacnet", t2b);

    /* BACnet→Thread latency */
    cJSON *b2t = cJSON_CreateObject();
    cJSON_AddNumberToObject(b2t, "samples", m.b2t_count);
    cJSON_AddNumberToObject(b2t, "min_ms",  m.b2t_min_ms);
    cJSON_AddNumberToObject(b2t, "max_ms",  m.b2t_max_ms);
    cJSON_AddNumberToObject(b2t, "avg_ms",  b2t_avg);
    cJSON_AddNumberToObject(b2t, "std_ms",  b2t_std);
    cJSON_AddItemToObject(root, "latency_bacnet_to_thread", b2t);

    /* CoAP statistics */
    cJSON *coap = cJSON_CreateObject();
    cJSON_AddNumberToObject(coap, "sensor_rx",   m.coap_sensor_rx);
    cJSON_AddNumberToObject(coap, "put_sent",    m.coap_put_sent);
    cJSON_AddNumberToObject(coap, "put_acked",   m.coap_put_acked);
    cJSON_AddNumberToObject(coap, "put_timeout", m.coap_put_timeout);
    cJSON_AddNumberToObject(coap, "put_error",   m.coap_put_error);
    cJSON_AddNumberToObject(coap, "loss_pct",    loss_pct);
    cJSON_AddItemToObject(root, "coap", coap);

    /* Thread signal quality. "valid":false means no non-invalid RSSI sample
     * has arrived yet — rssi_last/min/max are 0 (not a real reading) in that case. */
    cJSON *sig = cJSON_CreateObject();
    cJSON_AddBoolToObject(sig, "valid",     m.thread_rssi_valid);
    cJSON_AddNumberToObject(sig, "rssi_last", m.thread_rssi_valid ? m.thread_rssi_last : 0);
    cJSON_AddNumberToObject(sig, "rssi_min",  m.thread_rssi_valid ? m.thread_rssi_min  : 0);
    cJSON_AddNumberToObject(sig, "rssi_max",  m.thread_rssi_valid ? m.thread_rssi_max  : 0);
    cJSON_AddItemToObject(root, "thread_signal", sig);

    /* Heap */
    cJSON *heap = cJSON_CreateObject();
    cJSON_AddNumberToObject(heap, "free_bytes",          heap_free);
    cJSON_AddNumberToObject(heap, "min_ever_bytes",      heap_min);
    cJSON_AddNumberToObject(heap, "internal_free_bytes", heap_internal_free);
    cJSON_AddNumberToObject(heap, "internal_min_bytes",  heap_internal_min);
    cJSON_AddItemToObject(root, "heap", heap);

    /* Stack high-water mark per task, in bytes. "valid":false means that
     * task hasn't reported a sample yet (e.g. right after boot, before its
     * first loop iteration). */
    static const char *const task_names[GW_TASK_COUNT] = {
        "bacnet", "thread_app", "nvs_writer", "esp_timer", "sys_evt",
    };
    cJSON *stacks = cJSON_CreateObject();
    for (int i = 0; i < GW_TASK_COUNT; i++) {
        cJSON *t = cJSON_CreateObject();
        cJSON_AddBoolToObject(t, "valid", m.stack_hwm_valid[i]);
        cJSON_AddNumberToObject(t, "min_free_bytes",
            m.stack_hwm_valid[i] ? m.stack_hwm_min_bytes[i] : 0);
        cJSON_AddItemToObject(stacks, task_names[i], t);
    }
    cJSON_AddItemToObject(root, "stack_hwm", stacks);

    /* Misc */
    cJSON_AddNumberToObject(root, "failover_count",         m.failover_count);
    cJSON_AddNumberToObject(root, "queue_t2b_full",         m.queue_t2b_full);
    cJSON_AddNumberToObject(root, "queue_b2t_full",         m.queue_b2t_full);
    cJSON_AddNumberToObject(root, "autodiscovery_learned",  m.autodiscovery_learned);
    cJSON_AddNumberToObject(root, "autodiscovery_promoted", m.autodiscovery_promoted);

    char *result = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    return result;
}
