/*
 * thread_coap.c — P4
 *
 * Luồng dữ liệu:
 *   Sensor  : end-device POST/PUT giá trị tới /s/<name> trên gateway
 *             → sensor_resource_handler() enqueue vào g_thread_to_bacnet_q
 *   Actuator: bacnet_task ghi AO/BO → enqueue vào g_bridge_to_thread_q
 *             → thread_app_task dequeue → gửi confirmable PUT tới /a/<name>
 *               trên end-device
 *
 * Quy tắc OT lock
 * ---------------
 *   - Callback của OT (sensor_resource_handler, on_actuator_response): được gọi
 *     từ OT task — KHÔNG gọi lock_acquire (lock đã được giữ).
 *   - thread_app_task (task riêng): PHẢI gọi lock_acquire trước mọi API otXxx.
 *   - thread_coap_init(): gọi từ ot_event_handler đã acquire lock.
 *
 * Payload (cả hai chiều):
 *   analog  — 4 bytes IEEE 754 float32 little-endian
 *   binary  — 1 byte uint8 (0=inactive, 1=active)
 *
 * Test với ot_cli (giả lập end-device — mạng đã join):
 *   > coap start
 *   # Gửi float 26.0°C (0x41D00000 LE = bytes 00 00 D0 41) tới gateway:
 *   > coap post <gateway-mleid> s/temp con 0000d041
 *   # Đọc log gateway: "sensor s/temp value=26.000"
 *
 * EUI64 trong bridge_msg_t: trích từ IID của peer ML-EID (flip bit U/L byte[8]).
 * Thread MTD/FTD mặc định dùng EUI-64 làm IID → cách này đúng cho thiết bị thật.
 * Với ot_cli test, xác nhận bằng "ot ipaddr" so với log gateway.
 */

#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "openthread/coap.h"
#include "openthread/instance.h"
#include "openthread/ip6.h"
#include "openthread/message.h"
#include "openthread/thread.h"
#include "esp_openthread.h"
#include "esp_openthread_lock.h"
#include "bridge.h"
#include "thread_coap.h"
#include "metrics.h"

#define TAG "thread_coap"

#define MAX_SENSOR_RES          8
#define ACTUATOR_MAX_RETRIES    3       /* số lần retry tối đa khi timeout/NoAck */
#define ACTUATOR_RETRY_DELAY_MS 3000   /* chờ trước mỗi lần retry (ms) */

/* -----------------------------------------------------------------------
 * EUI64 → Thread mesh-local IPv6 (ML-EID)
 *
 * ML-EID = mesh_local_prefix (64-bit) | IID
 * IID     = EUI-64 với bit U/L (mask 0x02 của byte[0]) bị flip (RFC 4291).
 * ----------------------------------------------------------------------- */
static void eui64_to_ml_addr(otInstance *inst, const uint8_t eui64[8],
                              otIp6Address *out)
{
    const otMeshLocalPrefix *pfx = otThreadGetMeshLocalPrefix(inst);
    memcpy(out->mFields.m8,      pfx->m8, 8);
    memcpy(out->mFields.m8 + 8,  eui64,   8);
    out->mFields.m8[8] ^= 0x02;   /* flip Universal/Local bit */
}

/* -----------------------------------------------------------------------
 * Trích EUI64 ngược từ peer ML-EID.
 * Peer gửi request → mPeerAddr.mFields.m8[8..15] là IID → flip bit để ra EUI64.
 * ----------------------------------------------------------------------- */
static void extract_eui64_from_iid(const otIp6Address *peer, uint8_t eui64_out[8])
{
    memcpy(eui64_out, peer->mFields.m8 + 8, 8);
    eui64_out[0] ^= 0x02;
}

/* Callback nhận ACK/error cho actuator PUT.
 * ctx là heap-allocated bridge_msg_t — luôn được free ở đây.
 * Khi timeout/error: re-enqueue nếu còn lượt retry, tăng m->retries.
 * thread_app_task sẽ delay ACTUATOR_RETRY_DELAY_MS trước khi gửi lại. */
static void on_actuator_response(void *ctx, otMessage *msg,
                                  const otMessageInfo *info, otError err)
{
    (void)msg; (void)info;
    bridge_msg_t *m = (bridge_msg_t *)ctx;

    if (err == OT_ERROR_NONE) {
        int64_t now_us = esp_timer_get_time();
        if (m->ts_enqueued_us) {
            uint32_t ms = (uint32_t)((now_us - m->ts_enqueued_us) / 1000ULL);
            metrics_record_b2t_latency(ms);
            ESP_LOGI(TAG, "actuator PUT ACK: uri=%s rtt=%lu ms", m->uri, (unsigned long)ms);
        } else {
            ESP_LOGI(TAG, "actuator PUT ACK: uri=%s", m->uri);
        }
        metrics_record_coap_put_acked();
        free(m);
        return;
    }

    const char *reason = (err == OT_ERROR_RESPONSE_TIMEOUT) ? "timeout" : "error";
    if (err == OT_ERROR_RESPONSE_TIMEOUT)
        metrics_record_coap_put_timeout();
    else
        metrics_record_coap_put_error();

    if (m->retries < ACTUATOR_MAX_RETRIES) {
        m->retries++;
        ESP_LOGW(TAG, "actuator PUT %s (uri=%s) — retry %d/%d",
                 reason, m->uri, (int)m->retries, ACTUATOR_MAX_RETRIES);
        if (xQueueSend(g_bridge_to_thread_q, m, 0) != pdTRUE) {
            ESP_LOGE(TAG, "retry queue full — command dropped (uri=%s)", m->uri);
            metrics_record_queue_full(false);
        }
    } else {
        ESP_LOGE(TAG, "actuator PUT %s (uri=%s) — dropped after %d retries",
                 reason, m->uri, ACTUATOR_MAX_RETRIES);
    }
    free(m);
}

/* Heap-alloc ctx rồi pass cho on_actuator_response; ctx được free trong callback.
 * Phải gọi trong OT lock (thread_app_task đã acquire). */
static void send_actuator_put(otInstance *inst, const bridge_msg_t *m)
{
    bridge_msg_t *ctx = malloc(sizeof(bridge_msg_t));
    if (!ctx) {
        ESP_LOGE(TAG, "send_actuator_put: OOM");
        return;
    }
    *ctx = *m;
    /* Refresh the timestamp to when THIS attempt is actually sent. m->ts_enqueued_us
     * is stale on a retry (copied from the original enqueue in bacnet_on_output_written),
     * and on_actuator_response measures elapsed time from this field — without this,
     * a retried PUT's recorded latency would include the prior timeout(s) plus
     * ACTUATOR_RETRY_DELAY_MS, not the real last-attempt round-trip. */
    ctx->ts_enqueued_us = esp_timer_get_time();

    otMessage *omsg = otCoapNewMessage(inst, NULL);
    if (!omsg) {
        ESP_LOGE(TAG, "send_actuator_put: otCoapNewMessage failed");
        free(ctx);
        return;
    }

    otCoapMessageInit(omsg, OT_COAP_TYPE_CONFIRMABLE, OT_COAP_CODE_PUT);
    otCoapMessageGenerateToken(omsg, OT_COAP_DEFAULT_TOKEN_LENGTH);

    if (otCoapMessageAppendUriPathOptions(omsg, m->uri) != OT_ERROR_NONE ||
        otCoapMessageSetPayloadMarker(omsg) != OT_ERROR_NONE) {
        ESP_LOGE(TAG, "send_actuator_put: message header failed");
        free(ctx);
        otMessageFree(omsg);
        return;
    }

    uint8_t payload[4];
    memcpy(payload, &m->value.f, sizeof(float));
    if (otMessageAppend(omsg, payload, sizeof(payload)) != OT_ERROR_NONE) {
        ESP_LOGE(TAG, "send_actuator_put: MessageAppend failed");
        free(ctx);
        otMessageFree(omsg);
        return;
    }

    otMessageInfo info;
    memset(&info, 0, sizeof(info));
    eui64_to_ml_addr(inst, m->eui64, &info.mPeerAddr);
    info.mPeerPort = OT_DEFAULT_COAP_PORT;

    otError err = otCoapSendRequest(inst, omsg, &info, on_actuator_response, ctx);
    if (err != OT_ERROR_NONE) {
        ESP_LOGE(TAG, "send_actuator_put: CoapSendRequest error %d", (int)err);
        free(ctx);
        otMessageFree(omsg);
        return;
    }
    metrics_record_coap_put_sent();
    ESP_LOGI(TAG, "actuator PUT -> uri=%s (attempt %d/%d)",
             m->uri, (int)m->retries + 1, ACTUATOR_MAX_RETRIES + 1);
}

/* -----------------------------------------------------------------------
 * Auto-discovery actuator qua CoAP GET /.well-known/core.
 *
 * Khi lần đầu nhận sensor POST từ EUI64 mới, gateway gửi GET tới
 * /.well-known/core của end-device. Response (RFC 6690 link format):
 *   </s/temp>;rt="f32",</a/relay>;rt="bool",</a/fan>;rt="f32"
 *
 * Gateway map rt + URI prefix → BACnet type:
 *   s/ + f32  → AI    s/ + bool → BI
 *   a/ + f32  → AO    a/ + bool → BO
 *
 * Gọi trigger_actuator_discovery() trong OT callback (lock đã giữ).
 * ----------------------------------------------------------------------- */

typedef struct { uint8_t eui64[8]; } discover_ctx_t;

static BACNET_OBJECT_TYPE wkc_resolve_type(const char *uri, const char *rt)
{
    bool sens = (strncmp(uri, "s/", 2) == 0);
    bool act  = (strncmp(uri, "a/", 2) == 0);
    bool f32  = (strcmp(rt, "f32")  == 0);
    bool b    = (strcmp(rt, "bool") == 0);

    if (sens && f32)  return OBJECT_ANALOG_INPUT;
    if (sens && b)    return OBJECT_BINARY_INPUT;
    if (act  && f32)  return OBJECT_ANALOG_OUTPUT;
    if (act  && b)    return OBJECT_BINARY_OUTPUT;
    return OBJECT_DEVICE; /* sentinel: unknown */
}

/* Parse </uri>;rt="type",... dan gọi obj_map_auto_register_actuator cho mỗi entry.
 * Không cần OT lock (chỉ dùng bridge mutex nội bộ). */
static void parse_link_format(const char *buf, size_t len, const uint8_t eui64[8])
{
    char tmp[256];
    if (len >= sizeof(tmp)) len = sizeof(tmp) - 1;
    memcpy(tmp, buf, len);
    tmp[len] = '\0';

    int registered = 0;
    char *saveptr;
    char *tok = strtok_r(tmp, ",", &saveptr);
    while (tok) {
        while (*tok == ' ') tok++;
        char uri[24] = {0};
        char rt[8]   = {0};

        if (tok[0] == '<' && tok[1] == '/') {
            char *uri_end = strchr(tok + 2, '>');
            if (uri_end) {
                size_t ulen = (size_t)(uri_end - tok - 2);
                if (ulen < sizeof(uri)) memcpy(uri, tok + 2, ulen);

                char *attr = uri_end + 1;
                while (*attr == ';') {
                    attr++;
                    if (!strncmp(attr, "rt=\"", 4)) {
                        attr += 4;
                        char *end = strchr(attr, '"');
                        if (end) {
                            size_t rlen = (size_t)(end - attr);
                            if (rlen < sizeof(rt)) memcpy(rt, attr, rlen);
                            attr = end + 1;
                        }
                    } else {
                        while (*attr && *attr != ';') attr++;
                    }
                }
            }
        }

        if (uri[0] && rt[0]) {
            BACNET_OBJECT_TYPE type = wkc_resolve_type(uri, rt);
            if (type != OBJECT_DEVICE)
                if (obj_map_auto_register_actuator(eui64, uri, type))
                    registered++;
        }
        tok = strtok_r(NULL, ",", &saveptr);
    }

    if (registered > 0) {
        ESP_LOGI(TAG, "/.well-known/core: +%d actuator(s) registered", registered);
        bridge_save_to_nvs();
    }
}

static void on_wkc_response(void *ctx, otMessage *msg,
                             const otMessageInfo *info, otError err)
{
    (void)info;
    discover_ctx_t *dc = (discover_ctx_t *)ctx;
    if (err != OT_ERROR_NONE) {
        ESP_LOGW(TAG, "/.well-known/core: no response (eui64=%02x%02x...) err=%d",
                 dc->eui64[0], dc->eui64[1], (int)err);
        free(dc);
        return;
    }
    uint16_t offset = otMessageGetOffset(msg);
    uint16_t plen   = otMessageGetLength(msg) - offset;
    if (plen == 0 || plen > 255) {
        ESP_LOGW(TAG, "/.well-known/core: bad payload len %u", plen);
        free(dc);
        return;
    }
    char buf[256];
    otMessageRead(msg, offset, buf, plen);
    buf[plen] = '\0';
    ESP_LOGI(TAG, "/.well-known/core: %s", buf);
    parse_link_format(buf, plen, dc->eui64);
    free(dc);
}

/* Gọi trong OT callback (lock đã giữ) — KHÔNG gọi esp_openthread_lock_acquire. */
static void trigger_actuator_discovery(otInstance *inst,
                                        const otIp6Address *peer_addr,
                                        const uint8_t eui64[8])
{
    discover_ctx_t *ctx = malloc(sizeof(discover_ctx_t));
    if (!ctx) return;
    memcpy(ctx->eui64, eui64, 8);

    otMessage *omsg = otCoapNewMessage(inst, NULL);
    if (!omsg) { free(ctx); return; }

    otCoapMessageInit(omsg, OT_COAP_TYPE_CONFIRMABLE, OT_COAP_CODE_GET);
    otCoapMessageGenerateToken(omsg, OT_COAP_DEFAULT_TOKEN_LENGTH);

    if (otCoapMessageAppendUriPathOptions(omsg, ".well-known/core") != OT_ERROR_NONE) {
        otMessageFree(omsg); free(ctx); return;
    }

    otMessageInfo minfo;
    memset(&minfo, 0, sizeof(minfo));
    minfo.mPeerAddr = *peer_addr;
    minfo.mPeerPort = OT_DEFAULT_COAP_PORT;

    if (otCoapSendRequest(inst, omsg, &minfo, on_wkc_response, ctx) != OT_ERROR_NONE) {
        ESP_LOGW(TAG, "trigger_discovery: send failed");
        otMessageFree(omsg); free(ctx);
        return;
    }
    ESP_LOGI(TAG, "querying /.well-known/core eui64=%02x%02x%02x%02x%02x%02x%02x%02x",
             eui64[0], eui64[1], eui64[2], eui64[3],
             eui64[4], eui64[5], eui64[6], eui64[7]);
}

/* -----------------------------------------------------------------------
 * Struct kết hợp otCoapResource + chuỗi URI để dùng làm context.
 * Static allocation — an toàn khi pass pointer làm mContext.
 * ----------------------------------------------------------------------- */
typedef struct {
    otCoapResource res;
    char           uri[24];
} sensor_res_t;

static sensor_res_t s_sensor_res[MAX_SENSOR_RES];
static int          s_sensor_count = 0;

/* -----------------------------------------------------------------------
 * Handler nhận sensor update từ end-device.
 * Invoke từ OT task (lock đã giữ) — KHÔNG gọi lock_acquire.
 * Payload: 4 bytes float LE (analog) hoặc 1 byte uint8 (binary).
 * ----------------------------------------------------------------------- */
static void sensor_resource_handler(void *ctx, otMessage *msg,
                                     const otMessageInfo *info)
{
    const sensor_res_t *sr = (sensor_res_t *)ctx;

    otCoapCode code = otCoapMessageGetCode(msg);
    if (code != OT_COAP_CODE_POST && code != OT_COAP_CODE_PUT) {
        ESP_LOGW(TAG, "%s: unexpected method 0x%02x", sr->uri, (unsigned)code);
        return;
    }

    uint16_t offset = otMessageGetOffset(msg);
    uint16_t plen   = otMessageGetLength(msg) - offset;

    if (plen != 4 && plen != 1) {
        ESP_LOGW(TAG, "%s: bad payload len %u (expect 1 or 4)", sr->uri, plen);
        goto respond;
    }

    uint8_t buf[4] = {0};
    otMessageRead(msg, offset, buf, plen);

    bridge_msg_t bm;
    memset(&bm, 0, sizeof bm);
    bm.dir            = THREAD_TO_BACNET;
    bm.ts_enqueued_us = esp_timer_get_time();
    extract_eui64_from_iid(&info->mPeerAddr, bm.eui64);
    strncpy(bm.uri, sr->uri, sizeof(bm.uri) - 1);

    int8_t rssi = otMessageGetRss(msg);
    metrics_record_sensor_rx(rssi);

    if (plen == 4) {
        memcpy(&bm.value.f, buf, sizeof(float));
        ESP_LOGI(TAG, "sensor %s value=%.3f rssi=%d eui64=%02x%02x%02x%02x%02x%02x%02x%02x",
                 sr->uri, bm.value.f, (int)rssi,
                 bm.eui64[0], bm.eui64[1], bm.eui64[2], bm.eui64[3],
                 bm.eui64[4], bm.eui64[5], bm.eui64[6], bm.eui64[7]);
    } else {
        bm.value.b = (buf[0] != 0);
        bm.value.f = bm.value.b ? 1.0f : 0.0f;
        ESP_LOGI(TAG, "sensor %s value=%s rssi=%d eui64=%02x%02x%02x%02x%02x%02x%02x%02x",
                 sr->uri, bm.value.b ? "true" : "false", (int)rssi,
                 bm.eui64[0], bm.eui64[1], bm.eui64[2], bm.eui64[3],
                 bm.eui64[4], bm.eui64[5], bm.eui64[6], bm.eui64[7]);
    }

    bool is_new = obj_map_auto_register(bm.eui64, bm.uri, (uint8_t)plen);
    if (xQueueSend(g_thread_to_bacnet_q, &bm, 0) != pdTRUE)
        metrics_record_queue_full(true);

    /* Khi EUI64 mới được học (wildcard promote / re-assoc / brand new) mà chưa
     * có actuator entry nào với EUI64 thật → query /.well-known/core để tự
     * discover actuator, không cần provision tay. */
    if (is_new && !obj_map_has_actuator(bm.eui64))
        trigger_actuator_discovery(esp_openthread_get_instance(),
                                   &info->mPeerAddr, bm.eui64);

respond:
    if (otCoapMessageGetType(msg) == OT_COAP_TYPE_CONFIRMABLE) {
        otInstance *inst = esp_openthread_get_instance();
        otMessage *resp  = otCoapNewMessage(inst, NULL);
        if (resp) {
            otCoapMessageInitResponse(resp, msg,
                                      OT_COAP_TYPE_ACKNOWLEDGMENT,
                                      OT_COAP_CODE_CHANGED);
            if (otCoapSendResponse(inst, resp, info) != OT_ERROR_NONE)
                otMessageFree(resp);
        }
    }
}

/* -----------------------------------------------------------------------
 * Đăng ký 1 sensor resource lên CoAP server.
 * Gọi trong OT lock (thread_coap_init đã acquire).
 * uri_path: e.g. "s/temp", "s/relay" (KHÔNG có dấu / đầu).
 * ----------------------------------------------------------------------- */
static void register_sensor_resource(otInstance *inst, const char *uri_path)
{
    if (s_sensor_count >= MAX_SENSOR_RES) {
        ESP_LOGW(TAG, "register_sensor_resource: table full"); return;
    }
    sensor_res_t *sr = &s_sensor_res[s_sensor_count++];
    strncpy(sr->uri, uri_path, sizeof(sr->uri) - 1);

    sr->res.mUriPath = sr->uri;
    sr->res.mHandler = sensor_resource_handler;
    sr->res.mContext = sr;
    sr->res.mNext    = NULL;

    otCoapAddResource(inst, &sr->res);
    ESP_LOGI(TAG, "CoAP resource: /%s", uri_path);
}

/* -----------------------------------------------------------------------
 * Callback for obj_map_for_each_sensor — registers one CoAP resource.
 * ctx is the otInstance pointer.
 * ----------------------------------------------------------------------- */
static bool register_sensor_cb(const char *uri, void *ctx)
{
    register_sensor_resource((otInstance *)ctx, uri);
    return true;   /* continue iterating */
}

/* -----------------------------------------------------------------------
 * thread_coap_init — gọi 1 lần sau OPENTHREAD_EVENT_START, trong OT lock.
 * ----------------------------------------------------------------------- */
esp_err_t thread_coap_init(otInstance *inst)
{
    otError err = otCoapStart(inst, OT_DEFAULT_COAP_PORT);
    if (err != OT_ERROR_NONE && err != OT_ERROR_ALREADY) {
        ESP_LOGE(TAG, "otCoapStart: %d", (int)err);
        return ESP_FAIL;
    }

    /* Register one CoAP resource per sensor entry in the provisioning map.
     * Map is populated by bridge_provision_from_nvs() before OT starts. */
    obj_map_for_each_sensor(register_sensor_cb, inst);

    ESP_LOGI(TAG, "CoAP server up (port %u)", OT_DEFAULT_COAP_PORT);
    return ESP_OK;
}

/* -----------------------------------------------------------------------
 * thread_app_task — vòng lặp chờ actuator command, gửi CoAP PUT.
 * Chạy trên core 0 (OT task thường pinned core 0 — pin cùng core để
 * giảm latency khi acquire lock, nhưng lock release nhanh nên OK).
 * ----------------------------------------------------------------------- */
static void thread_app_task(void *arg)
{
    ESP_LOGI(TAG, "thread_app_task started");
    int64_t last_hwm_us = 0;

    for (;;) {
        bridge_msg_t m;
        bool got = (xQueueReceive(g_bridge_to_thread_q, &m, pdMS_TO_TICKS(200)) == pdTRUE);

        /* Resource stats (5.2.5) — sampled here so it runs even when the
         * queue is idle (200 ms poll period keeps this close to 1/s). */
        int64_t now_us = esp_timer_get_time();
        if (now_us - last_hwm_us >= 1000000LL) {
            metrics_record_stack_hwm(GW_TASK_THREAD_APP, uxTaskGetStackHighWaterMark(NULL));
            last_hwm_us = now_us;
        }

        if (!got) continue;
        if (m.dir != BACNET_TO_THREAD) continue;

        /* g_thread_disabled = true nghĩa là esp_openthread_start() chưa từng
         * chạy (RCP auto-flash hết lượt — xem main.c). esp_openthread_lock_acquire()
         * và esp_openthread_get_instance() KHÔNG hợp lệ trong trường hợp này —
         * gọi vào sẽ crash. Drop lệnh actuator, không có Thread để gửi tới. */
        if (g_thread_disabled) {
            ESP_LOGW(TAG, "Thread disabled (RCP unavailable) — drop actuator uri=%s", m.uri);
            continue;
        }

        /* Retry: chờ trước khi gửi lại để end-device kịp reattach. */
        if (m.retries > 0)
            vTaskDelay(pdMS_TO_TICKS(ACTUATOR_RETRY_DELAY_MS));

        /* Không gửi nếu Thread chưa attach — tránh tích lũy pending CoAP tx. */
        esp_openthread_lock_acquire(portMAX_DELAY);
        otDeviceRole role = otThreadGetDeviceRole(esp_openthread_get_instance());
        if (role == OT_DEVICE_ROLE_DISABLED || role == OT_DEVICE_ROLE_DETACHED) {
            esp_openthread_lock_release();
            ESP_LOGW(TAG, "Thread not attached (role=%d) — drop actuator uri=%s",
                     (int)role, m.uri);
            continue;
        }
        send_actuator_put(esp_openthread_get_instance(), &m);
        esp_openthread_lock_release();
    }
}

static EXT_RAM_BSS_ATTR StackType_t s_thread_app_stack[4096];
static StaticTask_t                 s_thread_app_tcb;

void thread_app_task_start(void)
{
    xTaskCreateStaticPinnedToCore(thread_app_task, "thread_coap",
                                  sizeof(s_thread_app_stack), NULL, 5,
                                  s_thread_app_stack, &s_thread_app_tcb, 0);
}
