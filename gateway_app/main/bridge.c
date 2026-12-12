/*
 * bridge.c — shared data store + inter-task queues.
 *
 * The mapping table starts with hardcoded defaults. At startup,
 * bridge_provision_from_nvs() replaces it with entries loaded from NVS
 * (namespace "gw_map", key "entries") if the key is present.
 *
 * At runtime, bridge_update_map_from_json() lets the HTTP provisioning
 * server replace the table atomically and persist it to NVS.
 *
 * NVS JSON format (stored as a string value):
 *   [
 *     {"eui64":"aabbccddeeff0011","uri":"s/temp","type":"AI","instance":1},
 *     {"eui64":"aabbccddeeff0022","uri":"s/relay","type":"BI","instance":1},
 *     {"eui64":"aabbccddeeff0033","uri":"a/fan","type":"AO","instance":1}
 *   ]
 * type strings: "AI" "BI" "AO" "BO" "AV" "BV"
 * eui64: 16 hex chars, no separators, MSB first.
 */

#include <string.h>
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs.h"
#include "cJSON.h"
#include "bridge.h"
#include "metrics.h"

static const char *TAG = "bridge";

/* ---- Queue handles (extern in bridge.h) ---- */
QueueHandle_t g_thread_to_bacnet_q;
QueueHandle_t g_bridge_to_thread_q;
QueueHandle_t g_netif_change_q;
QueueHandle_t g_bacnet_obj_create_q;

/* ---- Mapping table ------------------------------------------------------- */

#define MAX_MAP_ENTRIES 32

typedef struct {
    uint8_t            eui64[8];
    char               uri[24];
    BACNET_OBJECT_TYPE type;
    uint32_t           instance;
} map_entry_t;

static map_entry_t s_map[MAX_MAP_ENTRIES] = {
    /* EUI64 all-zeros = wildcard: match by URI only (for testing without provisioning).
     * Production: set real EUI64 via NVS JSON (POST /api/map or nvs_partition_tool). */
    { {0,0,0,0,0,0,0,0}, "s/temp",   OBJECT_ANALOG_INPUT,   1 },
    { {0,0,0,0,0,0,0,0}, "s/motion", OBJECT_BINARY_INPUT,   1 },
    { {0,0,0,0,0,0,0,0}, "a/fan",    OBJECT_ANALOG_OUTPUT,  1 },
    { {0,0,0,0,0,0,0,0}, "a/relay",  OBJECT_BINARY_OUTPUT,  1 },
};

static int s_map_count = 4;

/* Protects s_map and s_map_count for concurrent read (bacnet/coap tasks)
 * and write (HTTP provisioning handler). */
static SemaphoreHandle_t s_map_mutex;

/* Binary semaphore: signals the nvs_wr task to flush map to NVS.
 * The nvs_wr task has a small (3072 byte) stack in internal SRAM — required
 * because nvs_set_str disables the flash cache, which also disables PSRAM
 * access. Any task with a PSRAM stack (e.g. bacnet_task) MUST NOT call NVS
 * write directly. */
static SemaphoreHandle_t s_nvs_save_sem;

/* NVS writer task — stack in internal SRAM (3072 < 16384 threshold).
 * nvs_set_str disables flash cache which also disables PSRAM → any task
 * whose stack is in PSRAM (EXT_RAM_BSS_ATTR) must NOT call NVS write.
 * This task receives the signal via s_nvs_save_sem and does the write. */
static void bridge_nvs_writer_task(void *arg)
{
    (void)arg;
    for (;;) {
        xSemaphoreTake(s_nvs_save_sem, portMAX_DELAY);
        char *json = bridge_get_map_json();
        if (!json) { ESP_LOGE(TAG, "nvs_wr: OOM"); continue; }
        nvs_handle_t h;
        if (nvs_open("gw_map", NVS_READWRITE, &h) == ESP_OK) {
            if (nvs_set_str(h, "entries", json) == ESP_OK)
                nvs_commit(h);
            else
                ESP_LOGW(TAG, "nvs_wr: set_str failed");
            nvs_close(h);
        } else {
            ESP_LOGW(TAG, "nvs_wr: open failed");
        }
        free(json);

        /* Resource stats (5.2.5) — this task only wakes on an NVS save
         * request, so sample right after each write rather than on a timer. */
        metrics_record_stack_hwm(GW_TASK_NVS_WRITER, uxTaskGetStackHighWaterMark(NULL));
    }
}

void bridge_init(void)
{
    g_thread_to_bacnet_q  = xQueueCreate(16, sizeof(bridge_msg_t));
    g_bridge_to_thread_q  = xQueueCreate(8,  sizeof(bridge_msg_t));
    g_netif_change_q      = xQueueCreate(4,  sizeof(esp_netif_t *));
    g_bacnet_obj_create_q = xQueueCreate(8,  sizeof(bacnet_obj_event_t));
    s_map_mutex           = xSemaphoreCreateMutex();
    s_nvs_save_sem        = xSemaphoreCreateBinary();
    configASSERT(g_thread_to_bacnet_q && g_bridge_to_thread_q &&
                 g_netif_change_q && g_bacnet_obj_create_q &&
                 s_map_mutex && s_nvs_save_sem);
    xTaskCreate(bridge_nvs_writer_task, "nvs_wr", 3072, NULL, 3, NULL);
}

/* ---- Helpers ------------------------------------------------------------- */

static bool is_sensor_type(BACNET_OBJECT_TYPE t)
{
    return t == OBJECT_ANALOG_INPUT || t == OBJECT_BINARY_INPUT ||
           t == OBJECT_ANALOG_VALUE || t == OBJECT_BINARY_VALUE;
}

static bool eui64_is_wildcard(const uint8_t eui64[8])
{
    for (int i = 0; i < 8; i++) if (eui64[i]) return false;
    return true;
}

static const char *type_to_str(BACNET_OBJECT_TYPE t)
{
    switch (t) {
    case OBJECT_ANALOG_INPUT:   return "AI";
    case OBJECT_BINARY_INPUT:   return "BI";
    case OBJECT_ANALOG_OUTPUT:  return "AO";
    case OBJECT_BINARY_OUTPUT:  return "BO";
    case OBJECT_ANALOG_VALUE:   return "AV";
    case OBJECT_BINARY_VALUE:   return "BV";
    default:                    return "??";
    }
}

/* Parse a JSON array string into buf[0..cap-1].
 * Returns number of valid entries written (0..cap), or -1 on fatal parse error.
 * Malformed individual entries are skipped with a warning (lenient). */
static int parse_entries_json(const char *json_str,
                               map_entry_t *buf, int cap)
{
    cJSON *root = cJSON_Parse(json_str);
    if (!root || !cJSON_IsArray(root)) {
        cJSON_Delete(root);
        return -1;
    }

    int count = 0;
    cJSON *entry;
    cJSON_ArrayForEach(entry, root) {
        if (count >= cap) {
            ESP_LOGW(TAG, "map full at %d entries, remaining ignored", cap);
            break;
        }

        cJSON *jeui  = cJSON_GetObjectItemCaseSensitive(entry, "eui64");
        cJSON *juri  = cJSON_GetObjectItemCaseSensitive(entry, "uri");
        cJSON *jtype = cJSON_GetObjectItemCaseSensitive(entry, "type");
        cJSON *jinst = cJSON_GetObjectItemCaseSensitive(entry, "instance");

        if (!cJSON_IsString(jeui) || !cJSON_IsString(juri) ||
            !cJSON_IsString(jtype) || !cJSON_IsNumber(jinst)) {
            ESP_LOGW(TAG, "entry[%d] malformed — skipped", count);
            continue;
        }

        const char *hex = jeui->valuestring;
        if (strlen(hex) != 16) {
            ESP_LOGW(TAG, "entry[%d] bad eui64 length — skipped", count);
            continue;
        }
        uint8_t eui[8];
        bool ok = true;
        for (int i = 0; i < 8 && ok; i++) {
            char b[3] = { hex[i*2], hex[i*2+1], '\0' };
            char *end;
            long v = strtol(b, &end, 16);
            if (*end) ok = false;
            else eui[i] = (uint8_t)v;
        }
        if (!ok) {
            ESP_LOGW(TAG, "entry[%d] invalid hex in eui64 — skipped", count);
            continue;
        }

        BACNET_OBJECT_TYPE obj_type;
        const char *ts = jtype->valuestring;
        if      (strcmp(ts, "AI") == 0) obj_type = OBJECT_ANALOG_INPUT;
        else if (strcmp(ts, "BI") == 0) obj_type = OBJECT_BINARY_INPUT;
        else if (strcmp(ts, "AO") == 0) obj_type = OBJECT_ANALOG_OUTPUT;
        else if (strcmp(ts, "BO") == 0) obj_type = OBJECT_BINARY_OUTPUT;
        else if (strcmp(ts, "AV") == 0) obj_type = OBJECT_ANALOG_VALUE;
        else if (strcmp(ts, "BV") == 0) obj_type = OBJECT_BINARY_VALUE;
        else {
            ESP_LOGW(TAG, "entry[%d] unknown type '%s' — skipped", count, ts);
            continue;
        }

        memcpy(buf[count].eui64, eui, 8);
        strncpy(buf[count].uri, juri->valuestring, sizeof(buf[0].uri) - 1);
        buf[count].uri[sizeof(buf[0].uri) - 1] = '\0';
        buf[count].type     = obj_type;
        buf[count].instance = (uint32_t)jinst->valuedouble;
        count++;
    }
    cJSON_Delete(root);
    return count;
}

/* ---- NVS/JSON provisioning ----------------------------------------------- */

void bridge_provision_from_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open("gw_map", NVS_READONLY, &h) != ESP_OK) {
        ESP_LOGW(TAG, "NVS 'gw_map' absent — keeping %d hardcoded entries", s_map_count);
        return;
    }

    size_t json_len = 0;
    if (nvs_get_str(h, "entries", NULL, &json_len) != ESP_OK ||
        json_len == 0 || json_len > 4096) {
        ESP_LOGW(TAG, "gw_map/entries absent or too large — keeping defaults");
        nvs_close(h);
        return;
    }

    char *json_str = malloc(json_len);
    if (!json_str) {
        ESP_LOGE(TAG, "OOM allocating JSON buffer");
        nvs_close(h);
        return;
    }

    if (nvs_get_str(h, "entries", json_str, &json_len) != ESP_OK) {
        ESP_LOGE(TAG, "NVS read failed");
        free(json_str);
        nvs_close(h);
        return;
    }
    nvs_close(h);

    /* Called at boot before tasks start — no mutex needed here. */
    int count = parse_entries_json(json_str, s_map, MAX_MAP_ENTRIES);
    free(json_str);

    if (count < 0) {
        ESP_LOGE(TAG, "gw_map/entries is not a valid JSON array — keeping defaults");
        return;
    }

    /* Deduplicate: for each (uri, type) keep only the first (lowest instance).
     * Duplicates can appear when a device resets and the old auto-discovery bug
     * created a second entry instead of re-associating the existing one. */
    for (int i = 0; i < count; i++) {
        for (int j = i + 1; j < count; ) {
            if (strcmp(s_map[i].uri, s_map[j].uri) == 0 &&
                s_map[i].type == s_map[j].type) {
                ESP_LOGW(TAG, "dedup: drop %s:%lu (dup of %s:%lu)",
                         s_map[j].uri, (unsigned long)s_map[j].instance,
                         s_map[i].uri, (unsigned long)s_map[i].instance);
                memmove(&s_map[j], &s_map[j + 1],
                        (count - j - 1) * sizeof(map_entry_t));
                count--;
            } else {
                j++;
            }
        }
    }

    s_map_count = count;
    ESP_LOGI(TAG, "Provisioned %d entries from NVS", s_map_count);
}

/* ---- Runtime hot-reload (called from HTTP handler) ----------------------- */

esp_err_t bridge_update_map_from_json(const char *json)
{
    if (!json) return ESP_ERR_INVALID_ARG;

    map_entry_t *buf = malloc(sizeof(map_entry_t) * MAX_MAP_ENTRIES);
    if (!buf) return ESP_ERR_NO_MEM;

    int count = parse_entries_json(json, buf, MAX_MAP_ENTRIES);
    if (count < 0) {
        free(buf);
        return ESP_ERR_INVALID_ARG;
    }

    /* Persist to NVS before swapping the live table. */
    nvs_handle_t h;
    if (nvs_open("gw_map", NVS_READWRITE, &h) == ESP_OK) {
        if (nvs_set_str(h, "entries", json) == ESP_OK)
            nvs_commit(h);
        else
            ESP_LOGW(TAG, "NVS write failed — map updated in RAM only");
        nvs_close(h);
    } else {
        ESP_LOGW(TAG, "NVS open failed — map updated in RAM only");
    }

    xSemaphoreTake(s_map_mutex, portMAX_DELAY);
    memcpy(s_map, buf, sizeof(map_entry_t) * count);
    s_map_count = count;
    xSemaphoreGive(s_map_mutex);

    free(buf);
    ESP_LOGI(TAG, "Map hot-reloaded: %d entries", count);
    return ESP_OK;
}

/* ---- Serialize current map to JSON (caller must free()) ------------------ */

char *bridge_get_map_json(void)
{
    /* Snapshot under mutex to avoid holding the lock during cJSON allocation. */
    map_entry_t *snap = malloc(sizeof(map_entry_t) * MAX_MAP_ENTRIES);
    if (!snap) return NULL;

    xSemaphoreTake(s_map_mutex, portMAX_DELAY);
    int count = s_map_count;
    memcpy(snap, s_map, sizeof(map_entry_t) * count);
    xSemaphoreGive(s_map_mutex);

    cJSON *arr = cJSON_CreateArray();
    if (!arr) { free(snap); return NULL; }

    for (int i = 0; i < count; i++) {
        cJSON *obj = cJSON_CreateObject();
        if (!obj) { cJSON_Delete(arr); free(snap); return NULL; }

        char hex[17];
        for (int j = 0; j < 8; j++)
            snprintf(hex + j * 2, 3, "%02x", snap[i].eui64[j]);
        hex[16] = '\0';

        cJSON_AddStringToObject(obj, "eui64", hex);
        cJSON_AddStringToObject(obj, "uri",   snap[i].uri);
        cJSON_AddStringToObject(obj, "type",  type_to_str(snap[i].type));
        cJSON_AddNumberToObject(obj, "instance", (double)snap[i].instance);
        cJSON_AddItemToArray(arr, obj);
    }
    free(snap);

    char *result = cJSON_PrintUnformatted(arr);
    cJSON_Delete(arr);
    return result;
}

/* ---- Map lookup / resolve ------------------------------------------------ */

bool obj_map_lookup_by_device(const uint8_t eui64[8], const char *uri, obj_ref_t *out)
{
    xSemaphoreTake(s_map_mutex, portMAX_DELAY);
    for (int i = 0; i < s_map_count; i++) {
        bool eui_ok = eui64_is_wildcard(s_map[i].eui64) ||
                      memcmp(s_map[i].eui64, eui64, 8) == 0;
        if (eui_ok && strcmp(s_map[i].uri, uri) == 0) {
            out->type     = s_map[i].type;
            out->instance = s_map[i].instance;
            xSemaphoreGive(s_map_mutex);
            return true;
        }
    }
    xSemaphoreGive(s_map_mutex);
    return false;
}

bool obj_map_resolve_device(const obj_ref_t *o, uint8_t eui64_out[8],
                            char *uri_out, size_t uri_cap)
{
    xSemaphoreTake(s_map_mutex, portMAX_DELAY);
    for (int i = 0; i < s_map_count; i++) {
        if (s_map[i].type == o->type && s_map[i].instance == o->instance) {
            memcpy(eui64_out, s_map[i].eui64, 8);
            strncpy(uri_out, s_map[i].uri, uri_cap - 1);
            uri_out[uri_cap - 1] = '\0';
            xSemaphoreGive(s_map_mutex);
            return true;
        }
    }
    xSemaphoreGive(s_map_mutex);
    return false;
}

/* ---- Auto-discovery ------------------------------------------------------ */

bool obj_map_auto_register(const uint8_t eui64[8], const char *uri,
                           uint8_t payload_len)
{
    /* Chỉ học sensor (s/). Actuator (a/) cần EUI64 thật để CoAP PUT đúng địa chỉ
     * — không thể suy ra từ traffic vì gateway là bên gửi, không nhận. */
    if (strncmp(uri, "s/", 2) != 0) return false;

    BACNET_OBJECT_TYPE type = (payload_len == 4) ? OBJECT_ANALOG_INPUT
                                                 : OBJECT_BINARY_INPUT;

    xSemaphoreTake(s_map_mutex, portMAX_DELAY);

    /* 1. Đã có entry khớp EUI64 thật + URI → không làm gì. */
    for (int i = 0; i < s_map_count; i++) {
        if (!eui64_is_wildcard(s_map[i].eui64) &&
            memcmp(s_map[i].eui64, eui64, 8) == 0 &&
            strcmp(s_map[i].uri, uri) == 0) {
            xSemaphoreGive(s_map_mutex);
            return false;
        }
    }

    bacnet_obj_event_t ev;

    /* 2. Có wildcard entry cùng URI + type → promote (thay EUI64, giữ instance).
     * BACnet object đã tồn tại (tạo lúc init), chỉ cần save NVS. */
    for (int i = 0; i < s_map_count; i++) {
        if (eui64_is_wildcard(s_map[i].eui64) &&
            strcmp(s_map[i].uri, uri) == 0 &&
            s_map[i].type == type) {
            memcpy(s_map[i].eui64, eui64, 8);
            ev = (bacnet_obj_event_t){ type, s_map[i].instance, false };
            xSemaphoreGive(s_map_mutex);
            ESP_LOGI(TAG, "auto-promoted %s → %s:%lu eui64=%02x%02x%02x%02x%02x%02x%02x%02x",
                     uri, (type == OBJECT_ANALOG_INPUT) ? "AI" : "BI",
                     (unsigned long)ev.instance,
                     eui64[0], eui64[1], eui64[2], eui64[3],
                     eui64[4], eui64[5], eui64[6], eui64[7]);
            metrics_record_autodiscovery(true);
            xQueueSend(g_bacnet_obj_create_q, &ev, 0);
            return true;
        }
    }

    /* 3. Re-association — cùng URI+type nhưng EUI64 khác (device reset / IID thay đổi).
     * Cập nhật EUI64 tại chỗ, giữ nguyên instance → BACnet object AI/BI không đổi. */
    for (int i = 0; i < s_map_count; i++) {
        if (!eui64_is_wildcard(s_map[i].eui64) &&
            strcmp(s_map[i].uri, uri) == 0 &&
            s_map[i].type == type) {
            uint8_t old[8];
            memcpy(old, s_map[i].eui64, 8);
            memcpy(s_map[i].eui64, eui64, 8);
            ev = (bacnet_obj_event_t){ type, s_map[i].instance, false };
            xSemaphoreGive(s_map_mutex);
            metrics_record_autodiscovery(true);
            ESP_LOGI(TAG, "re-assoc %s → %s:%lu old=%02x%02x%02x%02x%02x%02x%02x%02x new=%02x%02x%02x%02x%02x%02x%02x%02x",
                     uri, (type == OBJECT_ANALOG_INPUT) ? "AI" : "BI",
                     (unsigned long)ev.instance,
                     old[0], old[1], old[2], old[3], old[4], old[5], old[6], old[7],
                     eui64[0], eui64[1], eui64[2], eui64[3],
                     eui64[4], eui64[5], eui64[6], eui64[7]);
            xQueueSend(g_bacnet_obj_create_q, &ev, 0);
            return true;
        }
    }

    /* 4. Hoàn toàn mới → thêm entry, instance = max hiện tại + 1. */
    if (s_map_count >= MAX_MAP_ENTRIES) {
        xSemaphoreGive(s_map_mutex);
        ESP_LOGW(TAG, "auto_register: map full (%d entries)", MAX_MAP_ENTRIES);
        return false;
    }

    uint32_t max_inst = 0;
    for (int i = 0; i < s_map_count; i++) {
        if (s_map[i].type == type && s_map[i].instance > max_inst)
            max_inst = s_map[i].instance;
    }
    uint32_t new_inst = max_inst + 1;

    map_entry_t *e = &s_map[s_map_count++];
    memcpy(e->eui64, eui64, 8);
    strncpy(e->uri, uri, sizeof(e->uri) - 1);
    e->uri[sizeof(e->uri) - 1] = '\0';
    e->type     = type;
    e->instance = new_inst;

    ev = (bacnet_obj_event_t){ type, new_inst, true };
    xSemaphoreGive(s_map_mutex);

    ESP_LOGI(TAG, "auto-learned %s → %s:%lu eui64=%02x%02x%02x%02x%02x%02x%02x%02x",
             uri, (type == OBJECT_ANALOG_INPUT) ? "AI" : "BI",
             (unsigned long)new_inst,
             eui64[0], eui64[1], eui64[2], eui64[3],
             eui64[4], eui64[5], eui64[6], eui64[7]);
    metrics_record_autodiscovery(false);
    xQueueSend(g_bacnet_obj_create_q, &ev, 0);
    return true;
}

void bridge_save_to_nvs(void)
{
    /* Signal the nvs_wr task — do NOT write NVS here. This function may be
     * called from bacnet_task whose stack is in PSRAM (EXT_RAM_BSS_ATTR).
     * nvs_set_str disables flash cache → PSRAM inaccessible → assert crash.
     * The nvs_wr task (xTaskCreate, 3072-byte internal-SRAM stack) is safe. */
    if (s_nvs_save_sem)
        xSemaphoreGive(s_nvs_save_sem);
}

/* ---- Actuator auto-discovery --------------------------------------------- */

bool obj_map_has_actuator(const uint8_t eui64[8])
{
    xSemaphoreTake(s_map_mutex, portMAX_DELAY);
    for (int i = 0; i < s_map_count; i++) {
        if (!is_sensor_type(s_map[i].type) &&
            !eui64_is_wildcard(s_map[i].eui64) &&
            memcmp(s_map[i].eui64, eui64, 8) == 0) {
            xSemaphoreGive(s_map_mutex);
            return true;
        }
    }
    xSemaphoreGive(s_map_mutex);
    return false;
}

bool obj_map_auto_register_actuator(const uint8_t eui64[8], const char *uri,
                                     BACNET_OBJECT_TYPE type)
{
    if (is_sensor_type(type)) return false;

    xSemaphoreTake(s_map_mutex, portMAX_DELAY);
    bacnet_obj_event_t ev;

    /* 1. Đã có entry khớp EUI64 thật + URI + type → no-op */
    for (int i = 0; i < s_map_count; i++) {
        if (!eui64_is_wildcard(s_map[i].eui64) &&
            memcmp(s_map[i].eui64, eui64, 8) == 0 &&
            strcmp(s_map[i].uri, uri) == 0 &&
            s_map[i].type == type) {
            xSemaphoreGive(s_map_mutex);
            return false;
        }
    }

    /* 2. Wildcard entry cùng URI+type → promote (giữ instance, chỉ gán EUI64) */
    for (int i = 0; i < s_map_count; i++) {
        if (eui64_is_wildcard(s_map[i].eui64) &&
            strcmp(s_map[i].uri, uri) == 0 &&
            s_map[i].type == type) {
            memcpy(s_map[i].eui64, eui64, 8);
            ev = (bacnet_obj_event_t){ type, s_map[i].instance, false };
            xSemaphoreGive(s_map_mutex);
            ESP_LOGI(TAG, "actuator promoted %s → %s:%lu eui64=%02x%02x%02x%02x%02x%02x%02x%02x",
                     uri, type_to_str(type), (unsigned long)ev.instance,
                     eui64[0], eui64[1], eui64[2], eui64[3],
                     eui64[4], eui64[5], eui64[6], eui64[7]);
            xQueueSend(g_bacnet_obj_create_q, &ev, 0);
            return true;
        }
    }

    /* 3. Re-association — cùng URI+type, EUI64 khác (device reset) */
    for (int i = 0; i < s_map_count; i++) {
        if (!eui64_is_wildcard(s_map[i].eui64) &&
            strcmp(s_map[i].uri, uri) == 0 &&
            s_map[i].type == type) {
            memcpy(s_map[i].eui64, eui64, 8);
            ev = (bacnet_obj_event_t){ type, s_map[i].instance, false };
            xSemaphoreGive(s_map_mutex);
            ESP_LOGI(TAG, "actuator re-assoc %s → %s:%lu eui64=%02x%02x%02x%02x%02x%02x%02x%02x",
                     uri, type_to_str(type), (unsigned long)ev.instance,
                     eui64[0], eui64[1], eui64[2], eui64[3],
                     eui64[4], eui64[5], eui64[6], eui64[7]);
            xQueueSend(g_bacnet_obj_create_q, &ev, 0);
            return true;
        }
    }

    /* 4. Hoàn toàn mới → auto-assign instance = max + 1 */
    if (s_map_count >= MAX_MAP_ENTRIES) {
        xSemaphoreGive(s_map_mutex);
        ESP_LOGW(TAG, "actuator_register: map full");
        return false;
    }

    uint32_t max_inst = 0;
    for (int i = 0; i < s_map_count; i++) {
        if (s_map[i].type == type && s_map[i].instance > max_inst)
            max_inst = s_map[i].instance;
    }
    uint32_t inst = max_inst + 1;

    map_entry_t *e = &s_map[s_map_count++];
    memcpy(e->eui64, eui64, 8);
    strncpy(e->uri, uri, sizeof(e->uri) - 1);
    e->uri[sizeof(e->uri) - 1] = '\0';
    e->type     = type;
    e->instance = inst;

    ev = (bacnet_obj_event_t){ type, inst, true };
    xSemaphoreGive(s_map_mutex);
    ESP_LOGI(TAG, "actuator learned %s → %s:%lu eui64=%02x%02x%02x%02x%02x%02x%02x%02x",
             uri, type_to_str(type), (unsigned long)inst,
             eui64[0], eui64[1], eui64[2], eui64[3],
             eui64[4], eui64[5], eui64[6], eui64[7]);
    xQueueSend(g_bacnet_obj_create_q, &ev, 0);
    return true;
}

/* ---- Map iterators ------------------------------------------------------- */

void obj_map_for_each_sensor(obj_map_sensor_cb_t cb, void *ctx)
{
    xSemaphoreTake(s_map_mutex, portMAX_DELAY);
    for (int i = 0; i < s_map_count; i++) {
        if (is_sensor_type(s_map[i].type)) {
            if (!cb(s_map[i].uri, ctx)) break;
        }
    }
    xSemaphoreGive(s_map_mutex);
}

void obj_map_for_each(obj_map_all_cb_t cb, void *ctx)
{
    xSemaphoreTake(s_map_mutex, portMAX_DELAY);
    for (int i = 0; i < s_map_count; i++) {
        if (!cb(s_map[i].type, s_map[i].instance, ctx)) break;
    }
    xSemaphoreGive(s_map_mutex);
}
