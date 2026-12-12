/*
 * bacnet_task.c  —  BACnet lifecycle in a single FreeRTOS task.
 *
 * Startup sequence
 * ----------------
 * 1. Register service handlers.
 * 2. Block on g_netif_change_q until net_mgr delivers the first active netif
 *    (main.c enqueues it after registering the failover callback).
 * 3. Call datalink_init() → bip_init(); retry if not yet IP.
 * 4. Enter the main loop.
 *
 * Data flow
 * ---------
 * Sensor  : thread_coap → g_thread_to_bacnet_q → apply_sensor_update → AI/BI + COV
 * Actuator: WriteProperty AO/BO → gateway_wp_handler → bacnet_on_output_written
 *           → g_bridge_to_thread_q → thread_app_task → CoAP PUT
 * Failover: net_mgr → g_netif_change_q → bacnet_bip_reinit_on_failover
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "esp_netif.h"

#include "bacnet/datalink/datalink.h"
#include "bacnet/npdu.h"
#include "bacnet/apdu.h"
#include "bacnet/wp.h"
#include "bacnet/basic/services.h"
#include "bacnet/basic/object/device.h"
#include "bacnet/basic/object/ai.h"
#include "bacnet/basic/object/bi.h"
#include "bacnet/basic/object/ao.h"
#include "bacnet/basic/object/bo.h"
#include "bacnet/basic/tsm/tsm.h"
#include "bacnet/bacenum.h"

#include "bridge.h"
#include "esp_timer.h"
#include "metrics.h"

static const char *TAG = "bacnet";
static uint8_t s_rx[1476];   /* MAX_APDU for BIP */

/* -----------------------------------------------------------------------
 * gateway_wp_handler
 *
 * Wraps the standard handler_write_property so that successful writes
 * to AO/BO present-value are forwarded to the Thread actuator via the
 * bridge queue.  All other handling (error responses, unknown objects)
 * is delegated to the standard handler unchanged.
 *
 * The read-back after the standard handler is intentional: if the write
 * was rejected (Out-Of-Service false, wrong type, etc.) the present-value
 * is unchanged, so the bridge receives a no-op PUT — harmless and idempotent.
 * ----------------------------------------------------------------------- */
static void gateway_wp_handler(uint8_t *service, uint16_t len,
                                BACNET_ADDRESS *src,
                                BACNET_CONFIRMED_SERVICE_DATA *sd)
{
    /* Forwarding to Thread is done inside gateway_ao/bo_write_property.
     * Avoid a second BACNET_WRITE_PROPERTY_DATA (~1.5 KB) on the stack here. */
    handler_write_property(service, len, src, sd);
}

/* Decode a BACnet application-tagged REAL from raw bytes (no BACNET_APPLICATION_DATA_VALUE
 * on the stack — that struct embeds a 1470-byte character-string buffer).
 * BACnet REAL tag byte = 0x44 (tag#4, app class, len=4), followed by 4 bytes big-endian. */
static bool decode_bac_real(const uint8_t *d, int dlen, float *out)
{
    if (dlen < 5 || d[0] != 0x44) return false;
    uint32_t tmp = ((uint32_t)d[1] << 24) | ((uint32_t)d[2] << 16) |
                   ((uint32_t)d[3] <<  8) |  (uint32_t)d[4];
    memcpy(out, &tmp, 4);
    return true;
}

static bool gateway_ao_write_property(BACNET_WRITE_PROPERTY_DATA *wp_data)
{
    if (wp_data->object_property != PROP_PRESENT_VALUE)
        return Analog_Output_Write_Property(wp_data);

    uint8_t prio = wp_data->priority;
    if (prio == 0 || prio > 16) prio = 8;

    const uint8_t *d    = wp_data->application_data;
    int            dlen = wp_data->application_data_len;

    ESP_LOGI(TAG, "AO WP prio=%u datalen=%u byte0=0x%02x",
             prio, dlen, dlen > 0 ? d[0] : 0xFFu);

    float fval;
    if (decode_bac_real(d, dlen, &fval)) {
        ESP_LOGI(TAG, "AO PV write prio=%u val=%.3f", prio, fval);
        Analog_Output_Present_Value_Set(wp_data->object_instance, fval, prio);
        value_u v = { .f = fval };
        bacnet_on_output_written(OBJECT_ANALOG_OUTPUT, wp_data->object_instance, v);
        return true;
    }
    /* NULL tag (0x00) = relinquish at this priority */
    if (dlen >= 1 && d[0] == 0x00) {
        ESP_LOGI(TAG, "AO PV relinquish prio=%u", prio);
        Analog_Output_Present_Value_Relinquish(wp_data->object_instance, prio);
        return true;
    }

    ESP_LOGW(TAG, "AO WP: unhandled tag 0x%02x len=%d", dlen > 0 ? d[0] : 0xFFu, dlen);
    wp_data->error_class = ERROR_CLASS_PROPERTY;
    wp_data->error_code  = ERROR_CODE_INVALID_DATA_TYPE;
    return false;
}

static bool gateway_bo_write_property(BACNET_WRITE_PROPERTY_DATA *wp_data)
{
    if (wp_data->object_property != PROP_PRESENT_VALUE)
        return Binary_Output_Write_Property(wp_data);

    uint8_t prio = wp_data->priority;
    if (prio == 0 || prio > 16) prio = 8;

    const uint8_t *d    = wp_data->application_data;
    int            dlen = wp_data->application_data_len;

    ESP_LOGI(TAG, "BO WP prio=%u datalen=%u byte0=0x%02x",
             prio, dlen, dlen > 0 ? d[0] : 0xFFu);

    /* BACnet application-tagged Enumerated: 0x91 (tag#9, app, len=1) + value byte */
    if (dlen >= 2 && d[0] == 0x91) {
        bool active = (d[1] != 0);
        ESP_LOGI(TAG, "BO PV write prio=%u val=%s", prio, active ? "ACTIVE" : "INACTIVE");
        Binary_Output_Present_Value_Set(wp_data->object_instance,
                                        active ? BINARY_ACTIVE : BINARY_INACTIVE, prio);
        value_u v = { .f = active ? 1.0f : 0.0f, .b = active };
        bacnet_on_output_written(OBJECT_BINARY_OUTPUT, wp_data->object_instance, v);
        return true;
    }
    /* NULL tag (0x00) = relinquish at this priority */
    if (dlen >= 1 && d[0] == 0x00) {
        ESP_LOGI(TAG, "BO PV relinquish prio=%u", prio);
        Binary_Output_Present_Value_Relinquish(wp_data->object_instance, prio);
        return true;
    }

    ESP_LOGW(TAG, "BO WP: unhandled tag 0x%02x len=%d", dlen > 0 ? d[0] : 0xFFu, dlen);
    wp_data->error_class = ERROR_CLASS_PROPERTY;
    wp_data->error_code  = ERROR_CODE_INVALID_DATA_TYPE;
    return false;
}

/* Minimal object table — only the types the gateway actually uses.
 * Passing this to Device_Init() prevents the demo objects (Command, Schedule,
 * TrendLog, Accumulator, …) from appearing in YABE. */
static object_functions_t s_gw_object_table[] = {
    { OBJECT_DEVICE, NULL,
      Device_Count, Device_Index_To_Instance,
      Device_Valid_Object_Instance_Number, Device_Object_Name,
      Device_Read_Property_Local, Device_Write_Property_Local,
      Device_Property_Lists, DeviceGetRRInfo, NULL, NULL, NULL, NULL, NULL,
      NULL, NULL, NULL, NULL, NULL },
    { OBJECT_ANALOG_INPUT, Analog_Input_Init, Analog_Input_Count,
      Analog_Input_Index_To_Instance, Analog_Input_Valid_Instance,
      Analog_Input_Object_Name, Analog_Input_Read_Property,
      Analog_Input_Write_Property, Analog_Input_Property_Lists,
      NULL, NULL,
      Analog_Input_Encode_Value_List, Analog_Input_Change_Of_Value,
      Analog_Input_Change_Of_Value_Clear, Analog_Input_Intrinsic_Reporting,
      NULL, NULL, NULL, NULL, NULL },
    { OBJECT_BINARY_INPUT, Binary_Input_Init, Binary_Input_Count,
      Binary_Input_Index_To_Instance, Binary_Input_Valid_Instance,
      Binary_Input_Object_Name, Binary_Input_Read_Property,
      Binary_Input_Write_Property, Binary_Input_Property_Lists,
      NULL, NULL,
      Binary_Input_Encode_Value_List, Binary_Input_Change_Of_Value,
      Binary_Input_Change_Of_Value_Clear, NULL,
      NULL, NULL, NULL, NULL, NULL },
    { OBJECT_ANALOG_OUTPUT, Analog_Output_Init, Analog_Output_Count,
      Analog_Output_Index_To_Instance, Analog_Output_Valid_Instance,
      Analog_Output_Object_Name, Analog_Output_Read_Property,
      gateway_ao_write_property, Analog_Output_Property_Lists,
      NULL, NULL,
      Analog_Output_Encode_Value_List, Analog_Output_Change_Of_Value,
      Analog_Output_Change_Of_Value_Clear, NULL,
      NULL, NULL, NULL, NULL, NULL },
    { OBJECT_BINARY_OUTPUT, Binary_Output_Init, Binary_Output_Count,
      Binary_Output_Index_To_Instance, Binary_Output_Valid_Instance,
      Binary_Output_Object_Name, Binary_Output_Read_Property,
      gateway_bo_write_property, Binary_Output_Property_Lists,
      NULL, NULL,
      Binary_Output_Encode_Value_List, Binary_Output_Change_Of_Value,
      Binary_Output_Change_Of_Value_Clear, NULL,
      NULL, NULL, NULL, NULL, NULL },
    { MAX_BACNET_OBJECT_TYPE, NULL, NULL, NULL, NULL, NULL, NULL, NULL,
      NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL, NULL },
};

/* Create one BACnet object for each map entry. Called from init_service_handlers
 * via obj_map_for_each — replaces hardcoded Create(1) calls so that any
 * additional instances persisted in NVS (e.g. auto-discovered AI2) also get
 * created on reboot without manual provisioning. */
static bool create_bacnet_object_cb(BACNET_OBJECT_TYPE type, uint32_t instance,
                                    void *ctx)
{
    (void)ctx;
    switch (type) {
    case OBJECT_ANALOG_INPUT:
        Analog_Input_Create(instance);
        Analog_Input_COV_Increment_Set(instance, 0.0f);
        break;
    case OBJECT_BINARY_INPUT:
        Binary_Input_Create(instance);
        break;
    case OBJECT_ANALOG_OUTPUT:
        Analog_Output_Create(instance);
        Analog_Output_Min_Pres_Value_Set(instance, -1e30f);
        Analog_Output_Max_Pres_Value_Set(instance,  1e30f);
        break;
    case OBJECT_BINARY_OUTPUT:
        Binary_Output_Create(instance);
        break;
    default:
        break;
    }
    return true;
}

/* ----------------------------------------------------------------------- */
static void init_service_handlers(void)
{
    Device_Init(s_gw_object_table);
    Device_Object_Name_ANSI_Init("ThreadGateway");

    /* Create BACnet objects for every entry in the provisioning map.
     * The map is loaded from NVS before tasks start (bridge_provision_from_nvs),
     * so this covers both the static defaults (AI1/BI1/AO1/BO1) and any
     * additional instances that were auto-discovered and persisted. */
    obj_map_for_each(create_bacnet_object_cb, NULL);

    apdu_set_unconfirmed_handler(SERVICE_UNCONFIRMED_WHO_IS,           handler_who_is);
    apdu_set_unconfirmed_handler(SERVICE_UNCONFIRMED_WHO_HAS,          handler_who_has);

    apdu_set_confirmed_handler(SERVICE_CONFIRMED_READ_PROPERTY,        handler_read_property);
    apdu_set_confirmed_handler(SERVICE_CONFIRMED_READ_PROP_MULTIPLE,   handler_read_property_multiple);
    apdu_set_confirmed_handler(SERVICE_CONFIRMED_WRITE_PROPERTY,       gateway_wp_handler);
    apdu_set_confirmed_handler(SERVICE_CONFIRMED_SUBSCRIBE_COV,        handler_cov_subscribe);
    apdu_set_unconfirmed_handler(SERVICE_UNCONFIRMED_COV_NOTIFICATION, handler_ucov_notification);

    apdu_set_unrecognized_service_handler_handler(handler_unrecognized_service);
}

/* Apply one sensor update from Thread to the corresponding BACnet object. */
static void apply_sensor_update(const bridge_msg_t *m)
{
    if (m->ts_enqueued_us) {
        uint32_t us = (uint32_t)(esp_timer_get_time() - m->ts_enqueued_us);
        metrics_record_t2b_latency(us);
    }

    obj_ref_t o;
    if (!obj_map_lookup_by_device(m->eui64, m->uri, &o)) return;

    switch (o.type) {
    case OBJECT_ANALOG_INPUT:
        Analog_Input_Present_Value_Set(o.instance, m->value.f);
        break;
    case OBJECT_BINARY_INPUT:
        Binary_Input_Present_Value_Set(o.instance,
            m->value.b ? BINARY_ACTIVE : BINARY_INACTIVE);
        break;
    default: break;
    }
}

/* WriteProperty on AO/BO → enqueue actuator command for thread_app_task.
 * Called from gateway_wp_handler (same task) — direct call is safe. */
void bacnet_on_output_written(BACNET_OBJECT_TYPE type, uint32_t instance, value_u v)
{
    obj_ref_t o = { .type = type, .instance = instance };
    bridge_msg_t out = {
        .dir            = BACNET_TO_THREAD,
        .value          = v,
        .ts_enqueued_us = esp_timer_get_time(),
    };
    if (obj_map_resolve_device(&o, out.eui64, out.uri, sizeof(out.uri))) {
        if (xQueueSend(g_bridge_to_thread_q, &out, 0) != pdTRUE)
            metrics_record_queue_full(false);
    }
}

static void bacnet_task(void *arg)
{
    ESP_LOGI(TAG, "bacnet_task: started");
    init_service_handlers();
    ESP_LOGI(TAG, "bacnet_task: init done, waiting for netif");

    /* Block until net_mgr delivers the initial active netif.
     * main.c enqueues it immediately after registering the failover callback,
     * handling the race where Ethernet acquires an IP before this task runs. */
    for (;;) {
        esp_netif_t *netif;
        xQueueReceive(g_netif_change_q, &netif, portMAX_DELAY);
        if (!netif) continue;
        bacnet_bip_set_active_netif(netif);
        if (datalink_init(NULL)) break;
        ESP_LOGW(TAG, "BIP init failed (no IP yet) — retrying");
    }
    ESP_LOGI(TAG, "BACnet/IP server running");

    bridge_msg_t in;
    TickType_t last_tick = xTaskGetTickCount();

    for (;;) {
        /* 0) Auto-discovered objects: create BACnet instance + persist map.
         * Enqueued by obj_map_auto_register() in OT task; processed here so
         * bacnet-stack object creation and NVS writes stay in bacnet_task. */
        bacnet_obj_event_t obj_ev;
        while (xQueueReceive(g_bacnet_obj_create_q, &obj_ev, 0) == pdTRUE) {
            if (obj_ev.need_create) {
                if (obj_ev.type == OBJECT_ANALOG_INPUT) {
                    Analog_Input_Create(obj_ev.instance);
                    Analog_Input_COV_Increment_Set(obj_ev.instance, 0.0f);
                } else if (obj_ev.type == OBJECT_BINARY_INPUT) {
                    Binary_Input_Create(obj_ev.instance);
                }
                ESP_LOGI(TAG, "auto-created %s:%lu",
                         (obj_ev.type == OBJECT_ANALOG_INPUT) ? "AI" : "BI",
                         (unsigned long)obj_ev.instance);
            }
            bridge_save_to_nvs();
        }

        /* 1) Failover: net_mgr signals a new active netif */
        esp_netif_t *new_if;
        if (xQueueReceive(g_netif_change_q, &new_if, 0) == pdTRUE) {
            if (new_if) {
                ESP_LOGW(TAG, "netif failover — re-init BIP");
                bacnet_bip_reinit_on_failover(new_if);
            }
        }

        /* 2) Drain sensor updates from Thread (non-blocking).
         * Fire handler_cov_task() immediately if any value changed so
         * subscribed clients (e.g. YABE) receive notification without
         * waiting up to 1 s for the periodic tick. */
        bool sensor_updated = false;
        while (xQueueReceive(g_thread_to_bacnet_q, &in, 0) == pdTRUE) {
            apply_sensor_update(&in);
            sensor_updated = true;
        }
        if (sensor_updated) handler_cov_task();

        /* 3) Receive and dispatch BACnet packet (10 ms timeout keeps loop alive) */
        BACNET_ADDRESS src = {0};
        uint16_t pdu_len = datalink_receive(&src, s_rx, sizeof(s_rx), 10);
        if (pdu_len) npdu_handler(&src, s_rx, pdu_len);

        /* 4) Periodic maintenance ~1 s: TSM, COV notifications, resource stats */
        TickType_t now = xTaskGetTickCount();
        if ((now - last_tick) >= pdMS_TO_TICKS(1000)) {
            tsm_timer_milliseconds(1000);
            handler_cov_timer_seconds(1);
            handler_cov_task();
            metrics_record_stack_hwm(GW_TASK_BACNET, uxTaskGetStackHighWaterMark(NULL));

            /* esp_timer/sys_evt are ESP-IDF system tasks — we don't own their
             * loop, so sample from here instead of having them self-report.
             * Handles looked up once (xTaskGetHandle does a linear scan over
             * every task, cheap enough at 1 Hz but no need to repeat it). */
            static TaskHandle_t s_h_esp_timer, s_h_sys_evt;
            if (!s_h_esp_timer) s_h_esp_timer = xTaskGetHandle("esp_timer");
            if (!s_h_sys_evt)   s_h_sys_evt   = xTaskGetHandle("sys_evt");
            if (s_h_esp_timer)
                metrics_record_stack_hwm(GW_TASK_ESP_TIMER,
                                          uxTaskGetStackHighWaterMark(s_h_esp_timer));
            if (s_h_sys_evt)
                metrics_record_stack_hwm(GW_TASK_SYS_EVT,
                                          uxTaskGetStackHighWaterMark(s_h_sys_evt));

            last_tick = now;
        }
    }
}

/* Stack in PSRAM — internal RAM is exhausted by OT FTD + wifi by the time
 * bacnet_start() is called. EXT_RAM_BSS_ATTR requires
 * CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY=y (set in sdkconfig.defaults). */
static EXT_RAM_BSS_ATTR StackType_t  s_bacnet_stack[6144];
static StaticTask_t                  s_bacnet_tcb;

void bacnet_start(void)
{
    TaskHandle_t h = xTaskCreateStaticPinnedToCore(
        bacnet_task, "bacnet", sizeof(s_bacnet_stack),
        NULL, 5, s_bacnet_stack, &s_bacnet_tcb, 1);
    if (!h)
        ESP_LOGE(TAG, "bacnet_task create FAILED");
}
