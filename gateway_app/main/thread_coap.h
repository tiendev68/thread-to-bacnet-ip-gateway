/*
 * thread_coap.h — P4
 *
 * thread_coap_init()     — gọi 1 lần TRONG esp_openthread_lock sau OPENTHREAD_EVENT_START.
 * thread_app_task_start() — tạo FreeRTOS task; gọi sau esp_openthread_start().
 */
#pragma once

#include "esp_err.h"
#include "openthread/instance.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t thread_coap_init(otInstance *inst);
void      thread_app_task_start(void);

#ifdef __cplusplus
}
#endif
