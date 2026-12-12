/*
 * eth_manager.h  —  P2
 *
 * Call eth_manager_init() after esp_netif_init() and
 * esp_event_loop_create_default() in app_main.
 * eth_manager_get_netif() returns the DHCP-enabled netif for later use by
 * the BACnet/IP layer (P5) and the network manager (P3).
 */
#pragma once

#include "esp_err.h"
#include "esp_netif.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t    eth_manager_init(void);
esp_netif_t *eth_manager_get_netif(void);

#ifdef __cplusplus
}
#endif
