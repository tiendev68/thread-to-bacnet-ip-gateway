/*
 * net_manager.h  —  P3: Ethernet-first + Wi-Fi fallback
 *
 * Call net_manager_init() after eth_manager_init() in app_main.
 *
 * net_manager_get_active_netif() returns whichever IPv4 netif is currently
 * preferred (Ethernet > Wi-Fi).  Returns NULL if neither has an IP yet.
 *
 * net_manager_set_failover_cb() registers a single callback invoked each time
 * the active netif changes (Eth→WiFi, WiFi→Eth, or →NULL).  The BACnet/IP
 * datalink (P5) uses this to rebind its UDP socket on a new interface.
 *
 * Wi-Fi credentials are loaded from NVS namespace "wifi_cfg", keys "ssid"
 * and "pass".  If absent, Wi-Fi fallback is silently disabled (ETH only).
 */
#pragma once

#include "esp_err.h"
#include "esp_netif.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t    net_manager_init(void);
esp_netif_t *net_manager_get_active_netif(void);
void         net_manager_set_failover_cb(void (*cb)(esp_netif_t *new_netif));

#ifdef __cplusplus
}
#endif
