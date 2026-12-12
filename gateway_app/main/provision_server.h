#pragma once

/* Start the HTTP provisioning server on port 80.
 *
 * Endpoints:
 *   GET  /api/map     — return current mapping table as JSON
 *   POST /api/map     — replace mapping table; body = JSON array (max 4096 bytes)
 *                       persisted to NVS and applied immediately without reboot.
 *   GET  /api/metrics — runtime performance counters (latency, CoAP stats, heap)
 *
 * Call after esp_netif_init() and esp_event_loop_create_default(). */
void provision_server_start(void);
