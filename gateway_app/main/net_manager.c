/*
 * net_manager.c  —  P3: Ethernet-first + Wi-Fi STA fallback
 *
 * Policy
 * ------
 *  - Ethernet (W5500) is always preferred.
 *  - A one-shot timer (FALLBACK_DELAY_MS) starts at init and restarts whenever
 *    Ethernet gets or loses link.  If it fires without a valid Ethernet IP,
 *    Wi-Fi STA is connected.
 *  - When Ethernet regains an IP, Wi-Fi is disconnected and Ethernet becomes
 *    the active netif again.
 *
 * Active netif
 * ------------
 *  net_manager_get_active_netif() is the single source of truth consulted by
 *  BACnet/IP (P5) to bind its UDP socket.  Each change also triggers
 *  s_failover_cb (registered via net_manager_set_failover_cb).
 *
 * NVS layout for Wi-Fi credentials
 * ---------------------------------
 *  Namespace : "wifi_cfg"
 *  Key "ssid": string ≤ 32 chars
 *  Key "pass": string ≤ 64 chars
 *  Write once with nvs_set_str, then call nvs_commit.
 */

#include "net_manager.h"
#include "eth_manager.h"

#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_eth.h"
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"
#include "nvs.h"

#include <string.h>

static const char *TAG = "net_mgr";

/* Wait before starting Wi-Fi after Ethernet loses IP/link */
#define FALLBACK_DELAY_MS   15000
#define WIFI_MAX_RETRIES       5

/* ── state ───────────────────────────────────────────────────────────────── */

static esp_netif_t  *s_eth_netif    = NULL;
static esp_netif_t  *s_wifi_netif   = NULL;
static esp_netif_t  *s_active_netif = NULL;

static TimerHandle_t s_fallback_timer = NULL;

static bool s_eth_has_ip   = false;
static bool s_wifi_enabled = false;
static int  s_wifi_retry   = 0;

static void (*s_failover_cb)(esp_netif_t *) = NULL;

/* ── helpers ─────────────────────────────────────────────────────────────── */

static void set_active_netif(esp_netif_t *netif)
{
    if (netif == s_active_netif) return;
    s_active_netif = netif;
    if (netif) {
        esp_netif_set_default_netif(netif);
        ESP_LOGI(TAG, "Active netif → %s", esp_netif_get_desc(netif));
    } else {
        ESP_LOGW(TAG, "Active netif → (none)");
    }
    if (s_failover_cb) s_failover_cb(netif);
}

static bool load_wifi_creds(char ssid[33], char pass[65])
{
    nvs_handle_t h;
    if (nvs_open("wifi_cfg", NVS_READONLY, &h) != ESP_OK) return false;
    size_t sl = 33, pl = 65;
    bool ok = (nvs_get_str(h, "ssid", ssid, &sl) == ESP_OK) &&
              (nvs_get_str(h, "pass", pass, &pl) == ESP_OK);
    nvs_close(h);
    return ok;
}

/* ── fallback timer ──────────────────────────────────────────────────────── */

static void fallback_timer_cb(TimerHandle_t t)
{
    if (s_eth_has_ip) return;      /* eth came up before timer fired */
    if (!s_wifi_enabled) {
        ESP_LOGW(TAG, "Eth has no IP after %d ms — no Wi-Fi creds, staying disconnected."
                 " Check DHCP server or wire WiFi creds via NVS.", FALLBACK_DELAY_MS);
        return;
    }
    ESP_LOGI(TAG, "Eth has no IP after %d ms — starting Wi-Fi", FALLBACK_DELAY_MS);
    s_wifi_retry = 0;
    esp_wifi_connect();
}

/* ── event handler ───────────────────────────────────────────────────────── */

static void net_event_handler(void *arg, esp_event_base_t base,
                              int32_t id, void *data)
{
    if (base == ETH_EVENT) {
        switch (id) {
        case ETHERNET_EVENT_CONNECTED:
            ESP_LOGI(TAG, "ETH link up");
            /* If static IP is pre-configured, the netif already has an IP address.
             * IP_EVENT_ETH_GOT_IP may not fire in all ESP-IDF versions for static
             * IP, so check immediately and activate the netif here. */
            {
                esp_netif_ip_info_t ip_info;
                if (esp_netif_get_ip_info(s_eth_netif, &ip_info) == ESP_OK &&
                    ip_info.ip.addr != 0) {
                    ESP_LOGI(TAG, "ETH static IP " IPSTR " — activating immediately",
                             IP2STR(&ip_info.ip));
                    s_eth_has_ip = true;
                    xTimerStop(s_fallback_timer, 0);
                    set_active_netif(s_eth_netif);
                    break;
                }
            }
            /* DHCP mode — restart fallback countdown to give DHCP time */
            xTimerReset(s_fallback_timer, 0);
            break;

        case ETHERNET_EVENT_DISCONNECTED:
            ESP_LOGI(TAG, "ETH link down");
            s_eth_has_ip = false;
            xTimerReset(s_fallback_timer, 0);
            break;
        }
    }
    else if (base == IP_EVENT) {
        switch (id) {
        case IP_EVENT_ETH_GOT_IP: {
            ip_event_got_ip_t *ev = data;
            ESP_LOGI(TAG, "ETH IP: " IPSTR, IP2STR(&ev->ip_info.ip));
            s_eth_has_ip = true;
            xTimerStop(s_fallback_timer, 0);
            set_active_netif(s_eth_netif);
            /* Gracefully drop Wi-Fi if it was carrying traffic */
            if (s_wifi_enabled) esp_wifi_disconnect();
            break;
        }

        case IP_EVENT_ETH_LOST_IP:
            ESP_LOGW(TAG, "ETH lost IP");
            s_eth_has_ip = false;
            xTimerReset(s_fallback_timer, 0);
            break;

        case IP_EVENT_STA_GOT_IP: {
            ip_event_got_ip_t *ev = data;
            ESP_LOGI(TAG, "Wi-Fi IP: " IPSTR, IP2STR(&ev->ip_info.ip));
            s_wifi_retry = 0;
            /* Only take over if Ethernet has no IP */
            if (!s_eth_has_ip) set_active_netif(s_wifi_netif);
            break;
        }

        case IP_EVENT_STA_LOST_IP:
            ESP_LOGW(TAG, "Wi-Fi lost IP");
            if (s_active_netif == s_wifi_netif) set_active_netif(NULL);
            break;
        }
    }
    else if (base == WIFI_EVENT) {
        switch (id) {
        case WIFI_EVENT_STA_CONNECTED:
            ESP_LOGI(TAG, "Wi-Fi associated — waiting for IP");
            break;

        case WIFI_EVENT_STA_DISCONNECTED: {
            wifi_event_sta_disconnected_t *ev = data;
            ESP_LOGW(TAG, "Wi-Fi disconnected (reason %d)", (int)ev->reason);
            /* Retry if Ethernet is still absent */
            if (!s_eth_has_ip && s_wifi_enabled &&
                s_wifi_retry < WIFI_MAX_RETRIES) {
                s_wifi_retry++;
                ESP_LOGI(TAG, "Wi-Fi retry %d/%d", s_wifi_retry, WIFI_MAX_RETRIES);
                esp_wifi_connect();
            }
            break;
        }
        }
    }
}

/* ── public API ──────────────────────────────────────────────────────────── */

esp_err_t net_manager_init(void)
{
    s_eth_netif = eth_manager_get_netif();

    /* Create Wi-Fi STA netif before esp_wifi_init */
    s_wifi_netif = esp_netif_create_default_wifi_sta();
    ESP_RETURN_ON_FALSE(s_wifi_netif, ESP_ERR_NO_MEM, TAG, "wifi netif create");

    /* Init Wi-Fi driver */
    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&wcfg), TAG, "esp_wifi_init");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "wifi set mode");

    /* Load credentials; configure STA only if they exist */
    static char ssid[33], pass[65];
    s_wifi_enabled = load_wifi_creds(ssid, pass);
    if (s_wifi_enabled) {
        wifi_config_t wc = {0};
        strncpy((char *)wc.sta.ssid,     ssid, sizeof(wc.sta.ssid) - 1);
        strncpy((char *)wc.sta.password, pass, sizeof(wc.sta.password) - 1);
        ESP_RETURN_ON_ERROR(
            esp_wifi_set_config(WIFI_IF_STA, &wc), TAG, "wifi set config");
        ESP_LOGI(TAG, "Wi-Fi fallback: SSID=\"%s\"", ssid);
    } else {
        ESP_LOGW(TAG, "NVS key wifi_cfg/{ssid,pass} absent — Wi-Fi fallback disabled");
    }

    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "esp_wifi_start");

    /* One-shot timer; starts immediately so boot-without-Eth triggers fallback */
    s_fallback_timer = xTimerCreate("net_fb",
                                    pdMS_TO_TICKS(FALLBACK_DELAY_MS),
                                    pdFALSE,  /* one-shot */
                                    NULL,
                                    fallback_timer_cb);
    ESP_RETURN_ON_FALSE(s_fallback_timer, ESP_FAIL, TAG, "timer create");
    xTimerStart(s_fallback_timer, 0);

    /* Subscribe to all three event bases */
    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(ETH_EVENT,  ESP_EVENT_ANY_ID, net_event_handler, NULL),
        TAG, "eth event reg");
    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(IP_EVENT,   ESP_EVENT_ANY_ID, net_event_handler, NULL),
        TAG, "ip event reg");
    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, net_event_handler, NULL),
        TAG, "wifi event reg");

    ESP_LOGI(TAG, "Started — eth-first, wifi fallback %s, delay %d ms",
             s_wifi_enabled ? "ON" : "OFF", FALLBACK_DELAY_MS);
    return ESP_OK;
}

esp_netif_t *net_manager_get_active_netif(void)
{
    return s_active_netif;
}

void net_manager_set_failover_cb(void (*cb)(esp_netif_t *new_netif))
{
    s_failover_cb = cb;
}
