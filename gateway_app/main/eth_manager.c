/*
 * eth_manager.c  —  P2
 *
 * Hardware path: ESP32-S3 (SPI2/FSPI) ↔ W5500 (U3)
 *   SCLK=GPIO13  MOSI=GPIO11  MISO=GPIO12  CS=GPIO14
 *   INT=GPIO9 (active-low, pulled up on PCB)
 *   RST=GPIO10 (active-low, driven here before driver init)
 *
 * After esp_eth_start() the driver negotiates link and DHCP acquires an IP.
 * LED_W (GPIO5) mirrors link status; IP is logged on IP_EVENT_ETH_GOT_IP.
 *
 * The ETH_W5500_DEFAULT_CONFIG macro passes SPI host + device config to the
 * MAC.  The MAC driver calls spi_bus_add_device() internally, sets
 * command_bits=16 / address_bits=8 (W5500 3-byte SPI header), and owns the
 * SPI device handle for the lifetime of the driver.
 */

#include "eth_manager.h"
#include "board_pins.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_eth.h"           /* pulls in esp_eth_mac_spi.h, esp_eth_phy.h, netif_glue.h */
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"

static const char *TAG = "eth_mgr";

static esp_eth_handle_t s_eth_handle;
static esp_netif_t     *s_eth_netif;

/* --------------------------------------------------------------------------
 * LED_W (GPIO5) — on while Ethernet link is up
 * -------------------------------------------------------------------------- */

static void led_w_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = BIT64(LED_W_PIN),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(LED_W_PIN, 0);
}

static void led_w_set(bool on)
{
    gpio_set_level(LED_W_PIN, on ? 1 : 0);
}

/* --------------------------------------------------------------------------
 * W5500 hard reset via RST pin (GPIO10, active-low)
 * Must be called before esp_eth_driver_install so the chip is in a clean
 * state.  The PHY object sets reset_gpio_num=-1 to skip a second reset.
 * -------------------------------------------------------------------------- */

static void w5500_hard_reset(void)
{
    gpio_config_t io = {
        .pin_bit_mask = BIT64(W5500_PIN_RST),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(W5500_PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(W5500_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(20));   /* W5500 datasheet: ≥15 ms after RSTN↑ */
    ESP_LOGI(TAG, "W5500 hard-reset done");
}

/* --------------------------------------------------------------------------
 * Event handler: Ethernet + IP events
 * -------------------------------------------------------------------------- */

static void eth_event_handler(void *arg, esp_event_base_t base,
                              int32_t event_id, void *event_data)
{
    if (base == ETH_EVENT) {
        switch (event_id) {
        case ETHERNET_EVENT_START:
            ESP_LOGI(TAG, "Ethernet driver started");
            break;
        case ETHERNET_EVENT_STOP:
            ESP_LOGI(TAG, "Ethernet driver stopped");
            led_w_set(false);
            break;
        case ETHERNET_EVENT_CONNECTED: {
            uint8_t mac[6];
            if (esp_eth_ioctl(s_eth_handle, ETH_CMD_G_MAC_ADDR, mac) == ESP_OK) {
                ESP_LOGI(TAG, "Ethernet link up  MAC: %02x:%02x:%02x:%02x:%02x:%02x",
                         mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
            } else {
                ESP_LOGI(TAG, "Ethernet link up");
            }
            led_w_set(true);
            break;
        }
        case ETHERNET_EVENT_DISCONNECTED:
            ESP_LOGI(TAG, "Ethernet link down");
            led_w_set(false);
            break;
        default:
            break;
        }
    } else if (base == IP_EVENT && event_id == IP_EVENT_ETH_GOT_IP) {
        ip_event_got_ip_t *ev = event_data;
        ESP_LOGI(TAG, "Ethernet IP: " IPSTR "  mask " IPSTR "  gw " IPSTR,
                 IP2STR(&ev->ip_info.ip),
                 IP2STR(&ev->ip_info.netmask),
                 IP2STR(&ev->ip_info.gw));
    }
}

/* --------------------------------------------------------------------------
 * Public: eth_manager_init
 * -------------------------------------------------------------------------- */

esp_err_t eth_manager_init(void)
{
    led_w_init();
    w5500_hard_reset();

    /* SPI2 bus — dedicated to W5500 on this board */
    spi_bus_config_t bus_cfg = {
        .mosi_io_num   = W5500_PIN_MOSI,
        .miso_io_num   = W5500_PIN_MISO,
        .sclk_io_num   = W5500_PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    ESP_RETURN_ON_ERROR(
        spi_bus_initialize(W5500_SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO),
        TAG, "SPI bus init failed");

    /* SPI device config — command_bits/address_bits left 0; the W5500 MAC
     * driver overrides them to 16/8 (address + control phase of W5500 frame).
     * The MAC calls spi_bus_add_device() internally with these settings. */
    spi_device_interface_config_t dev_cfg = {
        .mode           = 0,
        .clock_speed_hz = W5500_SPI_CLOCK_MHZ * 1000 * 1000,
        .spics_io_num   = W5500_PIN_CS,
        .queue_size     = 20,
    };

    /* MAC */
    eth_w5500_config_t w5500_cfg = ETH_W5500_DEFAULT_CONFIG(W5500_SPI_HOST, &dev_cfg);
    w5500_cfg.int_gpio_num = W5500_PIN_INT;

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    /* Lower MAC rx task priority below sys_evt (5) so Ethernet IP events
     * can fire even when W5500 is receiving frames at a high rate.
     * Default is 15, which starves sys_evt on Core 0 and prevents BACnet
     * from initialising (bacnet_task blocks on g_netif_change_q forever). */
    mac_cfg.rx_task_prio = 4;
    esp_eth_mac_t *mac = esp_eth_mac_new_w5500(&w5500_cfg, &mac_cfg);
    ESP_RETURN_ON_FALSE(mac, ESP_FAIL, TAG, "W5500 MAC create failed");

    /* PHY — W5500 integrates MAC+PHY; HW reset already done above */
    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.reset_gpio_num = -1;   /* skip second reset, handled by w5500_hard_reset() */
    esp_eth_phy_t *phy = esp_eth_phy_new_w5500(&phy_cfg);
    ESP_RETURN_ON_FALSE(phy, ESP_FAIL, TAG, "W5500 PHY create failed");

    /* Ethernet driver */
    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    ESP_RETURN_ON_ERROR(
        esp_eth_driver_install(&eth_cfg, &s_eth_handle),
        TAG, "ETH driver install failed");

    /* W5500 modules often ship with all-zeros MAC (no burned-in EUI-48).
     * Set a locally-administered MAC so ARP works correctly on Windows. */
    {
        uint8_t mac_addr[6];
        esp_eth_ioctl(s_eth_handle, ETH_CMD_G_MAC_ADDR, mac_addr);
        bool all_zero = true;
        for (int i = 0; i < 6; i++) if (mac_addr[i]) { all_zero = false; break; }
        if (all_zero) {
            /* Locally-administered, unicast: bit1 of byte0 set, bit0 clear */
            static const uint8_t fallback_mac[6] = {0x02, 0xAC, 0xA7, 0x04, 0xE2, 0x60};
            esp_eth_ioctl(s_eth_handle, ETH_CMD_S_MAC_ADDR, (void *)fallback_mac);
            ESP_LOGI(TAG, "W5500 MAC was all-zeros — set fallback %02x:%02x:%02x:%02x:%02x:%02x",
                     fallback_mac[0], fallback_mac[1], fallback_mac[2],
                     fallback_mac[3], fallback_mac[4], fallback_mac[5]);
        }
    }

    /* lwIP netif with DHCP client */
    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    s_eth_netif = esp_netif_new(&netif_cfg);
    ESP_RETURN_ON_FALSE(s_eth_netif, ESP_ERR_NO_MEM, TAG, "netif create failed");

    esp_eth_netif_glue_handle_t glue = esp_eth_new_netif_glue(s_eth_handle);
    ESP_RETURN_ON_FALSE(glue, ESP_FAIL, TAG, "netif glue create failed");
    ESP_RETURN_ON_ERROR(
        esp_netif_attach(s_eth_netif, glue),
        TAG, "netif attach failed");

    /* Event registration */
    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, eth_event_handler, NULL),
        TAG, "ETH event register failed");
    ESP_RETURN_ON_ERROR(
        esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, eth_event_handler, NULL),
        TAG, "IP event register failed");

#ifdef CONFIG_ETH_USE_STATIC_IP
    /* Stop DHCP client and configure static IP before bringing link up.
     * If DHCP is still in INIT state (not yet started), stop() returns
     * ALREADY_STOPPED — that's fine, ignore it. */
    {
        esp_err_t dhcp_err = esp_netif_dhcpc_stop(s_eth_netif);
        if (dhcp_err != ESP_OK &&
            dhcp_err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED) {
            ESP_RETURN_ON_ERROR(dhcp_err, TAG, "stop DHCP client");
        }
        esp_netif_ip_info_t ip = {};
        ip.ip.addr      = inet_addr(CONFIG_ETH_STATIC_IP);
        ip.netmask.addr = inet_addr(CONFIG_ETH_STATIC_MASK);
        ip.gw.addr      = inet_addr(CONFIG_ETH_STATIC_GW);
        ESP_RETURN_ON_ERROR(
            esp_netif_set_ip_info(s_eth_netif, &ip), TAG, "set static IP");
        ESP_LOGI(TAG, "Static IP: %s / %s gw %s",
                 CONFIG_ETH_STATIC_IP, CONFIG_ETH_STATIC_MASK, CONFIG_ETH_STATIC_GW);
    }
#endif

    ESP_RETURN_ON_ERROR(esp_eth_start(s_eth_handle), TAG, "ETH start failed");

#ifdef CONFIG_ETH_USE_STATIC_IP
    ESP_LOGI(TAG, "W5500 started — static IP %s, no DHCP", CONFIG_ETH_STATIC_IP);
#else
    ESP_LOGI(TAG, "W5500 Ethernet started — waiting for link + DHCP");
#endif

    return ESP_OK;
}

esp_netif_t *eth_manager_get_netif(void)
{
    return s_eth_netif;
}
