/*
 * SPDX-FileCopyrightText: 2021-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 */

#pragma once

#include "esp_openthread_types.h"

#define ESP_OPENTHREAD_DEFAULT_RADIO_CONFIG()                   \
    {                                                           \
        .radio_mode = RADIO_MODE_NATIVE,                        \
    }

#if CONFIG_OPENTHREAD_RCP_UART

#ifdef CONFIG_OPENTHREAD_UART_PIN_MANUAL
#define OPENTHREAD_RCP_UART_RX_PIN  CONFIG_OPENTHREAD_UART_RX_PIN
#define OPENTHREAD_RCP_UART_TX_PIN  CONFIG_OPENTHREAD_UART_TX_PIN
#define OPENTHREAD_RCP_UART_RTS_PIN CONFIG_OPENTHREAD_UART_RTS_PIN
#define OPENTHREAD_RCP_UART_CTS_PIN CONFIG_OPENTHREAD_UART_CTS_PIN
#else
#define OPENTHREAD_RCP_UART_RX_PIN  UART_PIN_NO_CHANGE
#define OPENTHREAD_RCP_UART_TX_PIN  UART_PIN_NO_CHANGE
#define OPENTHREAD_RCP_UART_RTS_PIN UART_PIN_NO_CHANGE
#define OPENTHREAD_RCP_UART_CTS_PIN UART_PIN_NO_CHANGE
#endif

/* UART1 at 460800 baud with hardware flow control.
 * RTS/CTS pins are NOT part of esp_openthread_uart_config_t; they are
 * pre-configured via uart_set_pin() in app_main() before openthread start.
 * The openthread driver calls uart_set_pin() with UART_PIN_NO_CHANGE for
 * RTS/CTS, so the pre-configuration is preserved. */
#define ESP_OPENTHREAD_DEFAULT_HOST_CONFIG()                        \
    {                                                               \
        .host_connection_mode = HOST_CONNECTION_MODE_RCP_UART,      \
        .host_uart_config = {                                       \
            .port = 1,                                              \
            .uart_config = {                                        \
                .baud_rate           = 460800,                      \
                .data_bits           = UART_DATA_8_BITS,            \
                .parity              = UART_PARITY_DISABLE,         \
                .stop_bits           = UART_STOP_BITS_1,            \
                .flow_ctrl           = UART_HW_FLOWCTRL_CTS_RTS,    \
                .rx_flow_ctrl_thresh = 122,                         \
                .source_clk          = UART_SCLK_DEFAULT,           \
            },                                                      \
            .rx_pin = OPENTHREAD_RCP_UART_RX_PIN,                   \
            .tx_pin = OPENTHREAD_RCP_UART_TX_PIN,                   \
        },                                                          \
    }

#elif CONFIG_OPENTHREAD_RCP_SPI
#define ESP_OPENTHREAD_DEFAULT_HOST_CONFIG()                    \
    {                                                           \
        .host_connection_mode = HOST_CONNECTION_MODE_RCP_SPI,   \
        .spi_slave_config = {                                   \
            .host_device = SPI2_HOST,                           \
            .bus_config = {                                     \
                .mosi_io_num = 3,                               \
                .miso_io_num = 1,                               \
                .sclk_io_num = 0,                               \
                .quadhd_io_num = -1,                            \
                .quadwp_io_num = -1,                            \
                .isr_cpu_id = ESP_INTR_CPU_AFFINITY_AUTO,       \
            },                                                  \
            .slave_config = {                                   \
                .mode = 0,                                      \
                .spics_io_num = 2,                              \
                .queue_size = 3,                                \
                .flags = 0,                                     \
            },                                                  \
            .intr_pin = 9,                                      \
        },                                                      \
    }
#else /* CONFIG_OPENTHREAD_RCP_USB_SERIAL_JTAG */
#define ESP_OPENTHREAD_DEFAULT_HOST_CONFIG()                        \
    {                                                               \
        .host_connection_mode = HOST_CONNECTION_MODE_RCP_USB,       \
        .host_usb_config = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT(), \
    }
#endif

#define ESP_OPENTHREAD_DEFAULT_PORT_CONFIG()    \
    {                                           \
        .storage_partition_name = "nvs",        \
        .netif_queue_size = 10,                 \
        .task_queue_size = 10,                  \
    }
