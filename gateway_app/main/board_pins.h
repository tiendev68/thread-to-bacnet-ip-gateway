/*
 * board_pins.h  —  Thread <-> BACnet/IP Gateway
 * Pin map trích & xác minh từ Gateway_Thread_BACnetIP.kicad_sch
 *
 * Dùng cho project gateway_app (ESP32-S3).
 * Các chân phía H2 (ot_rcp) dùng trong esp_ot_config.h của H2.
 *
 *   - Hướng RTS/CTS (flow-control chéo nhau).
 *   - W5500 SPI clock: bắt đầu ở 20 MHz rồi mới nâng dần.
 */
#pragma once

/* ---------- ESP32-S3  <->  W5500 (U3)  : SPI ---------- */
#define W5500_SPI_HOST        SPI2_HOST     /* FSPI; chọn host rảnh */
#define W5500_PIN_SCLK        13
#define W5500_PIN_MOSI        11
#define W5500_PIN_MISO        12
#define W5500_PIN_CS          14
#define W5500_PIN_INT          9            /* ngắt, active-low */
#define W5500_PIN_RST         10            /* reset thủ công, active-low */
#define W5500_SPI_CLOCK_MHZ   20            /* bắt đầu thấp, nâng tới 33–40 sau khi ổn */

/* ---------- ESP32-S3  <->  ESP32-H2 (U2) : link RCP (Spinel/UART) ----------
 * Dùng UART1 cho link này (UART0 đã là console/nạp ở GPIO43/44).
 * RTS/CTS chéo nhau theo tên net trong schematic.
 */
#define RCP_UART_PORT          1            /* UART_NUM_1 */
#define RCP_UART_BAUD          460800       /* khớp với H2; nâng 921600 sau */
#define RCP_PIN_TX            18            /* S3 TX -> H2 GPIO4 (RX)  (qua R1 22Ω) */
#define RCP_PIN_RX            17            /* S3 RX <- H2 GPIO5 (TX)  (qua R7 22Ω) */
#define RCP_PIN_RTS           16            /* S3 RTS -> H2 CTS (GPIO0) */
#define RCP_PIN_CTS           15            /* S3 CTS <- H2 RTS (GPIO1) */

/* ---------- Điều khiển nạp/reset H2 từ S3 (esp_rcp_update) ---------- */
#define RCP_PIN_RESET         21            /* -> H2 CHIP_EN */
#define RCP_PIN_BOOT          38            /* -> H2 GPIO9 (strap chọn chế độ nạp) */

/* ---------- LED / UI ---------- */
#define LED_RGB_PIN           48            /* WS2812B (D4) */
#define LED_H2_PIN             4            /* LED trạng thái Thread/H2 */
#define LED_W_PIN              5            /* LED trạng thái Ethernet/W5500 */

/* ---------- Strap / console (chỉ để tham khảo, không cấu hình lại) ----------
 * GPIO0  : nút BOOT (RST_WSV) — để nguyên là strap boot.
 * GPIO43 : U0TXD (console + nạp qua J4)
 * GPIO44 : U0RXD
 * Flash ngoài W25Q128 (16MB) + PSRAM APS6404 (8MB, quad) dùng bus SPI0/1
 * chuyên dụng (GPIO26–32) — KHÔNG dùng làm GPIO ứng dụng.
 */

/* =====================================================================
 *  THAM SỐ PHÍA H2 (ot_rcp) — đặt trong esp_ot_config.h của project H2
 *  Link RCP phía H2 cũng dùng UART1 (UART0 = console/nạp ở GPIO23/24).
 *
 *    radio_uart_config:
 *      port      = 1
 *      tx_pin    = 5     // H2 TX -> S3 RX(17)
 *      rx_pin    = 4     // H2 RX <- S3 TX(18)
 *      rts_pin   = 1     // H2 RTS -> S3 CTS(15)
 *      cts_pin   = 0     // H2 CTS <- S3 RTS(16)
 *      baudrate  = 460800
 *      flow ctrl = HW (CTS/RTS)
 *
 *  CHIP_EN của H2 nối tới S3 GPIO21, GPIO9(strap) tới S3 GPIO38 — đây là
 *  reset/boot phần cứng do S3 điều khiển, KHÔNG khai báo trong firmware H2.
 * ===================================================================== */
