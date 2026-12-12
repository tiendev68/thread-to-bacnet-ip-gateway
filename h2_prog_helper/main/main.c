/*
 * h2_prog_helper — project độc lập cho ESP32-S3.
 *
 * CHỨC NĂNG DUY NHẤT: ép ESP32-H2 vào chế độ nạp code qua UART0 riêng của H2
 * (ROM UART download mode), bằng cách điều khiển đúng 2 chân:
 *
 *     S3 GPIO21  ->  H2 CHIP_EN         (RESET)
 *     S3 GPIO38  ->  H2 GPIO9 (strap)   (BOOT, active-low = download mode)
 *
 * Đây là cùng 2 net đã dùng trong gateway_app/main/board_pins.h
 * (RCP_PIN_RESET / RCP_PIN_BOOT), nhưng project này KHÔNG đụng tới UART1
 * (Spinel/RCP), không init OpenThread, không có logic gateway nào khác.
 * Dùng khi cần nạp firmware H2 trực tiếp qua cổng UART0 riêng của H2
 * (esptool.py / idf.py -p <cổng H2> flash) mà không muốn bấm tay nút
 * BOOT + RESET trên board test mỗi lần nạp lại.
 *
 * Hành vi:
 *   - Khi khởi động: ép H2 vào download mode ngay và giữ nguyên (BOOT=low
 *     giữ liên tục nên mọi lần H2 tự reset — brown-out, watchdog... — cũng
 *     quay lại download mode, không cần lặp lại thao tác).
 *   - Bấm nút BOOT có sẵn trên board S3 (GPIO0) để đảo trạng thái: thả H2
 *     chạy firmware ứng dụng bình thường <-> ép lại vào download mode.
 */

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "h2_prog_helper"

/* Chân điều khiển H2 — xem gateway_app/main/board_pins.h (cùng schematic) */
#define H2_PIN_RESET    GPIO_NUM_21    /* -> H2 CHIP_EN */
#define H2_PIN_BOOT     GPIO_NUM_38    /* -> H2 GPIO9 (strap), active-low */

/* Nút BOOT có sẵn trên board ESP32-S3, dùng để đảo trạng thái H2 */
#define S3_BUTTON_BOOT  GPIO_NUM_0     /* active-low, pull-up nội bộ */

static bool s_h2_in_dl_mode;

static void h2_pulse_reset(void)
{
    gpio_set_level(H2_PIN_RESET, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(H2_PIN_RESET, 1);
    vTaskDelay(pdMS_TO_TICKS(100));   /* chờ H2 sample strap + khởi động */
}

static void h2_enter_download_mode(void)
{
    gpio_set_level(H2_PIN_BOOT, 0);
    h2_pulse_reset();
    s_h2_in_dl_mode = true;
    ESP_LOGI(TAG, "H2 -> DOWNLOAD MODE qua UART0 (nạp bằng esptool/idf.py bây giờ)");
}

static void h2_release_to_run(void)
{
    gpio_set_level(H2_PIN_BOOT, 1);
    h2_pulse_reset();
    s_h2_in_dl_mode = false;
    ESP_LOGI(TAG, "H2 -> chạy firmware ứng dụng bình thường");
}

void app_main(void)
{
    gpio_config_t out_cfg = {
        .pin_bit_mask = (1ULL << H2_PIN_RESET) | (1ULL << H2_PIN_BOOT),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&out_cfg));

    gpio_config_t btn_cfg = {
        .pin_bit_mask = (1ULL << S3_BUTTON_BOOT),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn_cfg));

    h2_enter_download_mode();
    ESP_LOGI(TAG, "San sang. Bam nut BOOT (GPIO0) tren S3 de dao trang thai H2.");

    while (1) {
        if (gpio_get_level(S3_BUTTON_BOOT) == 0) {
            vTaskDelay(pdMS_TO_TICKS(30));    /* debounce */
            if (gpio_get_level(S3_BUTTON_BOOT) == 0) {
                if (s_h2_in_dl_mode) {
                    h2_release_to_run();
                } else {
                    h2_enter_download_mode();
                }
                while (gpio_get_level(S3_BUTTON_BOOT) == 0) {
                    vTaskDelay(pdMS_TO_TICKS(20));   /* đợi thả nút */
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}