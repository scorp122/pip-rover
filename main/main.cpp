/**
 * Pip -- Cartoon Explorer for the Waveshare ESP32-S3-LCD-2.
 *
 *   imu task  (core 0, 100 Hz)  QMI8658 -> orientation filter
 *   gps task  (core 0)          UART -> incremental UBX parser
 *   LVGL task (core 1, ~30 fps) character animation, stage render, widgets
 *
 * app_main only wires things together and then returns.
 */
#include "board.h"
#include "camera.h"
#include "brain.h"
#include "drive.h"
#include "net.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gps.h"
#include "imu.h"
#include "nvs_flash.h"
#include "ui.h"
#include "vision.h"

static const char *TAG = "main";

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "%s v%s", FW_NAME, FW_VERSION);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    board_button_init();
    imu_start();
    gps_start();
    vision_init();
    camera_start();
    drive_start();
    brain_start();

    if (!board_display_init()) {
        ESP_LOGE(TAG, "display init failed");
        return;
    }
    if (lvgl_port_lock(0)) {
        ui_start();
        lvgl_port_unlock();
    }
    net_start(); /* Wi-Fi access point + web app for the phone */

    /* let the first frame land, then fade the backlight in */
    vTaskDelay(pdMS_TO_TICKS(150));
    for (int p = 0; p <= LCD_BL_PERCENT; p += 5) {
        board_backlight(p);
        vTaskDelay(pdMS_TO_TICKS(12));
    }
    board_backlight(LCD_BL_PERCENT);
}
