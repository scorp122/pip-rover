#include "board.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_rom_sys.h"
#include "esp_check.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_log.h"
#include "esp_lvgl_port.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "board";

static esp_lcd_panel_handle_t s_panel;
static SemaphoreHandle_t s_tx_done;
static volatile bool s_tx_busy;

/* SPI interrupt: the last chunk of a frame has been clocked out */
static bool IRAM_ATTR on_frame_sent(esp_lcd_panel_io_handle_t, esp_lcd_panel_io_event_data_t *, void *)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_tx_done, &woken);
    return woken == pdTRUE;
}

void board_lcd_push(const uint16_t *frame, int y0, int y1)
{
    if (y0 < 0) y0 = 0;
    if (y1 > LCD_VRES - 1) y1 = LCD_VRES - 1;
    if (y1 < y0) return;
    xSemaphoreTake(s_tx_done, 0); /* drop a stale signal */
    s_tx_busy = true;
    esp_lcd_panel_draw_bitmap(s_panel, 0, y0, LCD_HRES, y1 + 1, frame + y0 * LCD_HRES);
}

void board_lcd_wait(void)
{
    if (!s_tx_busy) return;
    if (xSemaphoreTake(s_tx_done, pdMS_TO_TICKS(250)) != pdTRUE) ESP_LOGW(TAG, "LCD transfer timeout");
    s_tx_busy = false;
}

void board_backlight(int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, (1023 * percent) / 100);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

static void backlight_init(void)
{
    ledc_timer_config_t t = {};
    t.speed_mode = LEDC_LOW_SPEED_MODE;
    t.duty_resolution = LEDC_TIMER_10_BIT;
    t.timer_num = LEDC_TIMER_0;
    t.freq_hz = 10000;
    t.clk_cfg = LEDC_AUTO_CLK;
    ESP_ERROR_CHECK(ledc_timer_config(&t));

    ledc_channel_config_t c = {};
    c.gpio_num = PIN_LCD_BL;
    c.speed_mode = LEDC_LOW_SPEED_MODE;
    c.channel = LEDC_CHANNEL_0;
    c.timer_sel = LEDC_TIMER_0;
    c.duty = 0;
    ESP_ERROR_CHECK(ledc_channel_config(&c));
}

bool board_display_init(void)
{
    backlight_init();
    s_tx_done = xSemaphoreCreateBinary();

    /* Keep the SD card deselected: it sits on the same SPI bus. */
    gpio_config_t sd = {};
    sd.pin_bit_mask = 1ULL << PIN_SD_CS;
    sd.mode = GPIO_MODE_OUTPUT;
    gpio_config(&sd);
    gpio_set_level(PIN_SD_CS, 1);

    spi_bus_config_t bus = {};
    bus.sclk_io_num = PIN_LCD_SCLK;
    bus.mosi_io_num = PIN_LCD_MOSI;
    bus.miso_io_num = PIN_LCD_MISO;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 32768; /* a frame is sent as a few large DMA chunks */
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_io_spi_config_t ioc = {};
    ioc.cs_gpio_num = PIN_LCD_CS;
    ioc.dc_gpio_num = PIN_LCD_DC;
    ioc.spi_mode = 0;
    ioc.pclk_hz = LCD_PIXEL_CLOCK_HZ;
    ioc.trans_queue_depth = 10;
    ioc.on_color_trans_done = on_frame_sent;
    ioc.lcd_cmd_bits = 8;
    ioc.lcd_param_bits = 8;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_HOST, &ioc, &io));

    esp_lcd_panel_dev_config_t pc = {};
    pc.reset_gpio_num = PIN_LCD_RST;
    pc.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    pc.bits_per_pixel = 16;
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io, &pc, &s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(s_panel, true)); /* panel quirk, per Waveshare */
    /* Same orientation as the Arduino demo (rotation 1 = MX | MV). */
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(s_panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(s_panel, LCD_ROTATE_180 ? false : true, LCD_ROTATE_180 ? true : false));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));

    lvgl_port_cfg_t lv = ESP_LVGL_PORT_INIT_CONFIG();
    lv.task_priority = 4;
    lv.task_stack = 9 * 1024;
    lv.task_affinity = 1;
    lv.task_max_sleep_ms = 20;
    lv.timer_period_ms = 5;
    /* LVGL task, tick and lock come from esp_lvgl_port; the display itself is
     * created by the UI in direct mode on its own frame buffer (see ui.cpp). */
    if (lvgl_port_init(&lv) != ESP_OK) {
        ESP_LOGE(TAG, "lvgl_port_init failed");
        return false;
    }
    ESP_LOGI(TAG, "ST7789 %dx%d @ %d MHz ready", LCD_HRES, LCD_VRES, LCD_PIXEL_CLOCK_HZ / 1000000);
    return true;
}

/* A reset in the middle of a transfer (every flash, every watchdog restart)
 * can leave a device in the middle of a byte, holding SDA low. The I2C driver
 * then waits for a free bus forever, so the bus is cleared by hand before the
 * driver gets the pins: clock with SDA released until the device has seen a
 * "not acknowledged" (9 clocks at most, 18 are sent), then a STOP.
 * Returns 0 = bus was free, 1 = a device was holding it and let go,
 * -1 = a line stays low. `before`/`after` get the line levels (bit 0 SDA, bit 1 SCL). */
static int i2c_unstick(int *before, int *after)
{
    const gpio_num_t sda = (gpio_num_t)PIN_I2C_SDA, scl = (gpio_num_t)PIN_I2C_SCL;
    gpio_config_t c = {};
    c.pin_bit_mask = (1ULL << PIN_I2C_SDA) | (1ULL << PIN_I2C_SCL);
    c.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    c.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_set_level(sda, 1);
    gpio_set_level(scl, 1);
    gpio_config(&c);
    esp_rom_delay_us(200);
    *before = gpio_get_level(sda) | (gpio_get_level(scl) << 1);
    for (int tries = 0; tries < 3; tries++) {
        for (int i = 0; i < 18; i++) {
            gpio_set_level(scl, 0);
            esp_rom_delay_us(20);
            gpio_set_level(scl, 1);
            esp_rom_delay_us(20);
        }
        /* STOP condition: SDA rises while SCL is high */
        gpio_set_level(scl, 0);
        esp_rom_delay_us(20);
        gpio_set_level(sda, 0);
        esp_rom_delay_us(20);
        gpio_set_level(scl, 1);
        esp_rom_delay_us(20);
        gpio_set_level(sda, 1);
        esp_rom_delay_us(200);
        *after = gpio_get_level(sda) | (gpio_get_level(scl) << 1);
        if (*after == 3) break;
    }
    gpio_reset_pin(sda);
    gpio_reset_pin(scl);
    if (*after != 3) return -1;
    return *before == 3 ? 0 : 1;
}

i2c_master_bus_handle_t board_i2c_bus(void)
{
    static i2c_master_bus_handle_t bus = NULL;
    static bool tried = false;
    if (!tried) {
        tried = true;
        int before = 3, after = 3;
        const int r = i2c_unstick(&before, &after);
        if (r > 0) ESP_LOGW(TAG, "I2C bus was held by a device after the reset (SDA=%d SCL=%d), cleared", before & 1, before >> 1);
        if (r < 0) {
            /* a line is shorted or a device is dead: without a bus the IMU and the
             * motor driver report "missing" instead of hanging the firmware */
            ESP_LOGE(TAG, "I2C bus is stuck (SDA=%d SCL=%d, before SDA=%d SCL=%d): I2C devices disabled",
                     after & 1, after >> 1, before & 1, before >> 1);
            return NULL;
        }
        i2c_master_bus_config_t bc = {};
        bc.i2c_port = I2C_NUM_0;
        bc.sda_io_num = PIN_I2C_SDA;
        bc.scl_io_num = PIN_I2C_SCL;
        bc.clk_source = I2C_CLK_SRC_DEFAULT;
        bc.glitch_ignore_cnt = 7;
        bc.flags.enable_internal_pullup = true;
        if (i2c_new_master_bus(&bc, &bus) != ESP_OK) {
            ESP_LOGE(TAG, "I2C bus init failed");
            bus = NULL;
        }
        /* Absent devices are reported by their own modules; keep the driver
         * from printing a NACK error on every probe. */
        esp_log_level_set("i2c.master", ESP_LOG_NONE);
    }
    return bus;
}

void board_button_init(void)
{
    gpio_config_t b = {};
    b.pin_bit_mask = 1ULL << PIN_BUTTON;
    b.mode = GPIO_MODE_INPUT;
    b.pull_up_en = GPIO_PULLUP_ENABLE;
    gpio_config(&b);
}

bool board_button_down(void) { return gpio_get_level(PIN_BUTTON) == 0; }
