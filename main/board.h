/**
 * board.h -- Waveshare ESP32-S3-LCD-2 hardware map.
 *
 * Every value here comes from material already in this workspace:
 *   LCD / SD pins, 80 MHz pixel clock, colour inversion ... _board_config.h
 *                                   (copied from the Waveshare IDF examples)
 *   I2C pins, QMI8658 address 0x6B ................ Waveshare demo 04_qmi8658
 *   Landscape orientation (MX|MV) .................. existing src/main.cpp
 *   GPS UART pins / UBX @ 230400 ................... project notes for the
 *                                   Foxeer M10Q wired to this board
 *   BOOT button GPIO0 .............................. project notes
 */
#pragma once
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/uart.h"

#define FW_NAME     "Pip - Cartoon Explorer"
#define FW_VERSION  "1.0.0"

/* ---- LCD: ST7789, 240x320 panel used in landscape ---- */
#define LCD_HOST            SPI2_HOST
#define PIN_LCD_SCLK        GPIO_NUM_39
#define PIN_LCD_MOSI        GPIO_NUM_38
#define PIN_LCD_MISO        GPIO_NUM_40
#define PIN_LCD_DC          GPIO_NUM_42
#define PIN_LCD_CS          GPIO_NUM_45
#define PIN_LCD_RST         GPIO_NUM_NC      /* not wired */
#define PIN_LCD_BL          GPIO_NUM_1
#define LCD_PIXEL_CLOCK_HZ  (80 * 1000 * 1000) /* drop to 40 MHz if you see glitches */
#define LCD_HRES            320
#define LCD_VRES            240
#define LCD_ROTATE_180      0                /* set 1 if the picture is upside-down */
#define LCD_BL_PERCENT      85

/* microSD shares the LCD SPI bus; we only hold its CS high (deselected). */
#define PIN_SD_CS           GPIO_NUM_41

/* ---- I2C: QMI8658 IMU ---- */
#define PIN_I2C_SDA         GPIO_NUM_48
#define PIN_I2C_SCL         GPIO_NUM_47
#define IMU_I2C_ADDR        0x6B
#define IMU_I2C_HZ          100000           /* 100 kHz: safe with extra devices on flying leads */

/* ---- GPS: u-blox M10 (Foxeer M10Q), UBX binary ---- */
#define GPS_UART            UART_NUM_1
#define PIN_GPS_RX          GPIO_NUM_44      /* ESP32 RX  <- GPS TX */
#define PIN_GPS_TX          GPIO_NUM_43      /* ESP32 TX  -> GPS RX */
#define GPS_BAUD            230400
/* Ask the receiver (RAM layer only, forgotten at power-off) to also send
 * UBX-NAV-SAT so the radar can plot real satellites. 0 = never transmit. */
#define GPS_REQUEST_NAV_SAT 1

/* ---- Camera (24-pin DVP connector; schematic and Waveshare app_camera.h agree) ---- */
#define PIN_CAM_D0          12
#define PIN_CAM_D1          13
#define PIN_CAM_D2          15
#define PIN_CAM_D3          11
#define PIN_CAM_D4          14
#define PIN_CAM_D5          10
#define PIN_CAM_D6          7
#define PIN_CAM_D7          2
#define PIN_CAM_XCLK        8
#define PIN_CAM_PCLK        9
#define PIN_CAM_VSYNC       6
#define PIN_CAM_HREF        4
#define PIN_CAM_SIOD        21
#define PIN_CAM_SIOC        16
#define PIN_CAM_PWDN        17
#define CAM_SENSOR_HMIRROR  1                /* as in the Waveshare camera example */
#define CAM_SENSOR_VFLIP    0

/* ---- Button ---- */
#define PIN_BUTTON          GPIO_NUM_0       /* BOOT, active low */

#ifdef __cplusplus
#include "driver/i2c_master.h"
/** The one I2C bus on the header (SDA 48 / SCL 47): IMU, PWM extender, future sensors. */
i2c_master_bus_handle_t board_i2c_bus(void);
/** Bring up backlight, SPI bus, ST7789 and the LVGL task/tick (no LVGL display yet). */
bool board_display_init(void);
/** Start sending full-width rows y0..y1 of a 320x240 frame (LCD byte order) to the panel.
 *  Returns at once; the pixels leave by DMA, so do not touch them until board_lcd_wait(). */
void board_lcd_push(const uint16_t *frame, int y0, int y1);
/** Block until the last board_lcd_push() has completely left the SPI bus. */
void board_lcd_wait(void);
void board_backlight(int percent);
void board_button_init(void);
bool board_button_down(void);
#endif
