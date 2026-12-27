#include "pca9685.h"
#include "board.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "robot_config.h"

static const char *TAG = "pca9685";

#define REG_MODE1      0x00
#define REG_MODE2      0x01
#define REG_LED0_ON_L  0x06
#define REG_ALL_ON_L   0xFA
#define REG_PRESCALE   0xFE
#define MODE1_SLEEP    0x10
#define MODE1_AI       0x20
#define MODE1_RESTART  0x80
#define MODE2_OUTDRV   0x04

static i2c_master_dev_handle_t s_dev;
static float s_hz = 0;

static bool wr(uint8_t reg, const uint8_t *data, size_t n)
{
    uint8_t b[6];
    if (!s_dev || n > 5) return false;
    b[0] = reg;
    for (size_t i = 0; i < n; i++) b[1 + i] = data[i];
    return i2c_master_transmit(s_dev, b, n + 1, 20) == ESP_OK;
}
static bool wr1(uint8_t reg, uint8_t v) { return wr(reg, &v, 1); }

void pca9685_output_enable(bool on)
{
#if PCA9685_OE_GPIO >= 0
    static bool configured = false;
    if (!configured) {
        configured = true;
        gpio_set_level((gpio_num_t)PCA9685_OE_GPIO, 1); /* level first: no enable glitch */
        gpio_config_t c = {};
        c.pin_bit_mask = 1ULL << PCA9685_OE_GPIO;
        c.mode = GPIO_MODE_OUTPUT;
        gpio_config(&c);
        gpio_set_level((gpio_num_t)PCA9685_OE_GPIO, 1);
    }
    gpio_set_level((gpio_num_t)PCA9685_OE_GPIO, on ? 0 : 1);
#else
    (void)on;
#endif
}

bool pca9685_probe(uint8_t addr)
{
    i2c_master_bus_handle_t bus = board_i2c_bus();
    return bus && i2c_master_probe(bus, addr, 20) == ESP_OK;
}

bool pca9685_init(uint8_t addr, float pwm_hz)
{
    i2c_master_bus_handle_t bus = board_i2c_bus();
    if (!bus) return false;
    if (!s_dev) {
        i2c_device_config_t dc = {};
        dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dc.device_address = addr;
        dc.scl_speed_hz = IMU_I2C_HZ;
        if (i2c_master_bus_add_device(bus, &dc, &s_dev) != ESP_OK) return false;
    }
    int prescale = (int)((float)PCA9685_OSC_HZ / (4096.0f * pwm_hz) + 0.5f) - 1;
    if (prescale < 3) prescale = 3;
    if (prescale > 255) prescale = 255;
    s_hz = (float)PCA9685_OSC_HZ / (4096.0f * (prescale + 1));

    bool ok = pca9685_all_off();
    ok &= wr1(REG_MODE1, MODE1_SLEEP | MODE1_AI); /* the prescaler can only be written while asleep */
    ok &= wr1(REG_PRESCALE, (uint8_t)prescale);
    ok &= wr1(REG_MODE2, MODE2_OUTDRV);           /* totem-pole outputs, change on STOP */
    ok &= wr1(REG_MODE1, MODE1_AI);
    vTaskDelay(pdMS_TO_TICKS(2));                 /* oscillator start-up */
    ok &= wr1(REG_MODE1, MODE1_AI | MODE1_RESTART);
    ok &= pca9685_all_off();
    if (ok) ESP_LOGI(TAG, "ready at 0x%02x, %.0f Hz", addr, s_hz);
    return ok;
}

/* on/off counts; bit 12 of ON = full on, bit 12 of OFF = full off */
static bool set_counts(int ch, uint16_t on, uint16_t off)
{
    if (ch < 0 || ch > 15) return false;
    uint8_t d[4] = {(uint8_t)on, (uint8_t)(on >> 8), (uint8_t)off, (uint8_t)(off >> 8)};
    return wr((uint8_t)(REG_LED0_ON_L + 4 * ch), d, 4);
}

bool pca9685_set_duty(int ch, float duty)
{
    if (duty <= 0.0f) return set_counts(ch, 0, 0x1000);
    if (duty >= 1.0f) return set_counts(ch, 0x1000, 0);
    return set_counts(ch, 0, (uint16_t)(duty * 4095.0f + 0.5f));
}

bool pca9685_set_pulse_us(int ch, float us)
{
    if (s_hz <= 0) return false;
    float counts = us * 1e-6f * s_hz * 4096.0f;
    if (counts < 0) counts = 0;
    if (counts > 4095) counts = 4095;
    return set_counts(ch, 0, (uint16_t)(counts + 0.5f));
}

bool pca9685_all_off(void)
{
    uint8_t d[4] = {0, 0, 0, 0x10}; /* ALL_LED full off */
    return wr(REG_ALL_ON_L, d, 4);
}

float pca9685_actual_hz(void) { return s_hz; }
