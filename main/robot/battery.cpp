#include "battery.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "robot_config.h"

static const char *TAG = "battery";

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;
static adc_channel_t s_chan;
static BatteryInfo s_b;
static bool s_first = true;

/* resting voltage -> state of charge for a typical Li-ion cell */
int battery_percent_from_volts(float v)
{
    static const float pts[][2] = {{3.20f, 0}, {3.40f, 8}, {3.55f, 20}, {3.68f, 40}, {3.78f, 55},
                                   {3.90f, 70}, {4.02f, 85}, {4.12f, 95}, {4.18f, 100}};
    const int n = sizeof pts / sizeof pts[0];
    if (v <= pts[0][0]) return 0;
    if (v >= pts[n - 1][0]) return 100;
    for (int i = 1; i < n; i++) {
        if (v < pts[i][0]) {
            float t = (v - pts[i - 1][0]) / (pts[i][0] - pts[i - 1][0]);
            return (int)(pts[i - 1][1] + t * (pts[i][1] - pts[i - 1][1]) + 0.5f);
        }
    }
    return 100;
}

void battery_init(void)
{
    adc_unit_t unit;
    if (adc_oneshot_io_to_channel(BATTERY_ADC_GPIO, &unit, &s_chan) != ESP_OK) return;
    adc_oneshot_unit_init_cfg_t uc = {};
    uc.unit_id = unit;
    if (adc_oneshot_new_unit(&uc, &s_adc) != ESP_OK) return;
    adc_oneshot_chan_cfg_t cc = {};
    cc.atten = ADC_ATTEN_DB_12;
    cc.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_oneshot_config_channel(s_adc, s_chan, &cc) != ESP_OK) return;
    adc_cali_curve_fitting_config_t cal = {};
    cal.unit_id = unit;
    cal.chan = s_chan;
    cal.atten = ADC_ATTEN_DB_12;
    cal.bitwidth = ADC_BITWIDTH_DEFAULT;
    if (adc_cali_create_scheme_curve_fitting(&cal, &s_cali) != ESP_OK) s_cali = NULL;
    s_b.ok = true;
    battery_sample();
    ESP_LOGI(TAG, "BAT input %.2f V (%s)", s_b.volts, s_b.present ? "cell present" : "no cell");
}

void battery_sample(void)
{
    if (!s_b.ok) return;
    int sum = 0, n = 0;
    for (int i = 0; i < 8; i++) {
        int raw;
        if (adc_oneshot_read(s_adc, s_chan, &raw) == ESP_OK) { sum += raw; n++; }
    }
    if (!n) return;
    int mv = 0;
    if (s_cali) adc_cali_raw_to_voltage(s_cali, sum / n, &mv);
    else mv = (sum / n) * 3100 / 4095;
    float v = mv * 0.001f * BATTERY_DIVIDER;
    s_b.volts = s_first ? v : s_b.volts + (v - s_b.volts) * 0.1f;
    s_first = false;
    s_b.present = s_b.volts > BATTERY_ABSENT_V;
    s_b.percent = s_b.present ? battery_percent_from_volts(s_b.volts) : 0;
    /* hysteresis so the flags do not chatter under motor load */
    if (s_b.present && s_b.volts < BATTERY_WARN_V) s_b.low = true;
    else if (s_b.volts > BATTERY_WARN_V + 0.08f || !s_b.present) s_b.low = false;
    if (s_b.present && s_b.volts < BATTERY_STOP_V) s_b.critical = true;
    else if (s_b.volts > BATTERY_STOP_V + 0.12f || !s_b.present) s_b.critical = false;
}

void battery_get(BatteryInfo *out) { *out = s_b; }
