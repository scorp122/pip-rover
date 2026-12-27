#include "motors.h"
#include <math.h>
#include "battery.h"
#include "esp_log.h"
#include "pca9685.h"
#include "robot_config.h"

static const char *TAG = "motors";
static MotorsInfo s_m;

static inline float clamp1(float v) { return v < -1.0f ? -1.0f : (v > 1.0f ? 1.0f : v); }

#if ROBOT_MOTOR_BACKEND == MOTOR_BACKEND_HBRIDGE

static float s_max_duty = 1.0f; /* cap for motors rated below the cell voltage */

static void update_max_duty(void)
{
    BatteryInfo b;
    battery_get(&b);
    const float v = (b.present && b.volts > 2.5f) ? b.volts : 4.2f; /* unknown: assume a full cell */
    const float m = MOTOR_RATED_V / v;
    s_max_duty = m > 1.0f ? 1.0f : (m < HBRIDGE_MIN_DUTY + 0.05f ? HBRIDGE_MIN_DUTY + 0.05f : m);
}

static bool hbridge_one(int in1, int in2, float cmd)
{
    float a = fabsf(cmd);
    if (a < 0.01f) { /* stop */
#if HBRIDGE_BRAKE_AT_ZERO
        return pca9685_set_duty(in1, 1.0f) & pca9685_set_duty(in2, 1.0f);
#else
        return pca9685_set_duty(in1, 0.0f) & pca9685_set_duty(in2, 0.0f);
#endif
    }
    /* skip the dead band where the gearbox does not move */
    float duty = HBRIDGE_MIN_DUTY + (s_max_duty - HBRIDGE_MIN_DUTY) * a;
    /* slow decay: the idle input is held high, the active one carries inverted PWM */
    if (cmd > 0) return pca9685_set_duty(in1, 1.0f) & pca9685_set_duty(in2, 1.0f - duty);
    return pca9685_set_duty(in2, 1.0f) & pca9685_set_duty(in1, 1.0f - duty);
}

static void backend_init(void)
{
    s_m.backend = "h-bridge";
    s_m.real = true;
    s_m.ready = pca9685_probe(PCA9685_ADDR) && pca9685_init(PCA9685_ADDR, HBRIDGE_PWM_HZ);
}
static void backend_off(void) { pca9685_all_off(); } /* all inputs low = coast */
static bool backend_arm(void) { return hbridge_one(PCA_CH_LEFT_IN1, PCA_CH_LEFT_IN2, 0) & hbridge_one(PCA_CH_RIGHT_IN1, PCA_CH_RIGHT_IN2, 0); }
static bool backend_write(float l, float r)
{
    update_max_duty();
    return hbridge_one(PCA_CH_LEFT_IN1, PCA_CH_LEFT_IN2, l) & hbridge_one(PCA_CH_RIGHT_IN1, PCA_CH_RIGHT_IN2, r);
}

#elif ROBOT_MOTOR_BACKEND == MOTOR_BACKEND_ESC

static float esc_us(float cmd)
{
    cmd *= ESC_MAX_FRACTION;
    return ESC_PULSE_MID_US + cmd * (cmd >= 0 ? (ESC_PULSE_MAX_US - ESC_PULSE_MID_US) : (ESC_PULSE_MID_US - ESC_PULSE_MIN_US));
}
static void backend_init(void)
{
    s_m.backend = "esc";
    s_m.real = true;
    s_m.ready = pca9685_probe(PCA9685_ADDR) && pca9685_init(PCA9685_ADDR, ESC_PWM_HZ);
}
static void backend_off(void) { pca9685_all_off(); } /* no pulses: the ESC disarms itself */
static bool backend_arm(void)
{
    return pca9685_set_pulse_us(PCA_CH_LEFT_ESC, ESC_PULSE_MID_US) & pca9685_set_pulse_us(PCA_CH_RIGHT_ESC, ESC_PULSE_MID_US);
}
static bool backend_write(float l, float r)
{
    return pca9685_set_pulse_us(PCA_CH_LEFT_ESC, esc_us(l)) & pca9685_set_pulse_us(PCA_CH_RIGHT_ESC, esc_us(r));
}

#else /* MOTOR_BACKEND_SIM */

static void backend_init(void)
{
    s_m.backend = "sim";
    s_m.real = false;
    s_m.ready = true;
}
static void backend_off(void) {}
static bool backend_arm(void) { return true; }
static bool backend_write(float, float) { return true; }

#endif

static int s_fails = 0;

/* A write that does not reach the driver chip is the dangerous case: the chip
 * would keep its last duty cycle. A few in a row cut the outputs by the OE pin
 * and report the driver as missing; drive.cpp turns that into a latched fault. */
static void note_write(bool ok)
{
    if (ok) { s_fails = 0; return; }
    if (++s_fails < MOTOR_I2C_FAIL_LIMIT) return;
    pca9685_output_enable(false);
    backend_off();
    if (s_m.ready) ESP_LOGE(TAG, "motor driver stopped answering: outputs cut");
    s_m.ready = false;
    s_m.armed = false;
    s_m.left = s_m.right = 0;
}

void motors_init(void)
{
    s_m = MotorsInfo();
    pca9685_output_enable(false); /* outputs gated off before anything else happens */
    backend_init();
    if (s_m.real && s_m.ready) backend_off();
    ESP_LOGI(TAG, "backend %s, %s", s_m.backend, s_m.ready ? "ready" : "DRIVER NOT FOUND");
}

void motors_retry(void)
{
    if (!s_m.real || s_m.ready || s_m.armed) return;
    backend_init();
    if (s_m.ready) {
        backend_off();
        s_fails = 0;
        ESP_LOGI(TAG, "motor driver found");
    }
}

void motors_arm(bool on)
{
    if (!on || !s_m.ready) {
        pca9685_output_enable(false);
        if (s_m.real) backend_off();
        s_m.armed = false;
        s_m.left = s_m.right = 0;
        return;
    }
    if (!s_m.armed) {
        s_fails = 0;
        if (!backend_arm()) { /* neutral must be in the chip before the gate opens */
            note_write(false);
            return;
        }
        pca9685_output_enable(true);
    }
    s_m.armed = true;
}

void motors_set(float left, float right)
{
    if (!s_m.armed) return;
    left = clamp1(left);
    right = clamp1(right);
#if MOTOR_LEFT_INVERT
    left = -left;
#endif
#if MOTOR_RIGHT_INVERT
    right = -right;
#endif
    s_m.left = left;
    s_m.right = right;
    note_write(backend_write(left, right));
}

void motors_get(MotorsInfo *out) { *out = s_m; }
