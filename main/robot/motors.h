/**
 * motors -- the only place that turns a wheel command into electricity.
 *
 * Two independent ways to switch the wheels off: an I2C command to the PWM
 * chip and its output-enable pin on a GPIO. The pin works without the bus.
 *
 * Three backends, chosen at build time in robot_config.h:
 *   SIM      nothing is driven (default, safe on the bench)
 *   HBRIDGE  PCA9685 -> DRV8833 / TB6612, brushed gear motors
 *   ESC      PCA9685 -> two bidirectional ESCs, brushless motors
 */
#pragma once
#include <stdbool.h>

struct MotorsInfo {
    const char *backend;   /* "sim", "h-bridge", "esc" */
    bool real;             /* false for SIM */
    bool ready;            /* driver chip found and initialised */
    bool armed;            /* outputs enabled */
    float left, right;     /* last command, -1..1 */
};

void motors_init(void);
/* Look for the driver chip again (it was missing at start or stopped answering). */
void motors_retry(void);
/* Enable or disable the outputs. Disarm always works and forces everything off.
 * For ESCs arming sends the neutral pulse the ESC needs to initialise. */
void motors_arm(bool on);
void motors_set(float left, float right);   /* -1..1, ignored unless armed */
void motors_get(MotorsInfo *out);
