/**
 * pca9685 -- 16-channel 12-bit PWM extender on the shared I2C bus.
 * All motor/servo outputs go through it because the camera leaves the board
 * with a single free GPIO.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

bool pca9685_probe(uint8_t addr);                 /* true if a chip answers */
bool pca9685_init(uint8_t addr, float pwm_hz);    /* all channels off, set frequency */
bool pca9685_set_duty(int ch, float duty);        /* 0..1 */
bool pca9685_set_pulse_us(int ch, float us);      /* servo / ESC pulse width */
bool pca9685_all_off(void);                       /* outputs low, immediately */
/* Hardware gate (OE pin): false forces every output low without using I2C. */
void pca9685_output_enable(bool on);
float pca9685_actual_hz(void);
