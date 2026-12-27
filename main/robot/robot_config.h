/**
 * robot_config.h -- every tunable of the mobile robot in one place.
 *
 * SAFETY DEFAULT: ROBOT_MOTOR_BACKEND is MOTOR_BACKEND_SIM. In that mode the
 * firmware never writes to a motor driver; a kinematic model moves a virtual
 * robot instead, so every behaviour can be exercised on the bench. Switch the
 * backend only when the drivetrain is built, wired and the wheels are off the
 * ground for the first test.
 */
#pragma once

/* ---------------- motor backend ---------------- */
#define MOTOR_BACKEND_SIM       0   /* no hardware output, simulated robot */
#define MOTOR_BACKEND_HBRIDGE   1   /* PCA9685 -> DRV8833 / TB6612 (IN1/IN2 PWM per motor) */
#define MOTOR_BACKEND_ESC       2   /* PCA9685 -> two bidirectional ("3D") ESCs, servo pulses */

#ifndef ROBOT_MOTOR_BACKEND
#define ROBOT_MOTOR_BACKEND     MOTOR_BACKEND_SIM
#endif

/* PCA9685 16-channel PWM extender on the shared I2C bus (SDA 48 / SCL 47) */
#define PCA9685_ADDR            0x40
#define PCA9685_OSC_HZ          25000000
/* Output enable of the PCA9685 (pin OE, active low) on the one free GPIO.
 * The firmware holds it high (outputs off) except while the motors are armed,
 * so a crashed, resetting or hung ESP32 cannot leave the wheels running: the
 * PWM chip would otherwise keep its last duty cycle on its own. REQUIRED
 * WIRING: OE to this GPIO plus a 2.2 k pull-up from OE to 3.3 V (most
 * breakouts have a 10 k pull-down on OE that the pull-up must overcome).
 * -1 = OE not wired (it must then be tied to GND; no hardware cut-off). */
#define PCA9685_OE_GPIO         18
#define MOTOR_I2C_FAIL_LIMIT    3       /* failed writes in a row before "driver missing" */
/* H-bridge wiring: one PCA9685 channel per driver input */
#define PCA_CH_LEFT_IN1         0
#define PCA_CH_LEFT_IN2         1
#define PCA_CH_RIGHT_IN1        2
#define PCA_CH_RIGHT_IN2        3
#define HBRIDGE_PWM_HZ          1000    /* PCA9685 tops out near 1.5 kHz */
#define HBRIDGE_MIN_DUTY        0.18f   /* duty below which a geared motor does not turn */
#define HBRIDGE_BRAKE_AT_ZERO   1       /* both inputs high at zero speed = short brake */
/* Rated voltage of the gear motors. The PWM is capped so the average voltage
 * never exceeds it, corrected for the present cell voltage: 6.0 for the
 * planned 6 V N20 (never capped on one cell), 3.0 for 3 V N20 motors. */
#define MOTOR_RATED_V           6.0f
/* ESC wiring (only for MOTOR_BACKEND_ESC) */
#define PCA_CH_LEFT_ESC         0
#define PCA_CH_RIGHT_ESC        1
#define ESC_PWM_HZ              50
#define ESC_PULSE_MIN_US        1000
#define ESC_PULSE_MID_US        1500
#define ESC_PULSE_MAX_US        2000
#define ESC_MAX_FRACTION        0.25f   /* never command more than this share of ESC range */
#define MOTOR_LEFT_INVERT       0
#define MOTOR_RIGHT_INVERT      0

/* ---------------- geometry / kinematics (from mech/pip_rover.py) ---------------- */
#define WHEEL_DIAMETER_M        0.042f  /* rolling diameter on the O-ring tyre */
#define TRACK_WIDTH_M           0.067f  /* distance between the wheel contact patches */
#define WHEEL_RPM_AT_FULL       120.0f  /* wheel speed at 100 % duty on a 1S cell (N20 200 rpm @6 V; measure it) */

/* ---------------- motion limits (child friendly) ---------------- */
#define DRIVE_MAX_SPEED_FRAC    1.00f   /* cap on forward command; full scale is only 0.26 m/s with these motors */
#define DRIVE_MAX_TURN_FRAC     0.60f
#define DRIVE_ACCEL_PER_S       2.5f    /* command slew: full scale per second */
#define DRIVE_DECEL_PER_S       6.0f
#define DRIVE_CMD_TIMEOUT_MS    400     /* dead-man: no fresh command -> stop */
#define DRIVE_YAW_KP            0.004f  /* yaw-rate loop, command per deg/s of error */
#define DRIVE_YAW_KI            0.010f
#define DRIVE_TILT_FAULT_DEG    38.0f   /* tipped over or picked up */
#define DRIVE_FREEFALL_G        0.35f

/* ---------------- battery (board VBAT input, 1S Li-ion) ---------------- */
#define BATTERY_ADC_GPIO        5       /* BAT_ADC on the Waveshare board, VBAT through 200k/100k */
#define BATTERY_DIVIDER         3.0f
#define BATTERY_WARN_V          3.45f
#define BATTERY_STOP_V          3.25f   /* autonomous driving stops, motors disarm */
#define BATTERY_ABSENT_V        2.0f    /* below this: no cell connected (USB only) */

/* ---------------- camera mounting (for distance estimates) ---------------- */
#define CAM_HEIGHT_M            0.0586f /* lens above the floor (mech/check_report.json) */
#define CAM_PITCH_DOWN_DEG      20.0f   /* optical axis below the horizon */
#define CAM_VFOV_DEG            47.0f   /* vertical field of the 320x240 view (estimate, calibrate) */
#define CAM_HFOV_DEG            60.0f

/* ---------------- vision ---------------- */
#define VIS_W                   80      /* analysis grid, view is 320x240 -> 4x4 pixel cells */
#define VIS_H                   60
#define VIS_STOP_DIST_M         0.12f   /* obstacle closer than this in the centre: stop */
#define VIS_SLOW_DIST_M         0.35f
#define VIS_WARMUP_FRAMES       10      /* pictures ignored after the camera starts (queue + exposure) */

/* ---------------- autonomy ---------------- */
#define AUTO_CRUISE             0.70f   /* forward command while exploring (times the speed limit) */
#define AUTO_TURN               0.45f
#define AUTO_RELEARN_AFTER      2       /* failed turn-and-back-up rounds before the floor colour is learned afresh */
#define AUTO_LINK_TIMEOUT_S     20.0f   /* autonomous modes pause if the phone has been gone this long */
#define NAV_ARRIVE_RADIUS_M     2.5f
#define NAV_MIN_FIX_ACC_M       6.0f

/* ---------------- Wi-Fi access point ---------------- */
#define NET_AP_SSID_PREFIX      "Pip-"
#define NET_AP_PASSWORD         "change-me"   /* 8+ characters, set your own */
#define NET_AP_CHANNEL          6
#define NET_MAX_CLIENTS         2
