/**
 * imu -- QMI8658 6-axis driver + orientation filter (own 100 Hz task).
 *
 * Screen frame used by everything above this module:
 *   X = screen right, Y = screen up, Z = out of the screen towards the viewer.
 * How the chip is rotated relative to the screen is NOT assumed: a two-pose
 * calibration (lay flat, then stand upright) measures it and stores it in NVS.
 */
#pragma once
#include <stdint.h>

struct ImuData {
    bool  ok;            /* chip answering on I2C right now */
    bool  axes_cal;      /* sensor->screen mapping calibrated by the user */
    float up[3];         /* world "up" in the screen frame (unit vector) */
    float up_sensor[3];  /* same, raw sensor frame (used by calibration) */
    float lean_deg;      /* + = right edge of the screen is lower */
    float pitch_deg;     /* 0 upright, +90 lying flat screen-up */
    float theta_deg;     /* direction of world-up on the screen, clockwise from screen-up */
    float planar;        /* 0..1 length of up projected on the screen plane */
    float gyro_dps;      /* total rotation rate */
    float spin_dps;      /* rotation rate about the screen normal */
    float jolt_g;        /* envelope of sudden acceleration (shake/knock) */
    float acc_g;         /* |accel| */
    float still_s;       /* seconds the device has been motionless */
    float yaw_rate_dps;  /* rotation about the vertical, + = turning left (counter-clockwise from above) */
    float yaw_deg;       /* integrated yaw since boot, -180..180 (gyro only: drifts slowly) */
    uint32_t samples;
    uint32_t errors;
};

void imu_start(void);                 /* init bus + spawn task */
void imu_get(ImuData *out);           /* thread-safe snapshot */
/* Calibration: v_flat = up_sensor while lying flat screen-up,
 * v_upright = up_sensor while standing upright. Returns false if the two
 * poses are not roughly perpendicular. */
bool imu_set_axes_from_poses(const float v_flat[3], const float v_upright[3]);
void imu_accept_default_axes(void);   /* user skipped calibration */
bool imu_axes_decided(void);          /* false on very first boot */
uint32_t imu_stack_free(void);
