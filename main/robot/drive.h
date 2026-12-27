/**
 * drive -- motion control and motion safety for the differential drive.
 *
 * Everything that decides whether and how fast the wheels turn is in the pure
 * function drive_core_step(): dead-man timeout, arming rules, latched faults
 * (emergency stop, tipped over / picked up, free fall, empty battery, missing
 * driver), acceleration limits, a yaw-rate loop on the gyro and the wheel
 * mixer. It has no hardware access, so the self-test can run it on the device
 * with made-up inputs. The task around it feeds real sensors and the motors.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum DriveFault : uint8_t { DF_NONE, DF_ESTOP, DF_TILT, DF_FREEFALL, DF_BATTERY, DF_NO_DRIVER };
const char *drive_fault_name(DriveFault f);

struct DriveInputs {
    float v_req, w_req;      /* -1..1: forward, turn (+ = left / counter-clockwise) */
    bool  cmd_fresh;         /* a command arrived inside the dead-man window */
    bool  arm_request;
    bool  estop;             /* emergency stop pressed */
    bool  imu_ok;
    float yaw_rate_dps;      /* measured rotation about the vertical, + = left */
    float tilt_deg;          /* angle away from the attitude at arming (0 while not armed) */
    float acc_g;
    bool  battery_critical;
    bool  driver_ready;
    float speed_scale;       /* user speed limit, 0..1 */
    bool  yaw_assist;
};

struct DriveOutputs {
    float left, right;       /* wheel commands, -1..1 */
    float v, w;              /* shaped commands after limits */
    bool  armed;
    DriveFault fault;
};

struct DriveCore {
    float v, w, yaw_i, tilt_t, fall_t;
    bool  armed;
    DriveFault fault;
};

void drive_core_reset(DriveCore &c);
void drive_core_step(DriveCore &c, const DriveInputs &in, float dt, DriveOutputs &out);

/* kinematics of the configured robot */
float drive_full_speed_mps(void);     /* forward speed at wheel command 1 */
float drive_full_yaw_dps(void);       /* turn rate at wheel commands -1 / +1 */

struct DriveState {
    bool  armed;
    DriveFault fault;
    bool  simulated;         /* SIM backend: pose comes from the built-in model */
    bool  backend_ready;
    const char *backend;
    float v_cmd, w_cmd;      /* shaped */
    float left, right;
    float speed_mps;         /* estimate (model, no encoders yet) */
    float yaw_rate_dps;
    float x_m, y_m;          /* dead-reckoned position, x east / y north at reset heading 0 */
    float heading_deg;       /* 0 = +y, clockwise positive like a compass course */
    float dist_m;            /* odometer */
    float tilt_deg;
    float speed_scale;
    uint32_t cmd_age_ms;
};

void drive_start(void);
void drive_command(float v, float w);     /* refreshes the dead-man timer */
void drive_request_arm(bool on);          /* also clears a latched fault when turned off */
void drive_estop(void);
void drive_set_speed_scale(float s);
void drive_set_yaw_assist(bool on);
void drive_reset_odometry(float heading_deg);
void drive_get(DriveState *out);
uint32_t drive_stack_free(void);
