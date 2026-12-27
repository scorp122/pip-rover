#include "drive.h"
#include <math.h>
#include <string.h>
#include "battery.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "imu.h"
#include "motors.h"
#include "robot_config.h"

static const char *TAG = "drive";
static const float PI_F = 3.14159265f;

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

const char *drive_fault_name(DriveFault f)
{
    switch (f) {
    case DF_ESTOP: return "emergency stop";
    case DF_TILT: return "tipped or lifted";
    case DF_FREEFALL: return "falling";
    case DF_BATTERY: return "battery empty";
    case DF_NO_DRIVER: return "motor driver missing";
    default: return "ok";
    }
}

float drive_full_speed_mps(void) { return PI_F * WHEEL_DIAMETER_M * WHEEL_RPM_AT_FULL / 60.0f; }
float drive_full_yaw_dps(void) { return 2.0f * drive_full_speed_mps() / TRACK_WIDTH_M * 57.29578f; }

/* ------------------------------------------------------------------ */
/* pure control core                                                   */
/* ------------------------------------------------------------------ */

void drive_core_reset(DriveCore &c) { memset(&c, 0, sizeof c); }

static float slew(float cur, float target, float dt)
{
    /* speeding up (away from zero) is gentle, slowing down is quick */
    bool speeding = (fabsf(target) > fabsf(cur)) && (target * cur >= 0.0f);
    float step = (speeding ? DRIVE_ACCEL_PER_S : DRIVE_DECEL_PER_S) * dt;
    float d = target - cur;
    return cur + clampf(d, -step, step);
}

void drive_core_step(DriveCore &c, const DriveInputs &in, float dt, DriveOutputs &out)
{
    /* ---- faults: detected always, latched until the user disarms ---- */
    c.tilt_t = (in.imu_ok && in.tilt_deg > DRIVE_TILT_FAULT_DEG) ? c.tilt_t + dt : 0.0f;
    c.fall_t = (in.imu_ok && in.acc_g < DRIVE_FREEFALL_G) ? c.fall_t + dt : 0.0f;
    if (c.fault == DF_NONE) {
        if (in.estop) c.fault = DF_ESTOP;
        else if (c.armed && c.fall_t > 0.08f) c.fault = DF_FREEFALL;
        else if (c.armed && c.tilt_t > 0.25f) c.fault = DF_TILT;
        else if (c.armed && in.battery_critical) c.fault = DF_BATTERY;
        else if (in.arm_request && !in.driver_ready) c.fault = DF_NO_DRIVER;
    }
    if (c.fault != DF_NONE) c.armed = false;
    if (!in.arm_request) {
        c.armed = false;
        if (!in.estop) c.fault = DF_NONE; /* disarming acknowledges the fault */
    }

    /* ---- arming: only from a neutral stick, never into a fault ---- */
    const bool neutral = !in.cmd_fresh || (fabsf(in.v_req) < 0.08f && fabsf(in.w_req) < 0.08f);
    if (in.arm_request && !c.armed && c.fault == DF_NONE && in.driver_ready && neutral &&
        !in.battery_critical && !(in.imu_ok && in.tilt_deg > DRIVE_TILT_FAULT_DEG)) {
        c.armed = true;
        c.v = c.w = c.yaw_i = 0.0f;
    }

    if (!c.armed) {
        c.v = c.w = c.yaw_i = 0.0f;
        out.left = out.right = out.v = out.w = 0.0f;
        out.armed = false;
        out.fault = c.fault;
        return;
    }

    /* ---- command shaping ---- */
    const float scale = clampf(in.speed_scale, 0.0f, 1.0f);
    float v_t = 0.0f, w_t = 0.0f;
    if (in.cmd_fresh) { /* dead-man: stale command = stop */
        v_t = clampf(in.v_req, -1.0f, 1.0f) * DRIVE_MAX_SPEED_FRAC * scale;
        w_t = clampf(in.w_req, -1.0f, 1.0f) * DRIVE_MAX_TURN_FRAC * (0.5f + 0.5f * scale);
    }
    c.v = slew(c.v, v_t, dt);
    c.w = slew(c.w, w_t, dt * 1.5f);

    /* ---- yaw-rate loop: the gyro keeps the turn rate (and a straight line) honest ---- */
    float w_mix = c.w;
    const bool moving = fabsf(c.v) > 0.03f || fabsf(c.w) > 0.03f;
    if (in.yaw_assist && in.imu_ok && moving) {
        const float want_dps = c.w * drive_full_yaw_dps();
        const float err = want_dps - in.yaw_rate_dps;
        c.yaw_i = clampf(c.yaw_i + err * DRIVE_YAW_KI * dt, -0.25f, 0.25f);
        w_mix += clampf(err * DRIVE_YAW_KP, -0.3f, 0.3f) + c.yaw_i;
    } else {
        c.yaw_i = 0.0f;
    }

    /* ---- mixer: keep the turn, give up speed if the sum saturates ---- */
    float l = c.v - w_mix, r = c.v + w_mix;
    const float m = fmaxf(fabsf(l), fabsf(r));
    if (m > 1.0f) { l /= m; r /= m; }
    out.left = l;
    out.right = r;
    out.v = c.v;
    out.w = c.w;
    out.armed = true;
    out.fault = DF_NONE;
}

/* ------------------------------------------------------------------ */
/* task: sensors in, motors out, odometry                              */
/* ------------------------------------------------------------------ */

static SemaphoreHandle_t s_mux;
static TaskHandle_t s_task;
static DriveState s_st;
static float s_v_req = 0, s_w_req = 0, s_speed_scale = 0.6f;
static int64_t s_cmd_us = 0;
static bool s_arm_req = false, s_estop = false, s_yaw_assist = true;
static float s_heading_reset = 0;
static bool s_heading_reset_req = false;

static void drive_task(void *)
{
    const float dt = 0.02f;
    DriveCore core;
    drive_core_reset(core);
    float level[3] = {0, 0, 1};
    bool was_armed = false;
    float wl = 0, wr = 0;          /* modelled wheel speeds, m/s */
    float x = 0, y = 0, heading = 0, dist = 0, yaw_ref = 0;
    int batt_div = 0, probe_div = 0;
    TickType_t wake = xTaskGetTickCount();
    MotorsInfo mi;
    motors_get(&mi);

    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
        if (++batt_div >= 12) { batt_div = 0; battery_sample(); }
        if (++probe_div >= 100) { probe_div = 0; if (!was_armed) motors_retry(); } /* driver plugged in later */

        ImuData imu;
        imu_get(&imu);
        BatteryInfo bat;
        battery_get(&bat);
        motors_get(&mi);

        xSemaphoreTake(s_mux, portMAX_DELAY);
        DriveInputs in = {};
        const int64_t now = esp_timer_get_time();
        const uint32_t age_ms = s_cmd_us ? (uint32_t)((now - s_cmd_us) / 1000) : 0xFFFFFFFF;
        in.v_req = s_v_req;
        in.w_req = s_w_req;
        in.cmd_fresh = age_ms < DRIVE_CMD_TIMEOUT_MS;
        in.arm_request = s_arm_req;
        in.estop = s_estop;
        in.speed_scale = s_speed_scale;
        in.yaw_assist = s_yaw_assist;
        if (s_heading_reset_req) {
            heading = s_heading_reset;
            yaw_ref = imu.yaw_deg;
            x = y = dist = 0;
            s_heading_reset_req = false;
        }
        xSemaphoreGive(s_mux);

        /* Tilt is measured against the attitude the robot had when it was armed.
         * Before arming there is no reference (the board sits at whatever angle
         * the head holds it), so nothing is reported and arming is not refused. */
        float tilt = 0;
        if (imu.ok && was_armed) {
            float d = imu.up_sensor[0] * level[0] + imu.up_sensor[1] * level[1] + imu.up_sensor[2] * level[2];
            tilt = acosf(clampf(d, -1.0f, 1.0f)) * 57.29578f;
        }
        const float w_sim_dps = (wr - wl) / TRACK_WIDTH_M * 57.29578f;
        in.imu_ok = imu.ok;
        in.tilt_deg = tilt;
        in.acc_g = imu.acc_g;
        in.yaw_rate_dps = mi.real ? imu.yaw_rate_dps : w_sim_dps; /* the bench robot does not turn */
        in.battery_critical = bat.present && bat.critical;
        in.driver_ready = mi.ready;

        DriveOutputs out;
        drive_core_step(core, in, dt, out);

        if (out.armed && !was_armed) {
            /* arming: whatever attitude the robot has now is "level" */
            if (imu.ok) memcpy(level, imu.up_sensor, sizeof level);
            motors_arm(true);
            ESP_LOGI(TAG, "armed (%s)", mi.backend);
        } else if (!out.armed && was_armed) {
            motors_arm(false);
            ESP_LOGW(TAG, "disarmed: %s", drive_fault_name(out.fault));
        }
        was_armed = out.armed;
        if (out.armed) motors_set(out.left, out.right);

        /* wheel-speed model (first-order lag); the only odometry until encoders exist */
        const float full = drive_full_speed_mps(), k = dt / 0.12f;
        wl += (out.left * full - wl) * k;
        wr += (out.right * full - wr) * k;
        const float v = 0.5f * (wl + wr);
        if (mi.real) {
            if (imu.ok) heading -= (imu.yaw_deg - yaw_ref); /* gyro yaw is + left, course is + right */
            yaw_ref = imu.yaw_deg;
        } else {
            heading -= w_sim_dps * dt;
        }
        while (heading >= 360.0f) heading -= 360.0f;
        while (heading < 0.0f) heading += 360.0f;
        const float hr = heading * 0.01745329f;
        x += v * dt * sinf(hr);
        y += v * dt * cosf(hr);
        dist += fabsf(v) * dt;

        xSemaphoreTake(s_mux, portMAX_DELAY);
        if (out.fault == DF_ESTOP || !s_arm_req) s_estop = false; /* one press latches inside the core */
        s_st.armed = out.armed;
        s_st.fault = out.fault;
        s_st.simulated = !mi.real;
        s_st.backend_ready = mi.ready;
        s_st.backend = mi.backend;
        s_st.v_cmd = out.v;
        s_st.w_cmd = out.w;
        s_st.left = out.left;
        s_st.right = out.right;
        s_st.speed_mps = v;
        s_st.yaw_rate_dps = in.yaw_rate_dps;
        s_st.x_m = x;
        s_st.y_m = y;
        s_st.heading_deg = heading;
        s_st.dist_m = dist;
        s_st.tilt_deg = tilt;
        s_st.speed_scale = s_speed_scale;
        s_st.cmd_age_ms = age_ms;
        xSemaphoreGive(s_mux);
    }
}

void drive_start(void)
{
    s_mux = xSemaphoreCreateMutex();
    memset(&s_st, 0, sizeof s_st);
    s_st.backend = "?";
    battery_init();
    motors_init();
    xTaskCreatePinnedToCore(drive_task, "drive", 4096, NULL, 7, &s_task, 0);
}

void drive_command(float v, float w)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_v_req = v;
    s_w_req = w;
    s_cmd_us = esp_timer_get_time();
    xSemaphoreGive(s_mux);
}

void drive_request_arm(bool on)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_arm_req = on;
    xSemaphoreGive(s_mux);
}

void drive_estop(void)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_estop = true;
    s_v_req = s_w_req = 0;
    xSemaphoreGive(s_mux);
}

void drive_set_speed_scale(float s)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_speed_scale = clampf(s, 0.1f, 1.0f);
    xSemaphoreGive(s_mux);
}

void drive_set_yaw_assist(bool on) { s_yaw_assist = on; }

void drive_reset_odometry(float heading_deg)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_heading_reset = heading_deg;
    s_heading_reset_req = true;
    xSemaphoreGive(s_mux);
}

void drive_get(DriveState *out)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    *out = s_st;
    xSemaphoreGive(s_mux);
}

uint32_t drive_stack_free(void) { return s_task ? uxTaskGetStackHighWaterMark(s_task) : 0; }
