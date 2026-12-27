#include "brain.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "battery.h"
#include "camera.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "gps.h"
#include "imu.h"
#include "nav.h"
#include "robot_config.h"
#include "vision.h"

static const char *TAG = "brain";

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

const char *robot_mode_name(RobotMode m)
{
    static const char *n[] = {"idle", "manual", "explore", "follow", "waypoints"};
    return m < RM_COUNT ? n[m] : "?";
}
const char *robot_act_name(RobotAct a)
{
    static const char *n[] = {"stopped", "driving", "avoiding", "backing", "blocked", "searching",
                              "tracking", "finding north", "arrived", "paused"};
    return a <= RA_PAUSED ? n[a] : "?";
}

/* ================================================================== */
/* pure behaviour policy                                               */
/* ================================================================== */

void brain_mem_reset(BrainMem &m)
{
    const uint32_t rng = m.rng ? m.rng : 0x2545F491u;
    memset(&m, 0, sizeof m);
    m.rng = rng;
}

static float rnd(BrainMem &m) /* -1..1 */
{
    m.rng ^= m.rng << 13;
    m.rng ^= m.rng >> 17;
    m.rng ^= m.rng << 5;
    return (float)(m.rng & 0xFFFF) / 32768.0f - 1.0f;
}

/* how much forward speed the free space ahead allows: 0 at the stop distance, 1 when clear */
static float clearance(const BrainIn &in)
{
    return clampf((in.center_free_m - VIS_STOP_DIST_M) / (VIS_SLOW_DIST_M - VIS_STOP_DIST_M), 0.0f, 1.0f);
}

/* Shared reactive obstacle handling for the autonomous modes.
 * Returns true while it owns the wheels. */
static bool avoid(const BrainIn &in, BrainMem &m, float dt, bool motion_feedback, float v_wanted, BrainOut &o)
{
    if (m.phase == 0) {
        if (in.nose_blocked) {
            m.phase = 2;
            m.phase_t = 0;
        } else if (in.blocked) {
            m.phase = 1;
            m.phase_t = 0;
        } else if (motion_feedback && v_wanted > 0.15f) {
            /* wheels told to go but the picture stands still: stuck on something low */
            m.stuck_t = in.img_moving ? 0.0f : m.stuck_t + dt;
            if (m.stuck_t > 2.5f) { m.phase = 2; m.phase_t = 0; m.stuck_t = 0; }
        } else {
            m.stuck_t = 0;
        }
        if (m.phase != 0) {
            /* free space on the right means turning right, which is a negative w */
            if (in.best_dir > 0.12f) m.turn_dir = -1.0f;
            else if (in.best_dir < -0.12f) m.turn_dir = 1.0f;
            else m.turn_dir = rnd(m) > 0 ? 1.0f : -1.0f;
        }
    }
    if (m.phase == 2) { /* back off a little */
        m.phase_t += dt;
        o.v = -AUTO_CRUISE * 0.6f;
        o.w = 0;
        o.act = RA_BACKING;
        o.note = "backing off";
        if (m.phase_t > 0.8f) { m.phase = 1; m.phase_t = 0; }
        return true;
    }
    if (m.phase == 1) { /* turn on the spot until the way is open */
        m.phase_t += dt;
        o.v = 0;
        o.w = m.turn_dir * AUTO_TURN;
        o.act = RA_AVOIDING;
        o.note = "finding a way round";
        if (m.phase_t > 0.35f && !in.blocked && in.center_free_m > VIS_SLOW_DIST_M * 0.7f) {
            m.phase = 0;
            m.boxed = 0;
        } else if (m.phase_t > 4.0f) { /* boxed in: back up and try again */
            m.phase = 2;
            m.phase_t = 0;
            /* Turned all the way round several times and everything still counts as
             * an obstacle: more likely the floor changed (carpet to wood, lamp
             * switched on) than a real cage. Learn the floor colour again. */
            if (++m.boxed >= AUTO_RELEARN_AFTER) { m.boxed = 0; o.relearn_floor = true; }
        }
        return m.phase != 0;
    }
    return false;
}

void brain_policy(RobotMode mode, const BrainIn &in, BrainMem &m, float dt, BrainOut &o)
{
    o.v = o.w = 0;
    o.act = RA_STOPPED;
    o.note = "idle";
    o.wp_dist_m = 0;
    o.finished = false;
    o.relearn_floor = false;

    if (mode == RM_IDLE) return;
    if (!in.armed) { o.note = "not armed"; m.phase = 0; return; }
    if (in.battery_critical) { o.act = RA_PAUSED; o.note = "battery empty"; return; }

    if (mode == RM_MANUAL) {
        o.v = clampf(in.man_v, -1.0f, 1.0f);
        o.w = clampf(in.man_w, -1.0f, 1.0f);
        o.note = "manual";
        if (in.assist && in.vis_ok && o.v > 0.0f) {
            if (in.blocked) {
                o.v = 0;
                o.act = RA_BLOCKED;
                o.note = "obstacle ahead";
            } else {
                o.v *= clearance(in);
            }
        }
        if (o.act != RA_BLOCKED) o.act = (fabsf(o.v) > 0.03f || fabsf(o.w) > 0.03f) ? RA_DRIVING : RA_STOPPED;
        return;
    }

    /* ---- autonomous modes ---- */
    if (!in.link_ok) { o.act = RA_PAUSED; o.note = "phone out of range"; m.phase = 0; return; }
    if (!in.vis_ok) { o.act = RA_PAUSED; o.note = "cannot see"; m.phase = 0; return; }
    const bool feedback = true;

    if (mode == RM_EXPLORE) {
        m.wander_t -= dt;
        if (m.wander_t <= 0) { m.wander = rnd(m) * 0.3f; m.wander_t = 2.0f + 1.5f * (rnd(m) + 1.0f); }
        const float k = clearance(in);
        const float v = AUTO_CRUISE * (0.35f + 0.65f * k);
        if (avoid(in, m, dt, feedback, v, o)) return;
        o.v = v;
        o.w = clampf(-in.best_dir * 0.9f + m.wander * k, -1.0f, 1.0f) * AUTO_TURN;
        o.act = RA_DRIVING;
        o.note = "exploring";
        return;
    }

    if (mode == RM_FOLLOW) {
        if (!in.tgt_set) { o.act = RA_PAUSED; o.note = "show me what to follow"; return; }
        if (in.tgt_found) {
            m.lost_t = 0;
            m.last_tgt_x = in.tgt_x;
            const float want = 0.06f; /* apparent size to hold: 6 % of the view */
            const float e = (want - in.tgt_size) / want;
            o.w = clampf(-in.tgt_x * 1.2f, -1.0f, 1.0f) * AUTO_TURN;
            o.v = clampf(e * 0.6f, -0.35f, 1.0f) * AUTO_CRUISE;
            if (in.nose_blocked && o.v > 0) o.v = 0;
            o.act = RA_TRACKING;
            o.note = "following";
        } else {
            m.lost_t += dt;
            if (m.lost_t < 5.0f) {
                o.w = (m.last_tgt_x >= 0 ? -1.0f : 1.0f) * AUTO_TURN * 0.6f;
                o.act = RA_SEARCHING;
                o.note = "where did it go?";
            } else {
                o.act = RA_PAUSED;
                o.note = "lost the target";
            }
        }
        return;
    }

    if (mode == RM_WAYPOINT) {
        if (in.wp_count <= 0) { o.act = RA_PAUSED; o.note = "no places marked"; return; }
        if (!in.pos_valid) { o.act = RA_PAUSED; o.note = "need a GPS fix"; return; }
        if (m.wp_index >= in.wp_count) {
            o.act = RA_ARRIVED;
            o.note = "arrived";
            m.done_t += dt;
            o.finished = m.done_t > 2.0f;
            return;
        }
        float v, w;
        if (!in.heading_valid) {
            /* no idea where north is yet: a straight run gives GPS a baseline */
            v = AUTO_CRUISE * 0.8f * (0.35f + 0.65f * clearance(in));
            w = 0;
            o.act = RA_HEADING;
            o.note = "finding north";
        } else {
            NavGoto g;
            nav_goto(in.x, in.y, in.heading_deg, in.wp_x[m.wp_index], in.wp_y[m.wp_index], AUTO_CRUISE, AUTO_TURN,
                     NAV_ARRIVE_RADIUS_M, g);
            o.wp_dist_m = g.dist_m;
            if (g.arrived) {
                m.wp_index++;
                m.done_t = 0;
                o.act = RA_ARRIVED;
                o.note = "reached a place";
                return;
            }
            v = g.v * (0.35f + 0.65f * clearance(in));
            w = g.w;
            o.act = RA_DRIVING;
            o.note = "going to a place";
        }
        const RobotAct act = o.act;
        const char *note = o.note;
        if (avoid(in, m, dt, feedback, v, o)) return;
        o.v = v;
        o.w = w;
        o.act = act;
        o.note = note;
        return;
    }
}

/* ================================================================== */
/* task                                                                */
/* ================================================================== */

static SemaphoreHandle_t s_mux;
static TaskHandle_t s_task;
static RobotState s_rs;
static RobotMode s_mode_req = RM_IDLE;
static bool s_mode_dirty = false, s_arm_req = false, s_assist = true, s_mark = false, s_wp_clear = false;
static float s_man_v = 0, s_man_w = 0;
static int64_t s_man_us = 0, s_link_us = 0;
static volatile bool s_estop_evt = false;

static void say(RobotState &rs, const char *text)
{
    static int64_t last_us = 0;
    const int64_t now = esp_timer_get_time();
    /* the same remark is not repeated within a few seconds */
    if (strncmp(rs.say, text, sizeof rs.say) == 0 && now - last_us < 6000000) return;
    last_us = now;
    snprintf(rs.say, sizeof rs.say, "%s", text);
    rs.say_seq++;
}

static void brain_task(void *)
{
    const float dt = 0.05f;
    RobotMode mode = RM_IDLE;
    BrainMem mem = {};
    brain_mem_reset(mem);
    NavPoseEst pose;
    nav_pose_reset(pose);
    RobotState rs = {};
    float wp_x[BRAIN_MAX_WP], wp_y[BRAIN_MAX_WP];
    int wp_count = 0;
    RobotAct last_act = RA_STOPPED;
    DriveFault last_fault = DF_NONE;
    bool was_blocked = false, was_found = false, was_low = false;
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(50));
        const int64_t now = esp_timer_get_time();

        /* ---- requests from the phone / UI ---- */
        xSemaphoreTake(s_mux, portMAX_DELAY);
        const bool mode_changed = s_mode_dirty && s_mode_req != mode;
        if (s_mode_dirty) { mode = s_mode_req; s_mode_dirty = false; }
        const bool arm_req = s_arm_req, assist = s_assist;
        const bool mark = s_mark, clear = s_wp_clear;
        s_mark = s_wp_clear = false;
        const float man_age = s_man_us ? (float)(now - s_man_us) * 1e-6f : 1e9f;
        const float man_v = man_age < 0.4f ? s_man_v : 0.0f, man_w = man_age < 0.4f ? s_man_w : 0.0f;
        const float link_age = s_link_us ? (float)(now - s_link_us) * 1e-6f : 1e9f;
        xSemaphoreGive(s_mux);

        /* ---- sensors ---- */
        DriveState ds;
        drive_get(&ds);
        VisionState vs;
        vision_get(&vs);
        ImuData imu;
        imu_get(&imu);
        GpsData gps;
        gps_get(&gps);
        BatteryInfo bat;
        battery_get(&bat);

        /* the camera works for the robot whenever it is not idle */
        camera_request(CAM_USER_VISION, mode != RM_IDLE);

        /* ---- pose ---- */
        float x, y, heading;
        bool pos_valid, heading_valid;
        if (ds.simulated) { /* bench: the virtual robot is the truth */
            x = ds.x_m; y = ds.y_m; heading = ds.heading_deg;
            pos_valid = heading_valid = true;
        } else {
            const bool gps_ok = gps.pos_valid && gps.hacc_m < NAV_MIN_FIX_ACC_M;
            const bool straight = ds.armed && ds.v_cmd > 0.1f && fabsf(ds.w_cmd) < 0.08f;
            nav_pose_update(pose, gps_ok, gps.lat, gps.lon, gps.hacc_m, imu.yaw_deg, straight);
            x = pose.x; y = pose.y; heading = pose.heading_deg;
            pos_valid = pose.pos_valid;
            heading_valid = pose.heading_valid;
        }
        if (clear) { wp_count = 0; mem.wp_index = 0; }
        if (mark && pos_valid && wp_count < BRAIN_MAX_WP) {
            wp_x[wp_count] = x;
            wp_y[wp_count] = y;
            wp_count++;
        }
        if (mode_changed) {
            brain_mem_reset(mem);
            vis_floor_reset();
        }

        /* ---- decide ---- */
        BrainIn in = {};
        in.man_v = man_v;
        in.man_w = man_w;
        in.assist = assist;
        in.vis_ok = vs.active && !vs.dark && !vs.blind && vs.floor.conf > 0.15f;
        in.vis_conf = vs.floor.conf;
        in.blocked = vs.floor.blocked;
        in.nose_blocked = vs.floor.nose_blocked;
        in.center_free_m = vs.floor.center_free_m;
        in.best_dir = vs.floor.best_dir;
        /* on the bench the real camera does not move with the virtual robot */
        in.img_moving = ds.simulated ? true : vs.moving;
        in.expansion_per_s = vs.expansion_per_s;
        in.tgt_set = vs.target.set;
        in.tgt_found = vs.target.found;
        in.tgt_x = vs.target.x;
        in.tgt_size = vs.target.size;
        in.pos_valid = pos_valid;
        in.heading_valid = heading_valid;
        in.x = x;
        in.y = y;
        in.heading_deg = heading;
        in.wp_count = wp_count;
        memcpy(in.wp_x, wp_x, sizeof wp_x);
        memcpy(in.wp_y, wp_y, sizeof wp_y);
        in.link_ok = link_age < AUTO_LINK_TIMEOUT_S;
        in.battery_critical = bat.present && bat.critical;
        in.armed = ds.armed;

        BrainOut out;
        brain_policy(mode, in, mem, dt, out);
        if (out.finished) mode = RM_IDLE;
        if (out.relearn_floor) { vis_floor_reset(); say(rs, "Hmm, is this a new floor?"); }

        /* ---- act ---- */
        drive_request_arm(arm_req && mode != RM_IDLE);
        if (mode != RM_IDLE) drive_command(out.v, out.w);

        /* ---- report + personality ---- */
        rs.mode = mode;
        rs.act = out.act;
        snprintf(rs.note, sizeof rs.note, "%s", out.note);
        rs.drive = ds;
        rs.link = link_age < 3.0f;
        rs.link_age_s = link_age > 9999.0f ? 9999.0f : link_age;
        rs.assist = assist;
        rs.vis_ok = in.vis_ok;
        rs.vis_conf = in.vis_conf;
        rs.center_free_m = in.center_free_m;
        rs.best_dir = in.best_dir;
        rs.blocked = in.blocked;
        rs.pos_valid = pos_valid;
        rs.heading_valid = heading_valid;
        rs.pos_simulated = ds.simulated;
        rs.x_m = x;
        rs.y_m = y;
        rs.heading_deg = heading;
        rs.wp_count = wp_count;
        rs.wp_index = mem.wp_index;
        rs.wp_dist_m = out.wp_dist_m;
        memcpy(rs.wp_x, wp_x, sizeof wp_x);
        memcpy(rs.wp_y, wp_y, sizeof wp_y);

        float gaze = 0;
        if (mode == RM_FOLLOW && vs.target.found) gaze = vs.target.x;
        else if (mode != RM_IDLE && in.vis_ok) gaze = in.best_dir;
        rs.gaze_x += (gaze - rs.gaze_x) * 0.3f;
        rs.worried = mode != RM_IDLE && in.vis_ok && (in.blocked || out.act == RA_BACKING);
        rs.happy = (mode == RM_FOLLOW && vs.target.found) || out.act == RA_ARRIVED;

        if (s_estop_evt) {
            s_estop_evt = false;
            say(rs, "Stopped!");
        } else if (mode_changed) {
            static const char *hello[] = {"Break time!", "You drive!", "Let's explore!", "I'll follow you!", "On my way!"};
            say(rs, hello[mode]);
        }
        const bool low = bat.present && bat.low;
        if (low && !was_low) say(rs, "My battery is getting low.");
        was_low = low;
        if (ds.fault != last_fault && ds.fault != DF_NONE) {
            say(rs, ds.fault == DF_TILT ? "Hey, put me down!" : ds.fault == DF_FREEFALL ? "Aaah, falling!" :
                    ds.fault == DF_BATTERY ? "I'm so tired..." : ds.fault == DF_NO_DRIVER ? "I can't find my wheels!" : "Stopped!");
        }
        if (mode != RM_IDLE && ds.armed) {
            if (in.blocked && !was_blocked && in.vis_ok) say(rs, "Whoa, something's there!");
            if (out.act == RA_BACKING && last_act != RA_BACKING) say(rs, "Let me back up...");
            if (out.act == RA_ARRIVED && last_act != RA_ARRIVED) say(rs, "Made it!");
            if (mode == RM_FOLLOW && vs.target.found && !was_found) say(rs, "There you are!");
            if (out.act == RA_SEARCHING && last_act != RA_SEARCHING) say(rs, "Where did you go?");
            if (out.act == RA_PAUSED && last_act != RA_PAUSED) say(rs, out.note);
        }
        was_blocked = in.blocked;
        was_found = vs.target.found;
        last_act = out.act;
        last_fault = ds.fault;

        xSemaphoreTake(s_mux, portMAX_DELAY);
        s_rs = rs;
        if (out.finished) s_mode_req = RM_IDLE;
        xSemaphoreGive(s_mux);
    }
}

void brain_start(void)
{
    s_mux = xSemaphoreCreateMutex();
    memset(&s_rs, 0, sizeof s_rs);
    /* 20 Hz decision loop: its stack can live in PSRAM */
    if (xTaskCreatePinnedToCoreWithCaps(brain_task, "brain", 6144, NULL, 5, &s_task, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS)
        xTaskCreatePinnedToCore(brain_task, "brain", 6144, NULL, 5, &s_task, 0);
    ESP_LOGI(TAG, "ready");
}

void brain_get(RobotState *out)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    *out = s_rs;
    xSemaphoreGive(s_mux);
}

void brain_set_mode(RobotMode m)
{
    if (m >= RM_COUNT) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_mode_req = m;
    s_mode_dirty = true;
    xSemaphoreGive(s_mux);
}

void brain_manual(float v, float w)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_man_v = v;
    s_man_w = w;
    s_man_us = s_link_us = esp_timer_get_time();
    xSemaphoreGive(s_mux);
}

void brain_link_seen(void)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_link_us = esp_timer_get_time();
    xSemaphoreGive(s_mux);
}

void brain_arm(bool on)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_arm_req = on;
    xSemaphoreGive(s_mux);
}

void brain_estop(void)
{
    drive_estop();
    s_estop_evt = true;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_arm_req = false;
    s_mode_req = RM_IDLE;
    s_mode_dirty = true;
    xSemaphoreGive(s_mux);
}

void brain_set_assist(bool on) { s_assist = on; }

void brain_wp_mark(void) { s_mark = true; }
void brain_wp_clear(void) { s_wp_clear = true; }

uint32_t brain_stack_free(void) { return s_task ? uxTaskGetStackHighWaterMark(s_task) : 0; }
