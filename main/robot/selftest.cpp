#include "selftest.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "battery.h"
#include "brain.h"
#include "drive.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "motors.h"
#include "nav.h"
#include "net.h"
#include "robot_config.h"
#include "vision.h"

static volatile bool s_running = false;
static int s_pass, s_fail;

static void check(const char *name, bool ok, const char *fmt, ...)
{
    char d[120];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(d, sizeof d, fmt, ap);
    va_end(ap);
    printf("TEST %s %s %s\n", name, ok ? "PASS" : "FAIL", d);
    if (ok) s_pass++; else s_fail++;
}

static uint32_t s_rng = 12345;
static float frand(void) /* 0..1 */
{
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return (float)(s_rng & 0xFFFFFF) / 16777216.0f;
}
static float gauss(void) { return (frand() + frand() + frand() + frand() - 2.0f) * 1.73f; } /* ~N(0,1) */

/* ------------------------------------------------------------------ */
/* drive core                                                          */
/* ------------------------------------------------------------------ */

static DriveInputs din(float v, float w)
{
    DriveInputs in = {};
    in.v_req = v;
    in.w_req = w;
    in.cmd_fresh = true;
    in.arm_request = true;
    in.imu_ok = true;
    in.acc_g = 1.0f;
    in.driver_ready = true;
    in.speed_scale = 1.0f;
    return in;
}

static void test_drive(void)
{
    DriveCore c;
    DriveOutputs o;
    const float dt = 0.02f;

    /* arming needs a neutral stick */
    drive_core_reset(c);
    DriveInputs in = din(0.8f, 0);
    drive_core_step(c, in, dt, o);
    check("drive.arm_needs_neutral", !o.armed, "armed=%d with stick at 0.8", o.armed);
    in = din(0, 0);
    drive_core_step(c, in, dt, o);
    check("drive.arm_from_neutral", o.armed, "armed=%d", o.armed);

    /* acceleration limit and final speed cap */
    in = din(1.0f, 0);
    drive_core_step(c, in, dt, o);
    const float first = o.v;
    for (int i = 0; i < 100; i++) drive_core_step(c, in, dt, o);
    check("drive.ramp", first <= DRIVE_ACCEL_PER_S * dt + 1e-4f && first > 0, "first step %.3f (limit %.3f)", first, DRIVE_ACCEL_PER_S * dt);
    check("drive.speed_cap", fabsf(o.v - DRIVE_MAX_SPEED_FRAC) < 0.01f, "v=%.3f cap=%.2f", o.v, DRIVE_MAX_SPEED_FRAC);
    check("drive.straight", fabsf(o.left - o.right) < 1e-3f && o.left > 0, "L=%.2f R=%.2f", o.left, o.right);

    /* dead-man: command goes stale -> wheels stop within the decel ramp */
    in.cmd_fresh = false;
    for (int i = 0; i < 30; i++) drive_core_step(c, in, dt, o);
    check("drive.deadman", o.left == 0 && o.right == 0 && o.armed, "L=%.2f R=%.2f after 0.6 s without commands", o.left, o.right);

    /* turning: + w = left = right wheel faster */
    in = din(0, 0.6f);
    for (int i = 0; i < 60; i++) drive_core_step(c, in, dt, o);
    check("drive.turn_sign", o.right > 0.05f && o.left < -0.05f, "L=%.2f R=%.2f for a left turn", o.left, o.right);

    /* mixer never exceeds full scale and keeps the turn */
    in = din(1.0f, 1.0f);
    in.speed_scale = 1.0f;
    for (int i = 0; i < 100; i++) drive_core_step(c, in, dt, o);
    check("drive.mixer_limits", fabsf(o.left) <= 1.0001f && fabsf(o.right) <= 1.0001f && o.right > o.left, "L=%.2f R=%.2f", o.left, o.right);

    /* emergency stop latches until the user disarms */
    in = din(0.5f, 0);
    in.estop = true;
    drive_core_step(c, in, dt, o);
    const bool cut = !o.armed && o.left == 0 && o.right == 0 && o.fault == DF_ESTOP;
    in.estop = false;
    drive_core_step(c, in, dt, o);
    const bool latched = !o.armed && o.fault == DF_ESTOP;
    in.arm_request = false;
    drive_core_step(c, in, dt, o);
    const bool cleared = o.fault == DF_NONE;
    check("drive.estop", cut && latched && cleared, "cut=%d latched=%d cleared_on_disarm=%d", cut, latched, cleared);

    /* tipped over / picked up */
    drive_core_reset(c);
    in = din(0, 0);
    drive_core_step(c, in, dt, o);
    in = din(0.5f, 0);
    in.tilt_deg = 60.0f;
    int steps = 0;
    while (o.armed && steps < 100) { drive_core_step(c, in, dt, o); steps++; }
    check("drive.tilt_fault", o.fault == DF_TILT && steps * dt < 0.5f, "fault=%s after %.2f s at 60 deg", drive_fault_name(o.fault), steps * dt);

    /* free fall */
    drive_core_reset(c);
    in = din(0, 0);
    drive_core_step(c, in, dt, o);
    in.acc_g = 0.1f;
    for (int i = 0; i < 10; i++) drive_core_step(c, in, dt, o);
    check("drive.freefall_fault", o.fault == DF_FREEFALL, "fault=%s", drive_fault_name(o.fault));

    /* empty battery, missing driver */
    drive_core_reset(c);
    in = din(0, 0);
    drive_core_step(c, in, dt, o);
    in.battery_critical = true;
    drive_core_step(c, in, dt, o);
    check("drive.battery_fault", o.fault == DF_BATTERY && !o.armed, "fault=%s", drive_fault_name(o.fault));
    drive_core_reset(c);
    in = din(0, 0);
    in.driver_ready = false;
    drive_core_step(c, in, dt, o);
    check("drive.no_driver", o.fault == DF_NO_DRIVER && !o.armed, "fault=%s", drive_fault_name(o.fault));

    /* yaw loop: robot pulls to the right while told to go straight -> correction to the left */
    drive_core_reset(c);
    in = din(0, 0);
    drive_core_step(c, in, dt, o);
    in = din(0.6f, 0);
    in.yaw_assist = true;
    in.yaw_rate_dps = -25.0f;
    for (int i = 0; i < 100; i++) drive_core_step(c, in, dt, o);
    check("drive.yaw_assist", o.right > o.left + 0.05f, "L=%.2f R=%.2f while drifting right", o.left, o.right);
}

/* ------------------------------------------------------------------ */
/* navigation                                                          */
/* ------------------------------------------------------------------ */

static void test_nav(void)
{
    float x, y;
    nav_ll_to_local(40.0, 44.0, 40.001, 44.0, &x, &y);
    check("nav.local_north", fabsf(y - 111.19f) < 0.5f && fabsf(x) < 0.01f, "0.001 deg lat = %.2f m", y);
    nav_ll_to_local(40.0, 44.0, 40.0, 44.001, &x, &y);
    check("nav.local_east", fabsf(x - 85.18f) < 0.5f, "0.001 deg lon at 40N = %.2f m", x);
    check("nav.bearing", fabsf(nav_bearing_deg(1, 1) - 45.0f) < 0.1f && fabsf(nav_bearing_deg(-1, 0) - 270.0f) < 0.1f, "NE=%.0f W=%.0f", nav_bearing_deg(1, 1), nav_bearing_deg(-1, 0));

    NavGoto g;
    nav_goto(0, 0, 0, 10, 0, 0.5f, 0.5f, 2.0f, g); /* facing north, target due east */
    check("nav.goto_turns_right", g.w < -0.2f && g.v < 0.05f && fabsf(g.err_deg - 90.0f) < 0.5f, "err=%.0f w=%.2f v=%.2f", g.err_deg, g.w, g.v);
    nav_goto(0, 0, 90, 10, 0, 0.5f, 0.5f, 2.0f, g); /* facing it */
    check("nav.goto_drives", g.v > 0.4f && fabsf(g.w) < 0.02f, "v=%.2f w=%.2f", g.v, g.w);
    nav_goto(0, 0, 90, 1, 0, 0.5f, 0.5f, 2.0f, g);
    check("nav.goto_arrives", g.arrived && g.v == 0, "dist=%.1f arrived=%d", g.dist_m, g.arrived);

    check("battery.curve", battery_percent_from_volts(3.1f) == 0 && battery_percent_from_volts(4.2f) == 100 &&
          battery_percent_from_volts(3.7f) > 30 && battery_percent_from_volts(3.7f) < 60,
          "3.1V=%d%% 3.7V=%d%% 4.2V=%d%%", battery_percent_from_volts(3.1f), battery_percent_from_volts(3.7f), battery_percent_from_volts(4.2f));
}

/* A whole GPS mission with the real decision code: brain_policy -> drive core ->
 * a kinematic robot -> noisy GPS + drifting gyro -> pose estimator -> brain. */
static void test_mission(void)
{
    const float dt = 0.05f;
    const double lat0 = 51.4779, lon0 = 0.0015;
    const float wpx[3] = {18, 18, -6}, wpy[3] = {6, 28, 24};
    float tx = 0, ty = 0, th = 200.0f; /* true pose, starts facing roughly south-west */
    float gyro_yaw = 0, drift = 0.02f;  /* deg/s gyro drift */
    float wl = 0, wr = 0;
    DriveCore core;
    drive_core_reset(core);
    NavPoseEst pose;
    nav_pose_reset(pose);
    BrainMem mem = {};
    brain_mem_reset(mem);
    BrainOut bo = {};
    float gx = 0, gy = 0;
    double glat = lat0, glon = lon0;
    int reached = 0, steps = 0;
    float worst_heading_err = 0, t_first_heading = -1;
    const int max_steps = (int)(1500.0f / dt);
    const float full = drive_full_speed_mps();

    for (steps = 0; steps < max_steps; steps++) {
        if (steps % 4 == 0) { /* 5 Hz GPS, about 1.2 m of noise that wanders slowly */
            gx += (tx + gauss() * 1.2f - gx) * 0.5f;
            gy += (ty + gauss() * 1.2f - gy) * 0.5f;
            glat = lat0 + gy / 111194.9;
            glon = lon0 + gx / (111194.9 * cos(lat0 * 0.017453292519943295));
        }
        const bool straight = core.armed && core.v > 0.1f && fabsf(core.w) < 0.08f;
        nav_pose_update(pose, true, glat, glon, 1.5f, gyro_yaw, straight);

        BrainIn in = {};
        in.vis_ok = true;
        in.vis_conf = 1;
        in.center_free_m = 3.0f;
        in.img_moving = true;
        in.pos_valid = pose.pos_valid;
        in.heading_valid = pose.heading_valid;
        in.x = pose.x;
        in.y = pose.y;
        in.heading_deg = pose.heading_deg;
        in.wp_count = 3;
        memcpy(in.wp_x, wpx, sizeof wpx);
        memcpy(in.wp_y, wpy, sizeof wpy);
        in.link_ok = true;
        in.armed = core.armed;
        brain_policy(RM_WAYPOINT, in, mem, dt, bo);
        if (bo.finished || mem.wp_index >= 3) { reached = 3; break; }
        reached = mem.wp_index;

        DriveInputs di = din(bo.v, bo.w);
        di.yaw_assist = true;
        di.yaw_rate_dps = (wr - wl) / TRACK_WIDTH_M * 57.29578f;
        DriveOutputs dout;
        drive_core_step(core, di, dt, dout);
        wl += (dout.left * full - wl) * (dt / 0.12f);
        wr += (dout.right * full - wr) * (dt / 0.12f);
        const float v = 0.5f * (wl + wr), wdps = (wr - wl) / TRACK_WIDTH_M * 57.29578f;
        th -= wdps * dt;
        tx += v * dt * sinf(th * 0.01745329f);
        ty += v * dt * cosf(th * 0.01745329f);
        gyro_yaw = nav_wrap180(gyro_yaw + (wdps + drift) * dt);

        if (pose.heading_valid) {
            if (t_first_heading < 0) t_first_heading = steps * dt;
            const float e = fabsf(nav_wrap180(pose.heading_deg - th));
            if (steps * dt > t_first_heading + 30.0f && e > worst_heading_err) worst_heading_err = e;
        }
        if (steps % 100 == 0) printf("SIM %.1f %.2f %.2f %.2f %.2f %d\n", steps * dt, tx, ty, pose.x, pose.y, mem.wp_index);
        if (steps % 2000 == 1999) vTaskDelay(1); /* let the idle task breathe */
    }
    const float last = sqrtf((tx - wpx[2]) * (tx - wpx[2]) + (ty - wpy[2]) * (ty - wpy[2]));
    printf("SIM %.1f %.2f %.2f %.2f %.2f %d\n", steps * dt, tx, ty, pose.x, pose.y, reached);
    check("mission.heading_found", t_first_heading > 0 && t_first_heading < 200.0f, "north known after %.0f s of driving", t_first_heading);
    check("mission.heading_quality", worst_heading_err < 35.0f, "worst heading error after settling %.0f deg", worst_heading_err);
    check("mission.waypoints", reached == 3 && last < NAV_ARRIVE_RADIUS_M + 3.0f, "reached %d/3 in %.0f s, true distance to the last one %.1f m", reached, steps * dt, last);
}

/* ------------------------------------------------------------------ */
/* vision on synthetic scenes                                          */
/* ------------------------------------------------------------------ */

static void fill(VisGrid &g, int x0, int y0, int x1, int y1, int r, int gg, int b, int noise)
{
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) {
            if (x < 0 || y < 0 || x >= VIS_W || y >= VIS_H) continue;
            const int n = noise ? (int)(frand() * noise) - noise / 2 : 0;
            int R = r + n, G = gg + n, B = b + n;
            g.r[y][x] = (uint8_t)(R < 0 ? 0 : R > 255 ? 255 : R);
            g.g[y][x] = (uint8_t)(G < 0 ? 0 : G > 255 ? 255 : G);
            g.b[y][x] = (uint8_t)(B < 0 ? 0 : B > 255 ? 255 : B);
        }
}

static void test_vision(void)
{
    VisGrid *g = (VisGrid *)heap_caps_malloc(sizeof(VisGrid) * 2, MALLOC_CAP_SPIRAM);
    if (!g) g = (VisGrid *)heap_caps_malloc(sizeof(VisGrid) * 2, MALLOC_CAP_INTERNAL);
    if (!g) { check("vision.memory", false, "no memory for test images"); return; }
    VisGrid &a = g[0], &b = g[1];
    VisFloor f;

    /* open floor (wood-ish) up to a blue-grey wall that starts at row 14 */
    fill(a, 0, 0, VIS_W - 1, VIS_H - 1, 170, 130, 90, 10);
    fill(a, 0, 0, VIS_W - 1, 14, 90, 110, 150, 8);
    vis_luma(a);
    vis_floor_reset();
    vis_floor(a, f);
    const float wall = vis_row_to_distance(15.0f);
    check("vision.open_floor", !f.blocked && f.conf > 0.6f && fabsf(f.center_free_m - wall) < wall * 0.25f,
          "free %.2f m (wall drawn at %.2f m), trust %.2f", f.center_free_m, wall, f.conf);

    /* a red box close in on the left half of the corridor */
    fill(a, 20, 30, 44, 50, 200, 40, 40, 6);
    vis_luma(a);
    vis_floor(a, f);
    check("vision.obstacle_left", f.center_free_m < wall * 0.6f && f.best_dir > 0.15f,
          "corridor free %.2f m, steer %.2f (+ = right)", f.center_free_m, f.best_dir);

    /* box right at the wheels across the whole corridor */
    fill(a, 22, 34, 58, VIS_H - 1, 200, 40, 40, 6);
    vis_luma(a);
    vis_floor(a, f);
    check("vision.blocked", f.blocked, "blocked=%d nose=%d free %.2f m", f.blocked, f.nose_blocked, f.center_free_m);

    /* distance scale sanity: lower rows are nearer */
    check("vision.geometry", vis_row_to_distance(59) < vis_row_to_distance(40) && vis_row_to_distance(40) < vis_row_to_distance(20),
          "row59 %.2f m, row40 %.2f m, row20 %.2f m", vis_row_to_distance(59), vis_row_to_distance(40), vis_row_to_distance(20));

    /* image motion: random texture shifted 2 cells right and 1 down */
    for (int y = 0; y < VIS_H; y++)
        for (int x = 0; x < VIS_W; x++) a.l[y][x] = (uint8_t)(40 + frand() * 170);
    for (int y = 0; y < VIS_H; y += 3) /* blobs bigger than a cell, as real pictures have */
        for (int x = 0; x < VIS_W; x += 3) {
            const uint8_t v = a.l[y][x];
            for (int j = 0; j < 3 && y + j < VIS_H; j++)
                for (int i = 0; i < 3 && x + i < VIS_W; i++) a.l[y + j][x + i] = v;
        }
    for (int y = 0; y < VIS_H; y++)
        for (int x = 0; x < VIS_W; x++) {
            const int sx = x - 2, sy = y - 1;
            b.l[y][x] = (sx >= 0 && sy >= 0) ? a.l[sy][sx] : 128;
        }
    VisFlow fw;
    vis_flow(a.l, b.l, fw);
    check("vision.flow_shift", fabsf(fw.dx - 2.0f) < 0.01f && fabsf(fw.dy - 1.0f) < 0.01f && fw.valid_blocks >= 8,
          "dx=%.1f dy=%.1f from %d blocks", fw.dx, fw.dy, fw.valid_blocks);
    vis_flow(a.l, a.l, fw);
    check("vision.flow_still", fw.dx == 0 && fw.dy == 0 && fw.motion < 0.5f, "dx=%.1f dy=%.1f motion=%.1f", fw.dx, fw.dy, fw.motion);

    /* looming: the same texture magnified 8 % about the centre */
    for (int y = 0; y < VIS_H; y++)
        for (int x = 0; x < VIS_W; x++) {
            const int sx = (int)lroundf(VIS_W * 0.5f + (x - VIS_W * 0.5f) / 1.08f), sy = (int)lroundf(VIS_H * 0.5f + (y - VIS_H * 0.5f) / 1.08f);
            b.l[y][x] = a.l[sy][sx];
        }
    vis_flow(a.l, b.l, fw);
    check("vision.looming", fw.expansion > 0.03f, "expansion %.3f per frame for an 8 %% zoom", fw.expansion);

    /* colour target: learn orange in the middle, find it again up right */
    fill(a, 0, 0, VIS_W - 1, VIS_H - 1, 120, 120, 120, 12);
    fill(a, 33, 23, 46, 36, 240, 120, 20, 8);
    VisTarget t = {};
    vis_target_learn(a, t);
    fill(a, 0, 0, VIS_W - 1, VIS_H - 1, 120, 120, 120, 12);
    fill(a, 58, 10, 67, 19, 240, 120, 20, 8);
    vis_target_track(a, t);
    const float ex = (62.5f + 0.5f) / (VIS_W * 0.5f) - 1.0f, ey = (14.5f + 0.5f) / (VIS_H * 0.5f) - 1.0f;
    check("vision.target", t.found && fabsf(t.x - ex) < 0.08f && fabsf(t.y - ey) < 0.1f && fabsf(t.size - 100.0f / (VIS_W * VIS_H)) < 0.01f,
          "found=%d at (%.2f, %.2f), expected (%.2f, %.2f), size %.3f", t.found, t.x, t.y, ex, ey, t.size);
    fill(a, 0, 0, VIS_W - 1, VIS_H - 1, 120, 120, 120, 12);
    vis_target_track(a, t);
    check("vision.target_lost", !t.found, "found=%d on an empty scene", t.found);

    heap_caps_free(g);
    vis_floor_reset();
}

/* ------------------------------------------------------------------ */
/* behaviour                                                           */
/* ------------------------------------------------------------------ */

static BrainIn bin(void)
{
    BrainIn in = {};
    in.vis_ok = true;
    in.vis_conf = 1;
    in.center_free_m = 3.0f;
    in.img_moving = true;
    in.link_ok = true;
    in.armed = true;
    in.pos_valid = in.heading_valid = true;
    return in;
}

static void test_brain(void)
{
    BrainMem m = {};
    BrainOut o;
    BrainIn in = bin();

    brain_mem_reset(m);
    in.man_v = 0.8f;
    in.assist = true;
    in.blocked = true;
    in.center_free_m = 0.05f;
    brain_policy(RM_MANUAL, in, m, 0.05f, o);
    const bool stopped = o.v == 0 && o.act == RA_BLOCKED;
    in.man_v = -0.5f;
    brain_policy(RM_MANUAL, in, m, 0.05f, o);
    check("brain.assist_stops", stopped && o.v < -0.4f, "forward into obstacle vetoed=%d, reverse still allowed v=%.2f", stopped, o.v);
    in.assist = false;
    in.man_v = 0.8f;
    brain_policy(RM_MANUAL, in, m, 0.05f, o);
    check("brain.assist_off", o.v > 0.7f, "v=%.2f with assist off", o.v);

    in = bin();
    brain_mem_reset(m);
    brain_policy(RM_EXPLORE, in, m, 0.05f, o);
    check("brain.explore_cruise", o.v > 0.2f && o.act == RA_DRIVING, "v=%.2f act=%s", o.v, robot_act_name(o.act));
    in.blocked = true;
    in.center_free_m = 0.08f;
    in.best_dir = 0.6f; /* free space on the right */
    brain_policy(RM_EXPLORE, in, m, 0.05f, o);
    check("brain.explore_avoids", o.v == 0 && o.w < -0.1f && o.act == RA_AVOIDING, "v=%.2f w=%.2f act=%s", o.v, o.w, robot_act_name(o.act));
    in.blocked = false;
    in.center_free_m = 2.0f;
    for (int i = 0; i < 12; i++) brain_policy(RM_EXPLORE, in, m, 0.05f, o);
    check("brain.explore_resumes", o.v > 0.2f && o.act == RA_DRIVING, "v=%.2f act=%s", o.v, robot_act_name(o.act));
    brain_mem_reset(m);
    in.nose_blocked = in.blocked = true;
    brain_policy(RM_EXPLORE, in, m, 0.05f, o);
    check("brain.explore_backs_up", o.v < -0.1f && o.act == RA_BACKING, "v=%.2f act=%s", o.v, robot_act_name(o.act));
    in = bin();
    brain_mem_reset(m);
    in.img_moving = false;
    for (int i = 0; i < 60; i++) brain_policy(RM_EXPLORE, in, m, 0.05f, o);
    check("brain.stuck_recovery", o.act == RA_BACKING || o.act == RA_AVOIDING, "act=%s after 3 s without image motion", robot_act_name(o.act));
    in = bin();
    brain_mem_reset(m);
    in.blocked = true; /* everything looks like an obstacle, whichever way the robot turns */
    in.center_free_m = 0.05f;
    float t_relearn = -1;
    for (int i = 0; i < 400 && t_relearn < 0; i++) {
        brain_policy(RM_EXPLORE, in, m, 0.05f, o);
        if (o.relearn_floor) t_relearn = i * 0.05f;
    }
    check("brain.relearn_floor", t_relearn > 5.0f && t_relearn < 15.0f, "boxed in on all sides: floor colour learned afresh after %.1f s", t_relearn);

    in = bin();
    brain_mem_reset(m);
    in.tgt_set = in.tgt_found = true;
    in.tgt_x = 0.5f;   /* target right of centre, small = far */
    in.tgt_size = 0.01f;
    brain_policy(RM_FOLLOW, in, m, 0.05f, o);
    const bool approach = o.w < -0.1f && o.v > 0.1f;
    in.tgt_x = 0;
    in.tgt_size = 0.2f; /* too close */
    brain_policy(RM_FOLLOW, in, m, 0.05f, o);
    check("brain.follow", approach && o.v < 0, "turns to and approaches a far target=%d, backs off a near one v=%.2f", approach, o.v);
    in.tgt_found = false;
    brain_policy(RM_FOLLOW, in, m, 0.05f, o);
    const bool searching = o.act == RA_SEARCHING && o.v == 0 && fabsf(o.w) > 0.1f;
    for (int i = 0; i < 110; i++) brain_policy(RM_FOLLOW, in, m, 0.05f, o);
    check("brain.follow_lost", searching && o.act == RA_PAUSED && o.w == 0, "searches=%d then gives up act=%s", searching, robot_act_name(o.act));

    in = bin();
    brain_mem_reset(m);
    in.link_ok = false;
    brain_policy(RM_EXPLORE, in, m, 0.05f, o);
    const bool link = o.v == 0 && o.act == RA_PAUSED;
    in = bin();
    in.vis_ok = false;
    brain_policy(RM_EXPLORE, in, m, 0.05f, o);
    const bool blind = o.v == 0 && o.act == RA_PAUSED;
    in = bin();
    in.battery_critical = true;
    brain_policy(RM_EXPLORE, in, m, 0.05f, o);
    const bool batt = o.v == 0 && o.act == RA_PAUSED;
    in = bin();
    in.armed = false;
    in.man_v = 1;
    brain_policy(RM_MANUAL, in, m, 0.05f, o);
    check("brain.safety_pauses", link && blind && batt && o.v == 0, "phone gone=%d blind=%d battery=%d not armed v=%.2f", link, blind, batt, o.v);
}

/* ------------------------------------------------------------------ */
/* phone API through the local network stack                           */
/* ------------------------------------------------------------------ */

static char s_body[2048];
static int s_body_len, s_total;

/* Minimal HTTP/1.1 GET against our own access-point address: the request goes
 * through the real TCP/IP stack and the real web server of the robot. */
static int http_get(const char *path)
{
    s_body_len = s_total = 0;
    s_body[0] = 0;
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    struct timeval tv = {8, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
    struct sockaddr_in a = {};
    a.sin_family = AF_INET;
    a.sin_port = htons(80);
    a.sin_addr.s_addr = inet_addr("192.168.4.1");
    if (connect(fd, (struct sockaddr *)&a, sizeof a) != 0) { close(fd); return -2; }
    char req[160];
    int n = snprintf(req, sizeof req, "GET %s HTTP/1.1\r\nHost: 192.168.4.1\r\nConnection: close\r\n\r\n", path);
    if (send(fd, req, n, 0) != n) { close(fd); return -3; }

    static char hdr[700];
    int hl = 0, status = -4, content_len = -1;
    bool in_body = false;
    char chunk[512];
    for (;;) {
        int r = recv(fd, chunk, sizeof chunk, 0);
        if (r <= 0) break;
        int off = 0;
        if (!in_body) {
            while (off < r && !in_body) {
                if (hl < (int)sizeof hdr - 1) hdr[hl++] = chunk[off];
                off++;
                if (hl >= 4 && memcmp(hdr + hl - 4, "\r\n\r\n", 4) == 0) {
                    hdr[hl] = 0;
                    in_body = true;
                    if (strncmp(hdr, "HTTP/1.", 7) == 0) status = atoi(hdr + 9);
                    const char *cl = strcasestr(hdr, "Content-Length:");
                    if (cl) content_len = atoi(cl + 15);
                }
            }
        }
        if (in_body && off < r) {
            const int nb = r - off;
            s_total += nb;
            int room = (int)sizeof s_body - 1 - s_body_len;
            int c = nb < room ? nb : room;
            if (c > 0) { memcpy(s_body + s_body_len, chunk + off, c); s_body_len += c; }
        }
        if (in_body && content_len >= 0 && s_total >= content_len) break;
    }
    close(fd);
    s_body[s_body_len] = 0;
    return status;
}

static float jnum(const char *key) /* crude: first occurrence of "key": */
{
    char pat[32];
    snprintf(pat, sizeof pat, "\"%s\":", key);
    const char *p = strstr(s_body, pat);
    return p ? strtof(p + strlen(pat), NULL) : -999.0f;
}

/* number `key` inside the object `obj` of the state JSON */
static float jnum_in(const char *obj, const char *key)
{
    char pat[32];
    snprintf(pat, sizeof pat, "\"%s\":{", obj);
    const char *o = strstr(s_body, pat);
    if (!o) return -999.0f;
    snprintf(pat, sizeof pat, "\"%s\":", key);
    const char *p = strstr(o, pat);
    return p ? strtof(p + strlen(pat), NULL) : -999.0f;
}

/* video: read the MJPEG stream for a few seconds and count the pictures */
static void test_stream(void)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) { check("api.stream", false, "no socket"); return; }
    struct timeval tv = {3, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
    struct sockaddr_in a = {};
    a.sin_family = AF_INET;
    a.sin_port = htons(81);
    a.sin_addr.s_addr = inet_addr("192.168.4.1");
    int frames = 0;
    long bytes = 0;
    int64_t t_first = 0, t_last = 0;
    if (connect(fd, (struct sockaddr *)&a, sizeof a) == 0) {
        static const char req[] = "GET /stream HTTP/1.1\r\nHost: 192.168.4.1\r\n\r\n";
        send(fd, req, sizeof req - 1, 0);
        static char chunk[1024];
        static const char mark[] = "--pipframe";
        int mi = 0;
        const int64_t t0 = esp_timer_get_time();
        while (esp_timer_get_time() - t0 < 6000000) {
            const int r = recv(fd, chunk, sizeof chunk, 0);
            if (r <= 0) break;
            bytes += r;
            for (int i = 0; i < r; i++) {
                if (chunk[i] == mark[mi]) {
                    if (!mark[++mi]) {
                        mi = 0;
                        frames++;
                        t_last = esp_timer_get_time();
                        if (!t_first) t_first = t_last;
                    }
                } else {
                    mi = chunk[i] == mark[0] ? 1 : 0;
                }
            }
        }
    }
    close(fd);
    const float secs = (float)(t_last - t_first) * 1e-6f;
    const float fps = (frames > 1 && secs > 0.1f) ? (float)(frames - 1) / secs : 0.0f;
    NetInfo ni;
    net_get(&ni);
    check("api.stream", frames >= 8 && fps > 3.0f,
          "%d pictures, %.1f per second, %ld bytes each on average, %.0f ms copy + %.0f ms JPEG per picture", frames, fps,
          frames ? bytes / frames : 0L, ni.blit_ms, ni.jpeg_ms);
    vTaskDelay(pdMS_TO_TICKS(400)); /* the server notices the closed connection and releases the camera */
}

/* The whole chain on real camera frames: Explore mode with virtual wheels.
 * Whatever the camera happens to look at, perception must run at frame rate
 * and the behaviour must have made a decision from it. */
static void test_live(void)
{
    http_get("/api/arm?on=1");
    http_get("/api/mode?m=2");
    float fps = 0, ms = 0, conf = 0, odo0 = -1, odo1 = 0;
    char act[20] = "?";
    bool vis_ok = false, armed = false;
    for (int i = 0; i < 14; i++) { /* the sensor needs a second or two to wake up */
        vTaskDelay(pdMS_TO_TICKS(500));
        if (http_get("/api/state") != 200) continue;
        fps = jnum_in("vis", "fps");
        ms = jnum_in("vis", "ms");
        conf = jnum_in("vis", "conf");
        vis_ok = jnum_in("vis", "ok") == 1;
        armed = jnum("armed") == 1;
        odo1 = jnum_in("pose", "odo");
        if (odo0 < 0) odo0 = odo1;
        const char *p = strstr(s_body, "\"act\":\"");
        if (p) {
            p += 7;
            int n = 0;
            while (p[n] && p[n] != '"' && n < (int)sizeof act - 1) { act[n] = p[n]; n++; }
            act[n] = 0;
        }
    }
    const bool decided = strcmp(act, "stopped") != 0 && strcmp(act, "?") != 0;
    check("live.explore", armed && fps >= 10.0f && decided,
          "vision %.0f fps, %.1f ms per frame, floor confidence %.2f, usable=%d, robot is \"%s\", virtual wheels moved %.1f m",
          fps, ms, conf, vis_ok, act, odo1 - odo0);
    http_get("/api/mode?m=0");
    http_get("/api/arm?on=0");
}

static void test_api(void)
{
    NetInfo ni;
    net_get(&ni);
    if (!ni.started) { check("api.server", false, "web server not running"); return; }

    int st = http_get("/");
    check("api.page", st == 200 && s_total > 4000 && strstr(s_body, "<title>Pip</title>"), "status %d, %d bytes", st, s_total);

    st = http_get("/api/state");
    check("api.state", st == 200 && s_body[0] == '{' && s_body[s_body_len - 1] == '}' && strstr(s_body, "\"vis\":{") && strstr(s_body, "\"gps\":{"),
          "status %d, %d bytes of JSON", st, s_body_len);

    /* drive the simulated robot through the API exactly as the phone does */
    http_get("/api/arm?on=1");
    http_get("/api/mode?m=1");
    http_get("/api/set?assist=0&speed=1");
    vTaskDelay(pdMS_TO_TICKS(300));
    http_get("/api/state");
    const bool armed = jnum("armed") == 1 && jnum("mode") == 1;
    if (!armed) printf("SELFTEST NOTE arming refused: armed=%.0f mode=%.0f tilt=%.0f state=%.200s\n",
                       jnum("armed"), jnum("mode"), jnum("tilt"), s_body);
    const float odo0 = jnum("odo");
    for (int i = 0; i < 12; i++) { http_get("/api/drive?v=1&w=0"); vTaskDelay(pdMS_TO_TICKS(80)); }
    http_get("/api/state");
    const float v = jnum("v"), mps = jnum("mps"), odo1 = jnum("odo");
    check("api.manual_drive", armed && v > 0.3f && mps > 0.05f && odo1 > odo0, "armed+manual=%d, v=%.2f, %.2f m/s, odometer %.2f -> %.2f m", armed, v, mps, odo0, odo1);

    /* dead-man: stop sending, the robot must stop on its own */
    vTaskDelay(pdMS_TO_TICKS(900));
    http_get("/api/state");
    check("api.deadman", fabsf(jnum("v")) < 0.02f && jnum("armed") == 1, "v=%.2f 0.9 s after the last command", jnum("v"));

    /* emergency stop */
    for (int i = 0; i < 4; i++) { http_get("/api/drive?v=1&w=0"); vTaskDelay(pdMS_TO_TICKS(80)); }
    http_get("/api/stop");
    vTaskDelay(pdMS_TO_TICKS(200));
    http_get("/api/state");
    check("api.estop", jnum("armed") == 0 && jnum("mode") == 0 && fabsf(jnum("v")) < 0.01f, "armed=%.0f mode=%.0f v=%.2f", jnum("armed"), jnum("mode"), jnum("v"));

    /* places: mark two, list, clear */
    http_get("/api/wp?clear=1");
    http_get("/api/wp?mark=1");
    vTaskDelay(pdMS_TO_TICKS(150));
    http_get("/api/wp?mark=1");
    vTaskDelay(pdMS_TO_TICKS(150));
    http_get("/api/state");
    const float n2 = jnum("n");
    http_get("/api/wp?clear=1");
    vTaskDelay(pdMS_TO_TICKS(150));
    http_get("/api/state");
    check("api.places", n2 == 2 && jnum("n") == 0, "marked %.0f, after clear %.0f", n2, jnum("n"));

    /* camera picture */
    st = http_get("/snap.jpg");
    const bool jpg = st == 200 && s_body_len > 3 && (uint8_t)s_body[0] == 0xFF && (uint8_t)s_body[1] == 0xD8;
    check("api.snapshot", jpg && s_total > 1500, "status %d, %d bytes, JPEG header %s", st, s_total, jpg ? "ok" : "missing");

    test_stream();
    test_live();

    http_get("/api/set?assist=1&speed=0.6");
    http_get("/api/mode?m=0");
}

/* ------------------------------------------------------------------ */

static void selftest_task(void *)
{
    s_pass = s_fail = 0;
    printf("SELFTEST BEGIN\n");
    MotorsInfo mi;
    motors_get(&mi);
    if (mi.real) {
        printf("SELFTEST REFUSED real motor backend (%s) is active; tests only run in simulation\n", mi.backend);
    } else {
        const int64_t t0 = esp_timer_get_time();
        test_drive();
        test_nav();
        test_vision();
        test_brain();
        test_mission();
        test_api();
        printf("SELFTEST DONE pass=%d fail=%d time=%.1fs stack_free=%u\n", s_pass, s_fail,
               (float)(esp_timer_get_time() - t0) * 1e-6f, (unsigned)uxTaskGetStackHighWaterMark(NULL));
    }
    s_running = false;
    vTaskDeleteWithCaps(NULL);
}

void selftest_start(void)
{
    if (s_running) return;
    s_running = true;
    if (xTaskCreatePinnedToCoreWithCaps(selftest_task, "selftest", 10240, NULL, 3, NULL, 0, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS)
        xTaskCreatePinnedToCore(selftest_task, "selftest", 10240, NULL, 3, NULL, 0);
}

bool selftest_running(void) { return s_running; }
