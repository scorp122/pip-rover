/**
 * brain -- behaviour of the robot: operating modes, arbitration between what
 * was asked and what the camera sees, recovery, and hints for Pip's face.
 *
 *   IDLE      motors off, the robot is a desk companion
 *   MANUAL    phone joystick; the camera may veto driving into things ("assist")
 *   EXPLORE   wander on its own, steering into the free space the camera finds
 *   FOLLOW    keep a learned colour target centred and at a fixed apparent size
 *   WAYPOINT  visit marked places (outdoors, GPS)
 *
 * brain_policy() is the whole decision logic as a pure function of its inputs
 * and a small memory struct; the task only gathers sensors and forwards the
 * result to drive. The self-test runs the same function on synthetic worlds.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "drive.h"

enum RobotMode : uint8_t { RM_IDLE, RM_MANUAL, RM_EXPLORE, RM_FOLLOW, RM_WAYPOINT, RM_COUNT };
enum RobotAct : uint8_t {
    RA_STOPPED, RA_DRIVING, RA_AVOIDING, RA_BACKING, RA_BLOCKED, RA_SEARCHING, RA_TRACKING,
    RA_HEADING, RA_ARRIVED, RA_PAUSED
};
const char *robot_mode_name(RobotMode m);
const char *robot_act_name(RobotAct a);

#define BRAIN_MAX_WP 12

struct BrainIn {
    /* requests */
    float man_v, man_w;
    bool  assist;
    /* perception */
    bool  vis_ok;            /* frames arriving and the picture is usable */
    float vis_conf;
    bool  blocked, nose_blocked;
    float center_free_m, best_dir;
    bool  img_moving;
    float expansion_per_s;
    bool  tgt_set, tgt_found;
    float tgt_x, tgt_size;
    /* state */
    bool  pos_valid, heading_valid;
    float x, y, heading_deg;
    int   wp_count;
    float wp_x[BRAIN_MAX_WP], wp_y[BRAIN_MAX_WP];
    bool  link_ok, battery_critical, armed;
};

struct BrainMem {
    int   phase;             /* 0 cruise, 1 avoid-turn, 2 back up */
    float phase_t, turn_dir, wander, wander_t, stuck_t, lost_t, last_tgt_x, done_t;
    int   wp_index;
    int   boxed;             /* turn-and-back-up rounds without finding a way */
    uint32_t rng;
};

struct BrainOut {
    float v, w;
    RobotAct act;
    const char *note;        /* short human-readable reason, never null */
    float wp_dist_m;
    bool  finished;          /* autonomous job done: fall back to IDLE */
    bool  relearn_floor;     /* nothing looks like floor any more: learn its colour afresh */
};

void brain_mem_reset(BrainMem &m);
void brain_policy(RobotMode mode, const BrainIn &in, BrainMem &mem, float dt, BrainOut &out);

struct RobotState {
    RobotMode mode;
    RobotAct  act;
    char  note[40];
    DriveState drive;
    bool  link;              /* a phone talked to us recently */
    float link_age_s;
    bool  assist;
    bool  vis_ok;
    float vis_conf, center_free_m, best_dir;
    bool  blocked;
    bool  pos_valid, heading_valid, pos_simulated;
    float x_m, y_m, heading_deg;
    int   wp_count, wp_index;
    float wp_dist_m;
    float wp_x[BRAIN_MAX_WP], wp_y[BRAIN_MAX_WP];
    /* for the face */
    float gaze_x;            /* -1 left .. +1 right in the camera view */
    bool  worried, happy;
    uint32_t say_seq;        /* increments when `say` changes */
    char  say[40];
};

void brain_start(void);
void brain_get(RobotState *out);
void brain_set_mode(RobotMode m);
void brain_manual(float v, float w);      /* joystick, -1..1 */
void brain_link_seen(void);               /* any request from the phone */
void brain_arm(bool on);
void brain_estop(void);
void brain_set_assist(bool on);
void brain_wp_mark(void);                 /* remember the current place */
void brain_wp_clear(void);
uint32_t brain_stack_free(void);
