/**
 * pip -- "Pip", the original explorer-bot character.
 *
 * update() turns filtered sensor inputs into moods and spring-driven pose
 * parameters; draw() renders him procedurally with gfx2d at any position,
 * scale and rotation. No bitmaps, no allocation.
 */
#pragma once
#include <stdint.h>

struct Spring {
    float x = 0, v = 0;
    inline void step(float target, float k, float d, float dt)
    {
        v += ((target - x) * k - v * d) * dt;
        x += v * dt;
    }
};

enum PipMood : uint8_t { PIP_IDLE, PIP_HAPPY, PIP_EXCITED, PIP_SURPRISED, PIP_DIZZY, PIP_SLEEPY, PIP_WOBBLY };

struct PipInput {
    bool  imu_ok;
    float lean_deg, pitch_deg, gyro_dps, jolt_g, still_s;
    float walk;        /* 0..1, how briskly the legs should walk (real GPS speed) */
    int   gps_state;   /* GpsState */
    bool  fix_event;   /* fix just acquired */
    bool  lost_event;  /* fix just lost */
    /* robot life: where to look, how it feels about what is ahead */
    bool  gaze_on;     /* look where the robot's attention is instead of following the tilt */
    float gaze_x;      /* -1 left .. +1 right on the screen */
    bool  worry;       /* something is in the way */
    bool  cheer;       /* found what it was looking for */
};

struct PipDraw {
    float x, y;        /* feet position on screen */
    float scale;
    float rot_deg;     /* extra rotation of the whole character */
    bool  use_lean;    /* apply IMU lean + slide (home screen) */
    bool  wave;        /* wave hello with the right hand */
    bool  shadow;
};

class Pip {
public:
    void update(float dt, const PipInput &in);
    void draw(const PipDraw &d) const;
    void say(const char *text, float seconds);
    void recenter();                 /* take the current pitch as "level" */

    PipMood mood = PIP_IDLE;
    const char *speech = nullptr;    /* current speech-bubble text or null */
    float pitch_rel = 0;             /* pitch relative to the learned neutral */
    Spring slide;                    /* horizontal slide in px (at scale 1) */

private:
    void set_mood(PipMood m, float seconds);

    float t = 0, mood_t = 0, speech_t = 0;
    float pitch0 = 0;
    bool  pitch0_init = false;
    float dizzy_acc = 0, shake_cool = 0, idle_t = 0, nag_t = 12;
    float blink_t = 2, blink_ph = 0;
    float gaze_t = 3, gaze_x = 0, gaze_y = 0;
    float breath = 0, walk_amt = 0, walk_ph = 0, hop_t = 0;
    float jump_y = 0, jump_v = 0, sway = 0;
    int   gps_state = 0;
    Spring lean, head_tilt, look_x, look_y, arm_l, arm_r, squash, ant, eye_open, smile;
};
