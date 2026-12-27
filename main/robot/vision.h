/**
 * vision -- lightweight on-device perception from the camera.
 *
 * Every camera frame (320x320 RGB565, 20 fps) is reduced to an 80x60 grid of
 * the upright 320x240 view; all analysis runs on that grid in a few ms:
 *
 *   free space   the floor right in front of the robot is taken as a colour
 *                reference; each image column is followed upwards until it
 *                stops looking like floor. The row where that happens maps to
 *                a ground distance through the camera height and tilt.
 *   image motion block matching against a key frame gives the global image
 *                shift (visual yaw rate), an expansion rate (things growing =
 *                approaching) and a plain "is anything moving" figure.
 *   target       a colour model learned from the middle of the view is
 *                tracked (position and apparent size) for follow-me.
 *   health       too dark / lens covered.
 *
 * The analysis functions are pure (grid in, result out) so the self-test can
 * feed them synthetic scenes. Nothing here recognises objects; see
 * docs/robot/VISION.md for what would need a stronger processor.
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "robot_config.h"

#define VIS_SECTORS 16

struct VisGrid {
    uint8_t r[VIS_H][VIS_W], g[VIS_H][VIS_W], b[VIS_H][VIS_W];
    uint8_t l[VIS_H][VIS_W]; /* luma */
};

struct VisFloor {
    uint8_t free_rows[VIS_W];      /* floor cells counted from the bottom of each column */
    float   free_m[VIS_SECTORS];   /* approximate ground distance to the first obstacle */
    float   center_free_m;
    float   best_dir;              /* -1 left .. +1 right */
    float   conf;                  /* 0..1 */
    bool    blocked;
    bool    nose_blocked;          /* the reference patch itself is not floor */
};

struct VisFlow {
    float dx, dy;        /* global shift, cells per frame (+x right, +y down) */
    float expansion;     /* relative size change per frame, > 0 = approaching */
    float motion;        /* mean absolute luma change, 0..255 */
    int   valid_blocks;
};

struct VisTarget {
    bool  set;
    int   cr, cb, l;     /* colour model */
    bool  found;
    float x, y, size;    /* -1..1, -1..1, share of the view */
    uint8_t rgb[3];
};

struct VisionState {
    bool     active;
    uint32_t frames;
    float    fps, proc_ms;
    float    stage_ms[4];           /* downsample, floor, motion, target */
    uint8_t  mean_luma, contrast;
    bool     dark, blind;
    VisFloor floor;
    float    flow_x, flow_y, visual_yaw_dps, expansion_per_s, motion;
    bool     moving;
    VisTarget target;
};

void vision_init(void);
/* Called by the camera task for every frame; `rot`/`mirror` as in camera.h. */
void vision_process(const uint16_t *frame, int rot, bool mirror);
void vision_idle(void);                 /* camera stopped: mark the state stale */
void vision_get(VisionState *out);
void vision_learn_target(void);         /* take the colour in the middle of the next frame */
void vision_clear_target(void);
int  vision_copy_thumb(uint8_t *rgb, int max_bytes);   /* last grid as RGB888, returns bytes */

/* ---- pure analysis (also used by the self-test) ---- */
void  vis_luma(VisGrid &g);
void  vis_floor_reset(void);
void  vis_floor(const VisGrid &g, VisFloor &out);
void  vis_flow(const uint8_t ref[VIS_H][VIS_W], const uint8_t cur[VIS_H][VIS_W], VisFlow &out);
void  vis_target_learn(const VisGrid &g, VisTarget &t);
void  vis_target_track(const VisGrid &g, VisTarget &t);
float vis_row_to_distance(float row);   /* grid row (0 = top) -> metres on the floor */
