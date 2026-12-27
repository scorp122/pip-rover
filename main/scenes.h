/**
 * scenes -- the procedural "stage" behind the LVGL widgets, one per screen.
 */
#pragma once
#include "brain.h"
#include "camera.h"
#include "gps.h"
#include "imu.h"
#include "net.h"
#include "pip.h"
#include "vision.h"

enum Page { PAGE_HOME, PAGE_ROBOT, PAGE_EXPLORER, PAGE_IMU, PAGE_RADAR, PAGE_CAMERA, PAGE_ABOUT, PAGE_CAL, PAGE_COUNT };
#define PAGE_USER_COUNT 7 /* pages reachable with the button */

struct SceneCtx {
    float t, dt;
    const ImuData *imu;
    const GpsData *gps;
    Pip *pip;
    const float *trail; /* east,north pairs in metres */
    int trail_n;
    int cal_step;       /* 0 lay flat, 1 stand up, 2 done, 3 failed */
    float cal_prog;     /* 0..1 hold-still progress */
    const uint16_t *cam; /* pinned camera frame (CAM_W x CAM_H) or null */
    const CamInfo *cam_info;
    const RobotState *robot;
    const VisionState *vis;
};

void scene_render(int page, const SceneCtx &c);
void scene_page_dots(int page);
