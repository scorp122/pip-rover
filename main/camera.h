/**
 * camera -- Pip's eye: DVP camera (OV5640 / OV2640) through esp32-camera.
 *
 * The sensor delivers 320x320 RGB565 frames into PSRAM. A square frame lets
 * the view be turned in 90 degree steps (the module can sit in any
 * orientation on a robot) and still fill the 320x240 screen. Frames are only
 * fetched while somebody asked for them (camera_request), so the camera costs
 * nothing when neither the screen, the perception nor the phone needs it.
 */
#pragma once
#include <stdint.h>

#define CAM_W 320
#define CAM_H 320

struct CamInfo {
    bool     ok;        /* sensor found and delivering frames */
    bool     enabled;
    uint16_t pid;       /* 0x5640 = OV5640, 0x26 = OV2640, ... */
    float    fps;       /* measured capture rate */
    uint32_t frames;
    uint8_t  rot;       /* view rotation in quarter turns, 0..3 */
    bool     mirror;
};

void camera_start(void);            /* spawn the camera task (it does the slow sensor init) */
/* Who needs frames. The sensor is read while at least one user asked for it. */
#define CAM_USER_SCREEN 1u   /* the camera screen on the LCD */
#define CAM_USER_VISION 2u   /* on-board perception (runs inside the camera task) */
#define CAM_USER_STREAM 4u   /* video for the phone */
#define CAM_USER_VISION_UI 8u /* perception shown on the camera screen */
void camera_request(unsigned who, bool on);
void camera_info(CamInfo *out);

/* Newest frame (CAM_W x CAM_H, RGB565 in LCD byte order) or NULL. The frame
 * stays valid until camera_unpin(frame). Several readers may pin at once. */
const uint16_t *camera_pin(void);
void camera_unpin(const uint16_t *frame);

/* Draw rows y0..y1 of the oriented 320x240 view into a 320 px wide frame. */
void camera_blit(const uint16_t *src, uint16_t *frame, int y0, int y1);
/* Upright view at half size (160x120, every second pixel): the cheap source for video. */
void camera_blit_half(const uint16_t *src, uint16_t *dst);

void camera_rotate_view(void);      /* next quarter turn, remembered in NVS */
void camera_toggle_mirror(void);    /* remembered in NVS */
uint32_t camera_stack_free(void);
