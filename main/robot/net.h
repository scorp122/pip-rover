/**
 * net -- the phone link: the robot is its own Wi-Fi access point and serves a
 * small web app, a JSON/HTTP control API and an MJPEG video stream. No app to
 * install, no internet, no cloud.
 *
 *   http://192.168.4.1/          the web app (main/web/index.html, embedded)
 *   /api/state                   telemetry as JSON (poll ~4 Hz)
 *   /api/drive?v=&w=             joystick, -1..1 (send ~10 Hz while driving)
 *   /api/mode?m=0..4             idle / manual / explore / follow / waypoints
 *   /api/arm?on=0|1              enable the motors
 *   /api/stop                    emergency stop
 *   /api/set?assist=&speed=      obstacle assist, speed limit 0.1..1
 *   /api/target?learn=1|clear=1  colour target for follow-me
 *   /api/wp?mark=1|clear=1       remember this place / forget all places
 *   /snap.jpg                    one JPEG of the camera view
 *   http://192.168.4.1:81/stream MJPEG video
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>

struct NetInfo {
    bool started;
    char ssid[20];
    char ip[16];
    int  clients;          /* phones joined to the access point */
    int  rssi;             /* how strongly the robot hears the phone, dBm (0 = unknown) */
    bool streaming;
    float stream_fps;
    float blit_ms, jpeg_ms;  /* cost of one video picture: upright copy, JPEG encoding */
    uint32_t requests;
};

void net_start(void);
void net_get(NetInfo *out);
/* Build the telemetry JSON (also used by the self-test). Returns the length. */
int  net_state_json(char *buf, int size);
