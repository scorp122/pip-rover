#include "nav.h"
#include <math.h>
#include <string.h>

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

float nav_wrap180(float d)
{
    while (d > 180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

void nav_ll_to_local(double lat0, double lon0, double lat, double lon, float *x, float *y)
{
    const double R = 6371000.0, D = 0.017453292519943295;
    *y = (float)((lat - lat0) * D * R);
    *x = (float)((lon - lon0) * D * R * cos(lat0 * D));
}

float nav_bearing_deg(float dx, float dy)
{
    float b = atan2f(dx, dy) * 57.29578f;
    return b < 0 ? b + 360.0f : b;
}

void nav_pose_reset(NavPoseEst &e) { memset(&e, 0, sizeof e); e.heading_err_deg = 180.0f; }

void nav_pose_update(NavPoseEst &e, bool gps_ok, double lat, double lon, float acc, float yaw, bool straight)
{
    if (gps_ok) {
        if (!e.origin_set) { e.origin_set = true; e.lat0 = lat; e.lon0 = lon; }
        nav_ll_to_local(e.lat0, e.lon0, lat, lon, &e.x, &e.y);
        e.pos_valid = true;
    } else {
        e.pos_valid = false;
        e.seg_on = false;
    }

    /* heading from a straight run: needs a baseline clearly longer than the GPS error */
    if (e.pos_valid && straight) {
        if (!e.seg_on) {
            e.seg_on = true;
            e.seg_x = e.x;
            e.seg_y = e.y;
            e.seg_yaw0 = yaw;
            e.seg_turn = 0;
        } else {
            const float turned = fabsf(nav_wrap180(yaw - e.seg_yaw0));
            if (turned > e.seg_turn) e.seg_turn = turned;
            const float dx = e.x - e.seg_x, dy = e.y - e.seg_y, d = sqrtf(dx * dx + dy * dy);
            const float need = fmaxf(4.0f, 2.5f * acc);
            if (e.seg_turn > 20.0f) {
                e.seg_on = false; /* not straight after all */
            } else if (d > need) {
                /* bearing of the run = heading in the middle of the run */
                const float mid_yaw = e.seg_yaw0 + 0.5f * nav_wrap180(yaw - e.seg_yaw0);
                const float obs_offset = nav_bearing_deg(dx, dy) + mid_yaw;
                const float sigma = atan2f(acc * 1.4f, d) * 57.29578f + e.seg_turn * 0.5f;
                if (!e.heading_valid) {
                    e.offset_deg = obs_offset;
                    e.heading_err_deg = sigma;
                    e.heading_valid = true;
                } else {
                    /* weight by how much better the new observation is */
                    const float k = clampf(e.heading_err_deg / (e.heading_err_deg + sigma), 0.15f, 0.8f);
                    e.offset_deg += nav_wrap180(obs_offset - e.offset_deg) * k;
                    e.heading_err_deg = fmaxf(4.0f, e.heading_err_deg * (1.0f - k) + sigma * k * 0.5f);
                }
                e.seg_on = false;
            }
        }
    } else {
        e.seg_on = false;
    }
    if (e.heading_valid) {
        e.heading_deg = nav_wrap180(e.offset_deg - yaw);
        if (e.heading_deg < 0) e.heading_deg += 360.0f;
        e.heading_err_deg = fminf(90.0f, e.heading_err_deg + 0.0006f); /* gyro drift, per update */
    }
}

void nav_goto(float x, float y, float heading, float tx, float ty, float cruise, float turn, float radius,
              NavGoto &o)
{
    const float dx = tx - x, dy = ty - y;
    o.dist_m = sqrtf(dx * dx + dy * dy);
    o.bearing_deg = nav_bearing_deg(dx, dy);
    o.err_deg = nav_wrap180(o.bearing_deg - heading); /* + = target is to the right */
    o.arrived = o.dist_m < radius;
    if (o.arrived) {
        o.v = o.w = 0;
        return;
    }
    /* turn towards the target; a right-hand error needs a clockwise (negative) turn */
    o.w = clampf(-o.err_deg / 45.0f, -1.0f, 1.0f) * turn;
    /* drive only when roughly facing it, ease off close to the goal */
    const float facing = clampf(1.0f - fabsf(o.err_deg) / 60.0f, 0.0f, 1.0f);
    const float approach = clampf(o.dist_m / (radius * 2.5f), 0.35f, 1.0f);
    o.v = cruise * facing * facing * approach;
}
