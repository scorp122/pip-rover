/**
 * nav -- where am I, which way am I facing, how do I get to a point.
 *
 * Pure maths, no hardware: the brain feeds it GPS fixes, gyro yaw and the
 * commanded motion; the self-test feeds it a simulated robot.
 *
 * Position   local metres (x east, y north) around the first good GPS fix.
 * Heading    the gyro gives smooth relative yaw but no north; GPS gives north
 *            only through motion. A small slow robot never reaches the speed
 *            where GPS "course over ground" is trustworthy, so north is taken
 *            from displacement: after a straight run long enough to beat the
 *            GPS error, the bearing start->end corrects the gyro heading.
 * Go-to      turn towards the waypoint, drive when roughly facing it, slow
 *            down on approach, stop inside the arrival radius.
 */
#pragma once
#include <stdbool.h>

float nav_wrap180(float deg);
/* small-area flat-earth conversions */
void  nav_ll_to_local(double lat0, double lon0, double lat, double lon, float *x_east, float *y_north);
float nav_bearing_deg(float dx_east, float dy_north);     /* compass bearing of a displacement */

struct NavPoseEst {
    /* outputs */
    bool  pos_valid;
    float x, y;              /* metres from the origin */
    bool  heading_valid;
    float heading_deg;       /* compass convention, 0 = north, clockwise */
    float heading_err_deg;   /* rough 1-sigma */
    /* internals */
    bool   origin_set;
    double lat0, lon0;
    float  offset_deg;       /* heading = offset - gyro_yaw */
    bool   seg_on;
    float  seg_x, seg_y, seg_yaw0, seg_turn;
};

void nav_pose_reset(NavPoseEst &e);
/* One update. gps_ok: fix with usable accuracy; yaw_deg: integrated gyro yaw
 * (+ = left); driving_straight_fwd: commanded forward with little turn. */
void nav_pose_update(NavPoseEst &e, bool gps_ok, double lat, double lon, float gps_acc_m,
                     float yaw_deg, bool driving_straight_fwd);

struct NavGoto {
    float v, w;              /* -1..1 commands (w + = left) */
    float dist_m, bearing_deg, err_deg;
    bool  arrived;
};
void nav_goto(float x, float y, float heading_deg, float tx, float ty, float cruise, float turn,
              float arrive_radius_m, NavGoto &out);
