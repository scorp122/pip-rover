#include "pip.h"
#include <math.h>
#include "gfx2d.h"
#include "gps.h"

using g2::rgb;

static const float DEG = 0.01745329252f;
static const float PI_F = 3.14159265f;

/* palette */
static const rgb C_WHITE = 0xFFFFFF, C_CREAM = 0xFFF9EC, C_CREAM_D = 0xE6D6BC, C_CORAL = 0xFF6B5E,
                 C_CORAL_D = 0xD94F45, C_ORANGE = 0xFFB23E, C_ORANGE_D = 0xF08A24, C_ARM = 0xEE8E2A,
                 C_NAVY = 0x26386A, C_NAVY_D = 0x141E3C, C_LEG = 0x2B3A67, C_TEAL = 0x19C3B1,
                 C_PUPIL = 0x0E1630, C_PINK = 0xFF8FA0, C_YELLOW = 0xFFD54A, C_METAL = 0x8A94A6;

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float wrap180(float a)
{
    while (a > 180) a -= 360;
    while (a < -180) a += 360;
    return a;
}

static uint32_t s_rng = 0x9E3779B9u;
static float frand(void) /* 0..1 */
{
    s_rng ^= s_rng << 13;
    s_rng ^= s_rng >> 17;
    s_rng ^= s_rng << 5;
    return (float)(s_rng & 0xFFFFFF) / 16777216.0f;
}

/* ------------------------------------------------------------------ */
/* behaviour                                                           */
/* ------------------------------------------------------------------ */

void Pip::set_mood(PipMood m, float seconds)
{
    mood = m;
    mood_t = seconds;
}

void Pip::say(const char *text, float seconds)
{
    speech = text;
    speech_t = seconds;
}

void Pip::recenter() { pitch0_init = false; }

void Pip::update(float dt, const PipInput &in)
{
    t += dt;
    gps_state = in.gps_state;
    const float lean_in = in.imu_ok ? in.lean_deg : 0.0f;

    /* learn what "level" pitch is for the way the device is being held */
    if (in.imu_ok) {
        if (!pitch0_init) { pitch0 = in.pitch_deg; pitch0_init = true; }
        float dp = wrap180(in.pitch_deg - pitch0);
        if (in.still_s > 0.5f) pitch0 = wrap180(pitch0 + dp * fminf(1.0f, dt / 6.0f));
        pitch_rel = wrap180(in.pitch_deg - pitch0);
    } else {
        pitch_rel = 0;
    }

    /* ---- mood triggers ---- */
    if (mood_t > 0) mood_t -= dt;
    if (shake_cool > 0) shake_cool -= dt;
    if (speech_t > 0) { speech_t -= dt; if (speech_t <= 0) speech = nullptr; }

    if (in.imu_ok) {
        if (in.gyro_dps > 230.0f) dizzy_acc += dt; else dizzy_acc = fmaxf(0.0f, dizzy_acc - dt * 0.8f);
        if (dizzy_acc > 1.0f) {
            if (mood != PIP_DIZZY) say("So dizzy...", 3.0f);
            set_mood(PIP_DIZZY, 3.2f);
            dizzy_acc = 0.6f;
        } else if (in.jolt_g > 0.8f && mood != PIP_DIZZY && shake_cool <= 0) {
            set_mood(PIP_SURPRISED, 1.3f);
            say("Whoa!", 1.4f);
            if (jump_y >= 0) jump_v = -190.0f;
            shake_cool = 0.7f;
        }
    }
    if (in.fix_event) { set_mood(PIP_EXCITED, 3.2f); say("GPS fix! Let's explore!", 3.6f); }
    if (in.lost_event) { set_mood(PIP_SURPRISED, 1.2f); say("Uh-oh, I lost the sky...", 3.2f); }

    bool moving = !in.imu_ok || in.still_s < 0.3f || in.walk > 0.05f;
    idle_t = moving ? 0.0f : idle_t + dt;
    if (mood == PIP_SLEEPY && in.imu_ok && in.still_s < 0.1f && in.gyro_dps > 12.0f) {
        set_mood(PIP_SURPRISED, 0.8f);
        say("Oh! Hi again!", 2.0f);
    } else if (mood == PIP_IDLE && in.imu_ok && idle_t > 50.0f) {
        set_mood(PIP_SLEEPY, 1e9f);
        say("zzz...", 3.0f);
    }
    if (mood == PIP_IDLE && (fabsf(lean_in) > 33.0f || in.worry)) set_mood(PIP_WOBBLY, 1e9f);
    if (mood == PIP_WOBBLY && fabsf(lean_in) < 25.0f && !in.worry) set_mood(PIP_IDLE, 0);
    if (mood == PIP_IDLE && in.cheer) set_mood(PIP_HAPPY, 1.2f);
    if (mood_t <= 0 && mood != PIP_IDLE) {
        if (mood == PIP_EXCITED) set_mood(PIP_HAPPY, 2.5f);
        else set_mood(PIP_IDLE, 0);
    }

    /* occasional status chatter, only when calm */
    if (mood == PIP_IDLE && !speech) {
        nag_t -= dt;
        if (nag_t <= 0) {
            nag_t = 24.0f + frand() * 14.0f;
            if (!in.imu_ok) say("I can't feel any motion!", 3.0f);
            else if (in.gps_state == GPS_NO_DATA) say("I can't hear my GPS...", 3.0f);
            else if (in.gps_state == GPS_SEARCHING) say("Looking for satellites...", 3.0f);
        }
    }

    /* ---- pose targets ---- */
    float lean_t = clampf(lean_in * 0.55f, -24.0f, 24.0f);
    float slide_t = clampf(lean_in * 1.3f, -38.0f, 38.0f);
    float head_t = -lean_t * 0.5f + sinf(t * 0.7f) * 2.0f;
    float lx_t = clampf(lean_in / 18.0f, -1.0f, 1.0f);
    float ly_t = clampf(-pitch_rel / 22.0f, -1.0f, 1.0f);
    float tilt = clampf(fabsf(lean_in) / 30.0f, 0.0f, 1.0f);
    float al_t = 0.28f + tilt * (lean_in > 0 ? 1.5f : 0.5f);
    float ar_t = 0.28f + tilt * (lean_in > 0 ? 0.5f : 1.5f);
    float eye_t = 1.0f, smile_t = 0.55f;
    sway = 0;

    /* idle: look around when nothing is happening */
    gaze_t -= dt;
    if (gaze_t <= 0) {
        if (gaze_x != 0 || gaze_y != 0) { gaze_x = gaze_y = 0; gaze_t = 2.0f + frand() * 3.0f; }
        else { gaze_x = frand() * 2.0f - 1.0f; gaze_y = frand() * 1.1f - 0.6f; gaze_t = 0.7f + frand() * 1.2f; }
    }
    if (in.gaze_on) lx_t = clampf(in.gaze_x, -1.0f, 1.0f);
    else if (idle_t > 2.5f && mood == PIP_IDLE) { lx_t += gaze_x; ly_t += gaze_y; }

    switch (mood) {
    case PIP_HAPPY: smile_t = 1.0f; break;
    case PIP_EXCITED:
        smile_t = 1.0f;
        al_t = 1.95f + sinf(t * 14.0f) * 0.3f;
        ar_t = 1.95f - sinf(t * 14.0f) * 0.3f;
        hop_t -= dt;
        if (jump_y >= 0 && hop_t <= 0) { jump_v = -235.0f; hop_t = 0.15f; }
        break;
    case PIP_SURPRISED: eye_t = 1.15f; al_t = ar_t = 2.0f; break;
    case PIP_DIZZY:
        sway = sinf(t * 4.2f) * 9.0f;
        head_t = sinf(t * 5.0f + 1.0f) * 12.0f;
        al_t = 1.0f + sinf(t * 6.0f) * 0.5f;
        ar_t = 1.0f - sinf(t * 6.0f) * 0.5f;
        break;
    case PIP_SLEEPY:
        eye_t = 0.2f;
        smile_t = 0.2f;
        head_t = 9.0f + sinf(t * 1.1f) * 3.0f;
        al_t = ar_t = 0.12f;
        lx_t = 0; ly_t = 0.5f;
        break;
    case PIP_WOBBLY: smile_t = -0.6f; eye_t = 1.08f; break;
    default: break;
    }

    /* blinking */
    blink_t -= dt;
    if (blink_t <= 0) { blink_ph = 0.16f; blink_t = (frand() < 0.2f) ? 0.3f : 2.0f + frand() * 4.0f; }
    if (blink_ph > 0) blink_ph -= dt;

    /* springs: slightly under-damped so everything overshoots a little */
    lean.step(lean_t, 90.0f, 11.0f, dt);
    slide.step(slide_t, 60.0f, 10.0f, dt);
    head_tilt.step(head_t, 110.0f, 12.0f, dt);
    look_x.step(clampf(lx_t, -1.2f, 1.2f), 160.0f, 20.0f, dt);
    look_y.step(clampf(ly_t, -1.2f, 1.2f), 160.0f, 20.0f, dt);
    arm_l.step(al_t, 140.0f, 13.0f, dt);
    arm_r.step(ar_t, 140.0f, 13.0f, dt);
    eye_open.step(eye_t, 260.0f, 26.0f, dt);
    smile.step(smile_t, 120.0f, 16.0f, dt);
    squash.step(0.0f, 320.0f, 16.0f, dt);
    ant.step(clampf(lean.x * 0.5f - slide.v * 0.12f - lean.v * 0.15f + sway * 1.5f, -50.0f, 50.0f), 70.0f, 4.5f, dt);

    /* jump physics */
    if (jump_y < 0 || jump_v < 0) {
        jump_v += 900.0f * dt;
        jump_y += jump_v * dt;
        if (jump_y >= 0) { jump_y = 0; jump_v = 0; squash.v += 10.0f; } /* landing squash */
    }

    breath += dt * (mood == PIP_SLEEPY ? 1.2f : 2.3f);
    walk_amt += (clampf(in.walk, 0, 1) - walk_amt) * fminf(1.0f, dt * 4.0f);
    walk_ph += dt * (5.0f + 7.0f * walk_amt);
}

/* ------------------------------------------------------------------ */
/* drawing                                                             */
/* ------------------------------------------------------------------ */

struct Xf {
    float ox, oy, c, s, k, deg;
    inline void pt(float x, float y, float &X, float &Y) const
    {
        X = ox + k * (x * c - y * s);
        Y = oy + k * (x * s + y * c);
    }
    Xf child(float px, float py, float rot) const
    {
        Xf n;
        pt(px, py, n.ox, n.oy);
        n.deg = deg + rot;
        n.c = cosf(n.deg * DEG);
        n.s = sinf(n.deg * DEG);
        n.k = k;
        return n;
    }
};

static void xcircle(const Xf &T, float x, float y, float r, rgb c, int a = 255, float f = 1.0f)
{
    float X, Y;
    T.pt(x, y, X, Y);
    g2::circle(X, Y, r * T.k, c, a, f);
}
static void xglow(const Xf &T, float x, float y, float r, rgb c, int a)
{
    float X, Y;
    T.pt(x, y, X, Y);
    g2::glow(X, Y, r * T.k, c, a);
}
static void xrbox(const Xf &T, float x, float y, float hw, float hh, float rad, rgb c0, rgb c1, int a = 255)
{
    float X, Y;
    T.pt(x, y, X, Y);
    g2::rbox(X, Y, hw * T.k, hh * T.k, rad * T.k, T.deg, c0, c1, a);
}
static void xell(const Xf &T, float x, float y, float rx, float ry, float rot, rgb c0, rgb c1, int a = 255, float f = 1.0f)
{
    float X, Y;
    T.pt(x, y, X, Y);
    g2::ellipse(X, Y, rx * T.k, ry * T.k, T.deg + rot, c0, c1, a, f);
}
static void xcap(const Xf &T, float x0, float y0, float x1, float y1, float r, rgb c, int a = 255)
{
    float X0, Y0, X1, Y1;
    T.pt(x0, y0, X0, Y0);
    T.pt(x1, y1, X1, Y1);
    g2::capsule(X0, Y0, X1, Y1, fmaxf(0.6f, r * T.k), c, a);
}
static void xbez(const Xf &T, float x0, float y0, float cx, float cy, float x1, float y1, float r, rgb c)
{
    float X0, Y0, CX, CY, X1, Y1;
    T.pt(x0, y0, X0, Y0);
    T.pt(cx, cy, CX, CY);
    T.pt(x1, y1, X1, Y1);
    g2::bezier(X0, Y0, CX, CY, X1, Y1, fmaxf(0.7f, r * T.k), c);
}
static void xstar(const Xf &T, float x, float y, float size, rgb c, int a = 255)
{
    xcap(T, x - size, y, x + size, y, size * 0.28f, c, a);
    xcap(T, x, y - size, x, y + size, size * 0.28f, c, a);
    xcircle(T, x, y, size * 0.45f, c, a);
}

static rgb beacon_colour(int st)
{
    switch (st) {
    case GPS_FIX_3D: return 0x3DDBB4;
    case GPS_FIX_2D: return 0x9BE15D;
    case GPS_SEARCHING: return 0xFFC93C;
    case GPS_LOST: return 0xFF8A3C;
    default: return 0xFF5A5A;
    }
}

void Pip::draw(const PipDraw &d) const
{
    const float k = d.scale;
    const float gx = d.x + (d.use_lean ? slide.x * k : 0.0f), gy = d.y;

    Xf root;
    root.ox = gx;
    root.oy = gy;
    root.deg = d.rot_deg;
    root.c = cosf(root.deg * DEG);
    root.s = sinf(root.deg * DEG);
    root.k = k;

    if (d.shadow) {
        float sh = 1.0f - clampf(-jump_y / 70.0f, 0.0f, 0.55f);
        float X, Y;
        root.pt(0, 3, X, Y);
        g2::ellipse(X, Y, 48 * k * sh, 7.5f * k * sh, root.deg, 0x000000, 0x000000, 38);
        g2::ellipse(X, Y, 37 * k * sh, 5.0f * k * sh, root.deg, 0x000000, 0x000000, 44);
    }

    const Xf B = root.child(0, jump_y, (d.use_lean ? lean.x : 0.0f) + sway);
    const float br = sinf(breath);
    const float sy = 1.0f + 0.025f * br - 0.22f * squash.x;
    const float sx = 1.0f - 0.012f * br + 0.16f * squash.x;
    const float bob = walk_amt * fabsf(sinf(walk_ph)) * 3.0f;
    const float by = -48.0f * sy - bob; /* body centre */
    const rgb beacon = beacon_colour(gps_state);
    const float pulse = 0.5f + 0.5f * sinf(t * (gps_state == GPS_SEARCHING ? 7.0f : 2.5f));

    /* legs + boots: the boots stay flat on the ground while the body leans,
     * so the legs stretch from the (leaning) hips to the planted feet */
    const Xf J = root.child(0, jump_y, 0.0f);
    for (int side = -1; side <= 1; side += 2) {
        float lift = walk_amt * fmaxf(0.0f, sinf(walk_ph + (side > 0 ? 0.0f : PI_F))) * 8.0f;
        float hx, hy, fx, fy;
        B.pt(side * 13.0f, by + 20.0f, hx, hy);
        J.pt(side * 15.0f, -9.0f - lift, fx, fy);
        g2::capsule(hx, hy, fx, fy, 6.0f * k, C_LEG);
        xrbox(J, side * 17.0f, -6.5f - lift, 12.0f, 6.5f, 6.0f, C_CORAL, C_CORAL_D);
    }

    /* arms (behind the body) */
    for (int side = -1; side <= 1; side += 2) {
        float ang = side < 0 ? arm_l.x : arm_r.x;
        ang += walk_amt * sinf(walk_ph + (side > 0 ? PI_F : 0.0f)) * 0.45f;
        if (d.wave && side > 0) ang = 1.9f + 0.35f * sinf(t * 7.0f);
        float ax = side * 32.0f * sx, ay = by - 13.0f;
        float hx = ax + side * sinf(ang) * 30.0f, hy = ay + cosf(ang) * 30.0f;
        xcap(B, ax, ay, hx, hy, 6.5f, C_ARM);
        xcircle(B, hx, hy, 8.0f, C_CREAM);
    }

    /* body, belly panel, status badge */
    xrbox(B, 0, by, 33.0f * sx, 27.0f * sy, 20.0f, C_ORANGE, C_ORANGE_D);
    xrbox(B, 0, by + 4.0f, 15.0f, 10.0f, 5.0f, C_CREAM, C_CREAM_D);
    xglow(B, 0, by + 4.0f, 12.5f, beacon, (int)(90 + 110 * pulse));
    xcircle(B, 0, by + 4.0f, 4.5f, beacon);

    /* scarf */
    const float ny = by - 27.0f * sy + 4.0f;
    float sa = 0.5f + ant.x * 0.02f;
    xcap(B, 15.0f, ny + 2.0f, 15.0f + sinf(sa) * 17.0f, ny + 2.0f + cosf(sa) * 17.0f, 4.5f, C_CORAL_D);
    xrbox(B, 0, ny, 23.0f, 6.5f, 6.5f, C_CORAL, C_CORAL_D);

    /* ---- head ---- */
    const Xf Hd = B.child(0, ny - 2.0f - 1.5f * sinf(breath - 0.7f), head_tilt.x);

    /* antenna with GPS beacon */
    float ar = ant.x * DEG;
    float tx = sinf(ar) * 26.0f, ty = -84.0f - cosf(ar) * 26.0f;
    xcap(Hd, 0, -84.0f, tx, ty, 2.2f, C_METAL);
    xglow(Hd, tx, ty, 19.0f, beacon, (int)(80 + 120 * pulse));
    xcircle(Hd, tx, ty, 6.5f, beacon);
    xcircle(Hd, tx - 2.0f, ty - 2.0f, 2.0f, C_WHITE, 170);

    /* ears, shell, glass */
    for (int side = -1; side <= 1; side += 2) {
        xcircle(Hd, side * 61.0f, -42.0f, 12.0f, C_CORAL);
        xcircle(Hd, side * 64.0f, -42.0f, 6.0f, 0xFFD0C8);
    }
    xrbox(Hd, 0, -44.0f, 60.0f, 44.0f, 34.0f, C_CREAM, C_CREAM_D);
    xell(Hd, -20.0f, -79.0f, 24.0f, 5.0f, -6.0f, C_WHITE, C_WHITE, 130, 3.0f);
    xrbox(Hd, 0, -40.0f, 49.0f, 31.0f, 24.0f, C_NAVY, C_NAVY_D);
    xcap(Hd, -39.0f, -56.0f, -31.0f, -63.0f, 2.0f, C_WHITE, 55);

    /* ---- face ---- */
    const float lx = look_x.x, ly = look_y.x;
    float blink = 1.0f;
    if (blink_ph > 0) blink = fabsf(blink_ph - 0.08f) / 0.08f; /* 1 -> 0 -> 1 */
    const float open = clampf(eye_open.x * blink, 0.08f, 1.25f);
    const float ey = -42.0f + ly * 2.0f;

    for (int side = -1; side <= 1; side += 2) {
        float cx = side * 21.0f + lx * 3.0f;
        if (mood == PIP_EXCITED) { /* happy closed eyes */
            xbez(Hd, cx - 11.0f, ey + 5.0f, cx, ey - 13.0f, cx + 11.0f, ey + 5.0f, 2.6f, C_WHITE);
        } else if (mood == PIP_DIZZY) { /* spirals */
            float px = cx, py = ey;
            for (int i = 1; i < 13; i++) {
                float a = t * 7.0f * side + i * 0.85f, r = 1.0f + i * 1.0f;
                float qx = cx + cosf(a) * r, qy = ey + sinf(a) * r;
                xcap(Hd, px, py, qx, qy, 1.5f, C_WHITE);
                px = qx;
                py = qy;
            }
        } else {
            float R = 14.0f * (mood == PIP_SURPRISED ? 1.1f : 1.0f);
            float ry = fmaxf(1.7f, R * fminf(open, 1.0f));
            xell(Hd, cx, ey, R, ry, 0, C_WHITE, 0xDCEBFF);
            if (open > 0.45f) {
                float ir = fminf(mood == PIP_SURPRISED ? 7.0f : 9.5f, ry - 1.5f);
                float px = cx + lx * 4.2f, py = ey + ly * 3.5f;
                xcircle(Hd, px, py, ir, C_TEAL);
                xcircle(Hd, px, py, ir * 0.58f, C_PUPIL);
                xcircle(Hd, px - ir * 0.32f, py - ir * 0.36f, ir * 0.27f, C_WHITE);
                xcircle(Hd, px + ir * 0.3f, py + ir * 0.32f, ir * 0.13f, C_WHITE, 200);
            }
        }
        xell(Hd, side * 37.0f, -24.0f, 7.0f, 4.0f, 0, C_PINK, C_PINK, 150, 2.5f);
    }

    /* mouth */
    const float mx = lx * 2.0f, my = -21.0f;
    if (mood == PIP_SURPRISED) {
        xell(Hd, mx, my + 1.0f, 5.0f, 6.5f, 0, 0xFF7A6B, C_CORAL_D);
    } else if (mood == PIP_DIZZY) {
        float px = mx - 10.0f, py = my;
        for (int i = 1; i <= 5; i++) {
            float qx = mx - 10.0f + i * 4.0f, qy = my + sinf(i * 1.7f + t * 9.0f) * 2.4f;
            xcap(Hd, px, py, qx, qy, 1.6f, C_WHITE);
            px = qx;
            py = qy;
        }
    } else if (mood == PIP_EXCITED) {
        xrbox(Hd, mx, my + 2.0f, 9.0f, 5.5f, 5.0f, 0xFF7A6B, C_CORAL_D);
        xcap(Hd, mx - 7.0f, my - 2.5f, mx + 7.0f, my - 2.5f, 1.7f, C_WHITE);
    } else if (mood == PIP_SLEEPY) {
        xcircle(Hd, mx, my + 1.0f, 2.8f + 0.6f * br, C_CORAL);
    } else {
        float s = smile.x;
        xbez(Hd, mx - 9.0f, my - s * 2.0f, mx, my + s * 9.0f, mx + 9.0f, my - s * 2.0f, 1.8f, C_WHITE);
    }

    /* ---- mood effects ---- */
    if (mood == PIP_DIZZY) {
        for (int i = 0; i < 3; i++) {
            float a = t * 3.2f + i * 2.094f;
            xstar(Hd, cosf(a) * 42.0f, -100.0f + sinf(a) * 9.0f, 5.0f, C_YELLOW);
        }
    } else if (mood == PIP_EXCITED) {
        for (int i = 0; i < 6; i++) {
            float a = t * 0.8f + i * 1.047f, r = 84.0f + 8.0f * sinf(t * 6.0f + i);
            xstar(B, cosf(a) * r, by - 62.0f + sinf(a) * r * 0.8f, 3.5f + 2.0f * sinf(t * 9.0f + i * 2.0f), (i & 1) ? C_YELLOW : C_WHITE);
        }
    } else if (mood == PIP_SLEEPY) {
        for (int i = 0; i < 3; i++) {
            float p = t * 0.3f + i * 0.333f;
            p -= floorf(p);
            float zx = 50.0f + p * 26.0f, zy = -86.0f - p * 44.0f, z = 3.0f + p * 4.0f;
            int a = (int)(255 * (1.0f - p));
            xcap(Hd, zx - z, zy - z, zx + z, zy - z, 1.3f, C_WHITE, a);
            xcap(Hd, zx + z, zy - z, zx - z, zy + z, 1.3f, C_WHITE, a);
            xcap(Hd, zx - z, zy + z, zx + z, zy + z, 1.3f, C_WHITE, a);
        }
    } else if (mood == PIP_SURPRISED) {
        xcap(Hd, 66.0f, -102.0f, 62.0f, -88.0f, 2.8f, C_YELLOW);
        xcircle(Hd, 60.0f, -80.0f, 3.0f, C_YELLOW);
    } else if (mood == PIP_WOBBLY) {
        float p = t * 1.3f;
        p -= floorf(p);
        xcircle(Hd, 60.0f, -74.0f + p * 14.0f, 3.6f, 0x8FD8FF, (int)(255 * (1.0f - p)));
    }
}
