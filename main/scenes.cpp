#include "scenes.h"
#include <math.h>
#include "gfx2d.h"

using namespace g2;

static const float DEG = 0.01745329252f;

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float smooth(float a, float b, float x)
{
    float t = clampf((x - a) / (b - a), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}
static inline float fmodpos(float x, float m)
{
    float r = fmodf(x, m);
    return r < 0 ? r + m : r;
}
static inline float wrap180(float a)
{
    while (a > 180) a -= 360;
    while (a < -180) a += 360;
    return a;
}
static inline uint32_t hash32(uint32_t x)
{
    x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; x ^= x >> 16;
    return x;
}

static void cloud(float x, float y, float s, rgb c, int a)
{
    rbox(x, y + 6 * s, 26 * s, 8 * s, 8 * s, 0, c, c, a);
    circle(x - 10 * s, y, 10 * s, c, a);
    circle(x + 4 * s, y - 5 * s, 13 * s, c, a);
    circle(x + 17 * s, y + 1 * s, 9 * s, c, a);
}

/* ================================================================== */
/* 1. HOME                                                             */
/* ================================================================== */

static void home(const SceneCtx &c)
{
    static float day = 1.0f, scroll = 0.0f;

    /* Day/night follows real solar time (GPS UTC + longitude). With no valid
     * GPS time we simply stay in daylight -- nothing is invented. */
    float target = 1.0f;
    if (c.gps->time_valid && c.gps->has_last) {
        float h = fmodpos(c.gps->hour + c.gps->min / 60.0f + (float)c.gps->lon / 15.0f, 24.0f);
        target = smooth(5.5f, 7.5f, h) * (1.0f - smooth(18.0f, 20.0f, h));
    }
    day += (target - day) * fminf(1.0f, c.dt * 0.6f);
    const float twilight = 1.0f - fabsf(2.0f * day - 1.0f);

    if (c.gps->pos_valid) scroll += fminf(c.gps->speed_mps, 30.0f) * c.dt * 6.0f; /* the world scrolls with real speed */
    const float lean = c.imu->ok ? c.imu->lean_deg : 0.0f;
    const float px = clampf(lean * 0.25f, -10.0f, 10.0f);
    const float py = clampf(c.pip->pitch_rel * 0.15f, -8.0f, 8.0f);

    vgrad(0, 198, mix(0x0B1437, 0x3FA9F5, day), mix(mix(0x3B2A6B, 0xBDEBFF, day), 0xFF9E6B, twilight * 0.6f));

    if (day < 0.6f) {
        float na = 1.0f - day / 0.6f;
        for (uint32_t i = 0; i < 26; i++) {
            uint32_t h = hash32(i + 77);
            float tw = 0.55f + 0.45f * sinf(c.t * (1.5f + (h & 7) * 0.3f) + i);
            circle((h >> 8) % 320 + px * 0.3f, (h >> 18) % 150 + py * 0.3f, 0.9f + (h & 3) * 0.25f, 0xFFFFFF, (int)(255 * na * tw));
        }
    }

    const float sx = 258 + px * 0.5f, sy = 52 + py * 0.5f;
    if (day > 0.5f) {
        glow(sx, sy, 50, 0xFFF1B0, 150);
        circle(sx, sy, 16, 0xFFD54A);
        glow(sx - 4, sy - 5, 9, 0xFFF3B8, 170);
    } else {
        glow(sx, sy, 44, 0xBFD0FF, 100);
        circle(sx, sy, 14, 0xF4F1DE);
        circle(sx - 4, sy - 3, 3.2f, 0xD8D4BC);
        circle(sx + 5, sy + 4, 2.2f, 0xD8D4BC);
        circle(sx + 3, sy - 6, 1.6f, 0xD8D4BC);
    }

    const rgb cc = mix(0x8FA0D8, 0xFFFFFF, day);
    static const float cb[3][3] = {{30, 40, 1.0f}, {150, 76, 0.7f}, {262, 26, 0.6f}};
    for (int i = 0; i < 3; i++) {
        float x = fmodpos(cb[i][0] + c.t * 5.0f * cb[i][2] - scroll * 0.15f, 420.0f) - 50.0f;
        cloud(x + px * 0.6f, cb[i][1] + py * 0.6f, cb[i][2], cc, 255);
    }

    clip(0, 0, W - 1, 197); /* the ground covers everything below */
    const rgb far0 = mix(0x1C2A5E, 0x9BDCC0, day), far1 = mix(0x162150, 0x74C3A0, day);
    for (int i = 0; i < 4; i++) {
        float x = fmodpos(i * 135.0f - scroll * 0.25f, 540.0f) - 110.0f;
        ellipse(x + px * 0.8f, 200, 105, 44 + (i & 1) * 16, 0, far0, far1);
    }
    const rgb near0 = mix(0x152250, 0x6CCB96, day), near1 = mix(0x101A40, 0x4FAE77, day);
    for (int i = 0; i < 4; i++) {
        float x = fmodpos(i * 150.0f + 60.0f - scroll * 0.5f, 600.0f) - 140.0f;
        ellipse(x + px, 212, 100, 32 + (i & 1) * 10, 0, near0, near1);
    }
    unclip();

    vgrad(198, 240, mix(0x12204A, 0x58B880, day), mix(0x0C1838, 0x3A9265, day));
    ellipse(160, 224, 150, 13, 0, mix(0x33437A, 0xF4E3AE, day), mix(0x2A3868, 0xE4CC8C, day));

    for (int i = 0; i < 7; i++) { /* grass tufts and flowers scroll past */
        float x = fmodpos(i * 60.0f + 20.0f - scroll, 420.0f) - 50.0f;
        float y = 206.0f + (float)((i * 37) % 30);
        if (i % 3 == 0) {
            float w = sinf(c.t * 2.0f + i) * 1.5f;
            capsule(x, y, x + w, y - 9, 1.0f, mix(0x1E3A5A, 0x2F8F5B, day));
            circle(x + w, y - 10, 3.6f, (i & 1) ? mix(0x6A5ACD, 0xFF8FA0, day) : mix(0x8A7A3A, 0xFFD54A, day));
            circle(x + w, y - 10, 1.5f, 0xFFF9EC);
        } else {
            rgb g = mix(0x1E3A5A, 0x7EDB8F, day);
            float w = sinf(c.t * 1.7f + i) * 1.2f;
            capsule(x, y, x - 4 + w, y - 7, 1.1f, g);
            capsule(x, y, x + w, y - 9, 1.1f, g);
            capsule(x, y, x + 4 + w, y - 7, 1.1f, g);
        }
    }

    if (day > 0.5f) { /* butterfly */
        float bx = 62 + 40 * sinf(c.t * 0.5f) + 18 * sinf(c.t * 1.3f), by = 128 + 24 * sinf(c.t * 0.8f);
        float f = 1.0f + 3.0f * fabsf(sinf(c.t * 11.0f));
        ellipse(bx - 4, by, 5, f, -28, 0xFF8FA0, 0xFF6B5E);
        ellipse(bx + 4, by, 5, f, 28, 0xFF8FA0, 0xFF6B5E);
        capsule(bx, by - 3, bx, by + 3, 1.0f, 0x2B3A67);
    } else { /* fireflies */
        for (int i = 0; i < 4; i++) {
            float fx = 50 + i * 70 + 20 * sinf(c.t * 0.6f + i * 2.1f), fy = 150 + 22 * sinf(c.t * 0.9f + i);
            int a = (int)(150 * (0.5f + 0.5f * sinf(c.t * 3.0f + i * 1.7f)));
            glow(fx, fy, 9, 0xE8FF8A, a + 40);
            circle(fx, fy, 1.3f, 0xFAFFD0, a + 60);
        }
    }

    PipDraw d = {160, 214, 0.9f, 0, true, false, true};
    c.pip->draw(d);

    if (c.pip->speech) { /* thought dots leading to the LVGL speech bubble */
        circle(236, 101, 2.6f, 0xFFFFFF, 235);
        circle(245, 93, 4.2f, 0xFFFFFF, 235);
    }
}

/* ================================================================== */
/* 2. EXPLORER                                                         */
/* ================================================================== */

static void explorer(const SceneCtx &c)
{
    static float shown = 0.0f;
    static bool ever = false;

    vgrad(0, 240, 0xFCEFCF, 0xF1D7A0);

    /* map doodles */
    tri(96, 128, 110, 104, 124, 128, 0xE6CB92);
    tri(112, 128, 128, 98, 146, 128, 0xDDBF82);
    tri(124, 106, 128, 98, 133, 106, 0xFFF9EC);
    for (int i = 0; i < 9; i++) {
        float x = 12 + i * 15.0f, y = 136 + sinf(i * 0.8f) * 5.0f;
        capsule(x, y, x + 7, y + sinf(i * 0.8f + 0.4f) * 1.5f, 1.2f, 0xD9B978);
    }

    /* compass */
    const float cx = 228, cy = 84, R = 50;
    circle(cx + 2, cy + 5, R + 9, 0x000000, 22);
    circle(cx + 2, cy + 5, R + 6.5f, 0x000000, 30);
    circle(cx, cy, R + 5, 0x2B3A67);
    circle(cx, cy, R, 0xFFF9EC);
    ring(cx, cy, R - 4, 1.4f, 0xE6D6BC);
    for (int i = 0; i < 16; i++) {
        if (i % 4 == 0) continue; /* N/E/S/W letters are LVGL labels */
        float a = i * 22.5f * DEG, r0 = (i & 1) ? R - 9 : R - 12, r1 = R - 6;
        capsule(cx + sinf(a) * r0, cy - cosf(a) * r0, cx + sinf(a) * r1, cy - cosf(a) * r1, 1.0f, 0xB9A27A);
    }
    const bool live = c.gps->course_valid;
    if (live) {
        if (!ever) { shown = c.gps->course_deg; ever = true; }
        shown += wrap180(c.gps->course_deg - shown) * fminf(1.0f, c.dt * 5.0f);
    }
    if (ever) { /* needle only ever shows a real course; dim + restless when stale */
        float a = (shown + (live ? 0.0f : sinf(c.t * 1.6f) * 5.0f)) * DEG;
        float dx = sinf(a), dy = -cosf(a);
        tri(cx + dx * 27, cy + dy * 27, cx - dy * 7, cy + dx * 7, cx + dy * 7, cy - dx * 7, live ? 0xFF6B5E : 0xC9B9A0);
        tri(cx - dx * 22, cy - dy * 22, cx - dy * 7, cy + dx * 7, cx + dy * 7, cy - dx * 7, live ? 0x2B3A67 : 0xD9CCB4);
    }
    circle(cx, cy, 5.5f, 0x2B3A67);
    circle(cx, cy, 2.2f, 0xFFF9EC);

    /* trail map */
    rbox(230, 195, 82, 35, 13, 0, 0xD9B978, 0xC9A66B);
    rbox(230, 195, 80, 33, 12, 0, 0xFFF9EC, 0xF8EBCB);
    if (c.trail_n >= 2) {
        float e0 = 1e9f, e1 = -1e9f, n0 = 1e9f, n1 = -1e9f;
        for (int i = 0; i < c.trail_n; i++) {
            float e = c.trail[i * 2], n = c.trail[i * 2 + 1];
            if (e < e0) e0 = e;
            if (e > e1) e1 = e;
            if (n < n0) n0 = n;
            if (n > n1) n1 = n;
        }
        float we = fmaxf(e1 - e0, 20.0f), wn = fmaxf(n1 - n0, 20.0f);
        float s = fminf(140.0f / we, 34.0f / wn);
        float me = (e0 + e1) * 0.5f, mn = (n0 + n1) * 0.5f;
        clip(152, 163, 308, 208);
        float pxp = 0, pyp = 0;
        for (int i = 0; i < c.trail_n; i++) {
            float x = 230 + (c.trail[i * 2] - me) * s, y = 186 - (c.trail[i * 2 + 1] - mn) * s;
            if (i) capsule(pxp, pyp, x, y, 1.6f, 0xFF6B5E);
            else circle(x, y, 3.2f, 0x2B3A67);
            pxp = x;
            pyp = y;
        }
        float pr = 0.5f + 0.5f * sinf(c.t * 4.0f);
        circle(pxp, pyp, 5.0f + 3.0f * pr, 0xFF6B5E, (int)(110 * (1.0f - pr)), 3);
        circle(pxp, pyp, 3.4f, 0xFF6B5E);
        circle(pxp, pyp, 1.4f, 0xFFFFFF);
        unclip();
    }

    PipDraw d = {56, 231, 0.5f, 0, false, false, true};
    c.pip->draw(d);
}

/* ================================================================== */
/* 3. IMU WORLD                                                        */
/* ================================================================== */

static void imu_world(const SceneCtx &c)
{
    static float sth = 0.0f, soff = 0.0f;
    float th_t = 0.0f, off_t = 0.0f, lean = 0.0f;
    if (c.imu->ok) {
        th_t = c.imu->theta_deg;
        off_t = clampf(150.0f * c.imu->up[2] / fmaxf(c.imu->planar, 0.12f), -150.0f, 150.0f);
        lean = c.imu->lean_deg;
    }
    sth += wrap180(th_t - sth) * fminf(1.0f, c.dt * 14.0f);
    sth = wrap180(sth);
    soff += (off_t - soff) * fminf(1.0f, c.dt * 10.0f);

    const float ux = sinf(sth * DEG), uy = -cosf(sth * DEG); /* world up on screen */
    const float rx = -uy, ry = ux;                           /* world right on screen */
    const float hx = 160 + ux * soff, hy = 126 + uy * soff;  /* a point on the horizon */

    vgrad(0, 240, 0x58BFFF, 0xDDF5FF);
    /* the sun and clouds belong to the world, so they swing with the horizon */
    glow(hx + ux * 92 + rx * 96, hy + uy * 92 + ry * 96, 46, 0xFFF1B0, 150);
    circle(hx + ux * 92 + rx * 96, hy + uy * 92 + ry * 96, 14, 0xFFD54A);
    cloud(hx + ux * 70 - rx * 100, hy + uy * 70 - ry * 100, 0.8f, 0xFFFFFF, 255);
    cloud(hx + ux * 120 + rx * 10 + 20 * sinf(c.t * 0.2f), hy + uy * 120 + ry * 10, 0.55f, 0xFFFFFF, 255);

    halfplane(hx, hy, ux, uy, 0x6FD394);
    halfplane(hx - ux * 26, hy - uy * 26, ux, uy, 0x57BE7F);
    halfplane(hx - ux * 74, hy - uy * 74, ux, uy, 0x43A66B);
    capsule(hx - rx * 420, hy - ry * 420, hx + rx * 420, hy + ry * 420, 1.3f, 0xFFFFFF, 150);

    /* floating island that always stays level with the real world */
    const float ix = 160, iy = 160;
    ellipse(ix - ux * 10, iy - uy * 10, 54, 17, sth, 0x9A7352, 0x74533A);
    ellipse(ix, iy, 62, 11, sth, 0x8FE3A0, 0x5BC47A);
    PipDraw d = {ix + ux * 3, iy + uy * 3, 0.62f, sth, false, false, false};
    c.pip->draw(d);

    /* spirit levels: roll along the bottom, pitch on the right edge */
    rbox(160, 221, 72, 9, 9, 0, 0x14204A, 0x14204A, 150);
    capsule(150, 214, 150, 228, 0.8f, 0xFFFFFF, 120);
    capsule(170, 214, 170, 228, 0.8f, 0xFFFFFF, 120);
    float bxp = 160 - clampf(lean / 45.0f, -1.0f, 1.0f) * 60.0f;
    circle(bxp, 221, 7, fabsf(lean) < 2.0f ? 0x8CFFB0 : 0xFFD54A);
    circle(bxp - 2, 219, 2, 0xFFFFFF, 200);

    rbox(306, 120, 8, 62, 8, 0, 0x14204A, 0x14204A, 150);
    capsule(299, 112, 313, 112, 0.8f, 0xFFFFFF, 120);
    capsule(299, 128, 313, 128, 0.8f, 0xFFFFFF, 120);
    float pr = c.imu->ok ? c.pip->pitch_rel : 0.0f;
    float byp = 120 - clampf(pr / 45.0f, -1.0f, 1.0f) * 52.0f;
    circle(306, byp, 6, fabsf(pr) < 2.0f ? 0x8CFFB0 : 0xFFD54A);
    circle(304, byp - 2, 1.8f, 0xFFFFFF, 200);
}

/* ================================================================== */
/* 4. GPS RADAR                                                        */
/* ================================================================== */

static rgb gnss_colour(uint8_t g)
{
    switch (g) {
    case 0: return 0x5BE0A0;  /* GPS */
    case 2: return 0x6FB7FF;  /* Galileo */
    case 3: return 0xFFD166;  /* BeiDou */
    case 6: return 0xFF8FA0;  /* GLONASS */
    default: return 0xC8A2FF; /* SBAS / QZSS / other */
    }
}

static void radar(const SceneCtx &c)
{
    const GpsData *g = c.gps;
    const bool alive = g->state != GPS_NO_DATA;
    const bool fix = g->pos_valid;
    const float cx = 104, cy = 122, R = 86;

    vgrad(0, 240, 0x0B1437, 0x15214F);
    for (uint32_t i = 0; i < 14; i++) {
        uint32_t h = hash32(i + 5);
        circle((h >> 8) % 320, (h >> 18) % 240, 0.9f, 0xFFFFFF, (int)(120 + 100 * sinf(c.t * 1.3f + i)));
    }

    circle(cx, cy, R + 4, 0x0D1A44);
    ring(cx, cy, R, 2.5f, 0x4DA3FF, alive ? 255 : 90);
    ring(cx, cy, R * 2 / 3, 1.2f, 0x2E86FF, alive ? 150 : 60);
    ring(cx, cy, R / 3, 1.2f, 0x2E86FF, alive ? 150 : 60);
    capsule(cx - R, cy, cx + R, cy, 0.6f, 0x4DA3FF, 70);
    capsule(cx, cy - R, cx, cy + R, 0.6f, 0x4DA3FF, 70);

    float sweep = fmodf(c.t * (fix ? 60.0f : 140.0f), 360.0f);
    if (alive) {
        clip((int)(cx - R), (int)(cy - R), (int)(cx + R), (int)(cy + R));
        for (int i = 0; i < 9; i++) {
            float a0 = (sweep - i * 6.0f) * DEG, a1 = (sweep - (i + 1) * 6.0f - 0.4f) * DEG;
            tri(cx, cy, cx + sinf(a0) * R, cy - cosf(a0) * R, cx + sinf(a1) * R, cy - cosf(a1) * R,
                0x4DE8FF, 95 - i * 10);
        }
        unclip();
    }

    if (g->sat_fresh) { /* real azimuth / elevation / C/N0 from UBX-NAV-SAT */
        for (int i = 0; i < g->sat_n; i++) {
            const GpsSat *s = &g->sats[i];
            if (s->elev < 0 || s->elev > 90) continue;
            float r = R * (90 - s->elev) / 90.0f, a = s->azim * DEG;
            float x = cx + sinf(a) * r, y = cy - cosf(a) * r;
            float lag = fmodpos(sweep - s->azim, 360.0f);       /* degrees since the sweep passed */
            float ping = lag < 90.0f ? 1.0f - lag / 90.0f : 0.0f;
            float sz = 2.0f + s->cno / 14.0f;
            rgb col = gnss_colour(s->gnss);
            if (s->used) {
                glow(x, y, sz + 7 + 3 * ping, col, (int)(110 + 130 * ping));
                circle(x, y, sz, col);
                circle(x, y, sz * 0.4f, 0xFFFFFF, 220);
            } else {
                circle(x, y, sz * 0.8f, col, (int)(90 + 80 * ping));
            }
        }
    }

    if (g->course_valid) { /* direction of travel on the rim */
        float a = g->course_deg * DEG, dx = sinf(a), dy = -cosf(a);
        float bx = cx + dx * (R - 4), by = cy + dy * (R - 4);
        tri(cx + dx * (R + 9), cy + dy * (R + 9), bx - dy * 6, by + dx * 6, bx + dy * 6, by - dx * 6, 0xFF6B5E);
    }

    rgb me = fix ? 0x3DDBB4 : (g->state == GPS_SEARCHING ? 0xFFC93C : (g->state == GPS_LOST ? 0xFF8A3C : 0xFF5A5A));
    if (alive) {
        float p = fmodf(c.t * (fix ? 0.8f : 1.6f), 1.0f);
        ring(cx, cy, 4 + p * 18, 1.6f, me, (int)(220 * (1.0f - p)));
    }
    circle(cx, cy, 4.5f, me);
    circle(cx, cy, 1.8f, 0xFFFFFF);

    /* signal strength bars */
    capsule(206, 227, 311, 227, 0.7f, 0x4DA3FF, 120);
    if (g->sat_fresh) {
        int n = g->sat_n < 14 ? g->sat_n : 14;
        for (int i = 0; i < n; i++) {
            const GpsSat *s = &g->sats[i];
            float h = clampf(s->cno / 50.0f, 0.04f, 1.0f) * 40.0f;
            rbox(209.0f + i * 7.5f, 226 - h * 0.5f, 2.6f, h * 0.5f, 2.0f, 0, gnss_colour(s->gnss), gnss_colour(s->gnss),
                 s->used ? 255 : 100);
        }
    }
}

/* ================================================================== */
/* 5. ABOUT + calibration                                              */
/* ================================================================== */

static void about(const SceneCtx &c)
{
    vgrad(0, 240, 0x2B3A67, 0x18223F);
    circle(276, 56, 78, 0x3DDBB4, 16);
    circle(276, 56, 50, 0x3DDBB4, 16);
    circle(30, 226, 62, 0xFF6B5E, 18);
    PipDraw d = {266, 231, 0.5f, 0, false, true, true};
    c.pip->draw(d);
}

/* ================================================================== */
/* ROBOT: Pip as the face of the rover + what the camera makes of the world */
/* ================================================================== */

/* Fan of free space as the camera sees it: 16 rays, longer = more room. */
static void free_space_fan(float cx, float cy, float R, const VisionState &v, bool live)
{
    const float half = CAM_HFOV_DEG * 0.5f;
    circle(cx, cy, R + 7, 0x0B1437, 150);
    ring(cx, cy, R, 1.2f, 0x4DA3FF, 90);
    ring(cx, cy, R * 0.5f, 1.0f, 0x4DA3FF, 60);
    for (int s = 0; s < VIS_SECTORS; s++) {
        const float a = (-half + (s + 0.5f) * (2 * half / VIS_SECTORS)) * DEG;
        const float d = live ? clampf(v.floor.free_m[s], 0.0f, 1.0f) : 0.0f;
        const float len = 6.0f + d * (R - 6.0f);
        rgb col = d < VIS_STOP_DIST_M ? 0xFF6B5E : (d < VIS_SLOW_DIST_M ? 0xFFD54A : 0x8CFFB0);
        if (!live) col = 0x44557F;
        capsule(cx + sinf(a) * 6, cy - cosf(a) * 6, cx + sinf(a) * len, cy - cosf(a) * len, 2.2f, col);
    }
    if (live) {
        const float a = v.floor.best_dir * half * DEG; /* where the robot would steer */
        tri(cx + sinf(a) * (R + 9), cy - cosf(a) * (R + 9), cx + sinf(a - 0.12f) * (R + 1), cy - cosf(a - 0.12f) * (R + 1),
            cx + sinf(a + 0.12f) * (R + 1), cy - cosf(a + 0.12f) * (R + 1), 0xFFD54A);
        if (v.target.set && v.target.found) {
            const float ta = v.target.x * half * DEG, tr = R * 0.7f;
            circle(cx + sinf(ta) * tr, cy - cosf(ta) * tr, 5.5f, 0x19C3B1);
            circle(cx + sinf(ta) * tr, cy - cosf(ta) * tr, 2.2f, 0xFFFFFF);
        }
    }
    rbox(cx, cy + 3, 8, 6, 4, 0, 0xFFB23E, 0xF08A24); /* the robot itself */
}

static void robot(const SceneCtx &c)
{
    const RobotState &r = *c.robot;
    const bool live = r.vis_ok;
    vgrad(0, 240, r.drive.armed ? 0x2A4A6E : 0x26386A, 0x141E3C);
    /* floor disc under Pip */
    ellipse(226, 219, 78, 12, 0, 0x33457E, 0x2A3A6C);
    /* motion trail of the wheels: a tiny odometer ribbon that scrolls with speed */
    static float scroll = 0;
    scroll += r.drive.speed_mps * c.dt * 220.0f;
    for (int i = 0; i < 6; i++) {
        const float x = 160.0f + fmodpos(i * 28.0f - scroll, 168.0f);
        if (x > 156 && x < 300) capsule(x, 228, x + 9, 228, 1.3f, 0x4DA3FF, 120);
    }
    free_space_fan(80, 148, 62, *c.vis, live);
    PipDraw d = {226, 214, 0.72f, 0, false, false, true};
    c.pip->draw(d);
    if (c.pip->speech) {
        circle(262, 103, 2.4f, 0xFFFFFF, 235);
        circle(270, 95, 3.8f, 0xFFFFFF, 235);
    }
}

/* ================================================================== */
/* PIP'S EYE (camera)                                                  */
/* ================================================================== */

static void eye(const SceneCtx &c)
{
    if (c.cam) {
        int y0, y1;
        band_rows(&y0, &y1);
        camera_blit(c.cam, raw(), y0, y1);
        /* viewfinder corners */
        const rgb w = 0xFFFFFF;
        for (int i = 0; i < 4; i++) {
            const float x = (i & 1) ? 306.0f : 14.0f, y = (i & 2) ? 216.0f : 42.0f;
            const float dx = (i & 1) ? -16.0f : 16.0f, dy = (i & 2) ? -16.0f : 16.0f;
            capsule(x, y, x + dx, y, 1.6f, w, 220);
            capsule(x, y, x, y + dy, 1.6f, w, 220);
        }
        /* what the robot makes of the picture: the edge of the free floor, the
         * way it would steer, the target it follows */
        if (c.vis->active) {
            const VisFloor &f = c.vis->floor;
            const rgb col = f.blocked ? 0xFF6B5E : 0x8CFFB0;
            float px = 0, py = 0;
            for (int x = 0; x < VIS_W; x += 2) {
                const float sx = x * 4.0f + 4.0f, sy = 240.0f - f.free_rows[x] * 4.0f;
                if (x) capsule(px, py, sx, sy, 1.4f, col, 230);
                px = sx;
                py = sy;
            }
            const float ax = 160.0f + f.best_dir * 130.0f;
            tri(ax, 200, ax - 8, 216, ax + 8, 216, 0xFFD54A, 230);
            if (c.vis->target.set && c.vis->target.found) {
                const float tx = 160.0f + c.vis->target.x * 160.0f, ty = 120.0f + c.vis->target.y * 120.0f;
                const float hs = fmaxf(10.0f, sqrtf(c.vis->target.size) * 150.0f);
                capsule(tx - hs, ty - hs, tx + hs, ty - hs, 1.5f, 0x19C3B1);
                capsule(tx + hs, ty - hs, tx + hs, ty + hs, 1.5f, 0x19C3B1);
                capsule(tx + hs, ty + hs, tx - hs, ty + hs, 1.5f, 0x19C3B1);
                capsule(tx - hs, ty + hs, tx - hs, ty - hs, 1.5f, 0x19C3B1);
            }
        }
        /* Pip peeks in from the corner */
        PipDraw d = {40, 262, 0.42f, 8, false, false, false};
        c.pip->draw(d);
    } else {
        vgrad(0, 240, 0x1B2A49, 0x0B1437);
        const bool waking = c.cam_info->ok || c.cam_info->pid != 0;
        /* a sleeping eye: closed lid, or a lens with a question mark feel */
        circle(160, 112, 46, 0x26386A);
        ring(160, 112, 46, 3, waking ? 0x4DA3FF : 0xFF7A7A);
        bezier(132, 112, 160, 132 + 4 * sinf(c.t * 2.0f), 188, 112, 2.6f, 0xFFFFFF);
        PipDraw d = {266, 231, 0.5f, 0, false, false, true};
        c.pip->draw(d);
    }
}

static void calibrate(const SceneCtx &c)
{
    vgrad(0, 240, 0x22ADA5, 0x127B86);
    const float cx = 160, cy = 138;
    ring(cx, cy, 70, 6, 0xFFFFFF, 50);
    int n = (int)(c.cal_prog * 48.0f);
    for (int i = 0; i < n; i++) {
        float a = i * 7.5f * DEG;
        circle(cx + sinf(a) * 70, cy - cosf(a) * 70, 3.0f, 0xFFFFFF);
    }
    if (c.cal_step == 0) { /* lying flat, screen up */
        ellipse(cx, cy + 22, 58, 9, 0, 0x000000, 0x000000, 50);
        rbox(cx, cy + 10, 52, 9, 5, 0, 0x2B3A67, 0x1B2A49);
        rbox(cx, cy + 5, 46, 3.5f, 3, 0, 0x8FE9FF, 0x4DC3F0);
        float b = sinf(c.t * 4.0f) * 3.0f;
        capsule(cx, cy - 8 + b, cx, cy - 30 + b, 2.6f, 0xFFD54A);
        tri(cx, cy - 42 + b, cx - 9, cy - 28 + b, cx + 9, cy - 28 + b, 0xFFD54A);
    } else if (c.cal_step == 1) { /* standing upright */
        ellipse(cx, cy + 40, 50, 6, 0, 0x000000, 0x000000, 50);
        rbox(cx, cy, 50, 38, 8, 0, 0x2B3A67, 0x1B2A49);
        rbox(cx, cy, 43, 31, 5, 0, 0x8FE9FF, 0x4DC3F0);
        circle(cx - 13, cy - 5, 4, 0x1B2A49);
        circle(cx + 13, cy - 5, 4, 0x1B2A49);
        bezier(cx - 10, cy + 8, cx, cy + 18, cx + 10, cy + 8, 2.0f, 0x1B2A49);
    } else if (c.cal_step == 2) { /* done */
        capsule(cx - 26, cy + 2, cx - 8, cy + 20, 6, 0xFFFFFF);
        capsule(cx - 8, cy + 20, cx + 28, cy - 20, 6, 0xFFFFFF);
    } else { /* failed */
        capsule(cx - 20, cy - 20, cx + 20, cy + 20, 6, 0xFFD0C8);
        capsule(cx + 20, cy - 20, cx - 20, cy + 20, 6, 0xFFD0C8);
    }
    PipDraw d = {44, 234, 0.42f, 0, false, c.cal_step == 2, true};
    c.pip->draw(d);
}

/* ================================================================== */

void scene_render(int page, const SceneCtx &c)
{
    switch (page) {
    case PAGE_HOME: home(c); break;
    case PAGE_ROBOT: robot(c); break;
    case PAGE_EXPLORER: explorer(c); break;
    case PAGE_IMU: imu_world(c); break;
    case PAGE_RADAR: radar(c); break;
    case PAGE_CAMERA: eye(c); break;
    case PAGE_ABOUT: about(c); break;
    default: calibrate(c); break;
    }
}

void scene_page_dots(int page)
{
    if (page >= PAGE_USER_COUNT) return;
    const float step = 12.0f, x0 = 160.0f - (PAGE_USER_COUNT - 1) * step * 0.5f;
    rbox(160, 235.5f, PAGE_USER_COUNT * step * 0.5f + 4.0f, 4.5f, 4.5f, 0, 0x0B1437, 0x0B1437, 95);
    for (int i = 0; i < PAGE_USER_COUNT; i++) {
        float x = x0 + i * step;
        if (i == page) capsule(x - 3.5f, 235.5f, x + 3.5f, 235.5f, 2.4f, 0xFFFFFF);
        else circle(x, 235.5f, 1.9f, 0xFFFFFF, 130);
    }
}
