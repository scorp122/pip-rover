#include "vision.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "camera.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "vision";

static inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* brightness-normalised colour: survives shadows much better than raw RGB */
static inline void chroma(int r, int g, int b, int &L, int &cr, int &cb)
{
    L = (r * 77 + g * 150 + b * 29) >> 8;
    const int d = L + 24;
    cr = clampi(((r - g) * 96) / d, -127, 127);
    cb = clampi(((b - g) * 96) / d, -127, 127);
}

/* ================================================================== */
/* geometry                                                            */
/* ================================================================== */

float vis_row_to_distance(float row)
{
    const float view_y = row * (240.0f / VIS_H);
    const float depression = CAM_PITCH_DOWN_DEG + (view_y - 120.0f) / 240.0f * CAM_VFOV_DEG;
    if (depression < 1.5f) return 3.0f; /* at or above the horizon */
    const float d = CAM_HEIGHT_M / tanf(depression * 0.01745329f);
    return d > 3.0f ? 3.0f : d;
}

static int horizon_row(void)
{
    /* first grid row (from the top) that can show floor at all */
    for (int y = 0; y < VIS_H; y++)
        if (vis_row_to_distance((float)y) < 2.9f) return y;
    return VIS_H - 1;
}

/* ================================================================== */
/* free space                                                          */
/* ================================================================== */

static bool s_model_ok = false;
static float s_mL, s_mcr, s_mcb;

void vis_floor_reset(void) { s_model_ok = false; }

void vis_luma(VisGrid &g)
{
    for (int y = 0; y < VIS_H; y++)
        for (int x = 0; x < VIS_W; x++)
            g.l[y][x] = (uint8_t)((g.r[y][x] * 77 + g.g[y][x] * 150 + g.b[y][x] * 29) >> 8);
}

void vis_floor(const VisGrid &g, VisFloor &o)
{
    /* 1. the patch just in front of the robot is assumed to be floor */
    const int py0 = VIS_H - 11, py1 = VIS_H - 2, px0 = VIS_W * 3 / 8, px1 = VIS_W * 5 / 8;
    long sL = 0, scr = 0, scb = 0;
    int n = 0;
    for (int y = py0; y <= py1; y++)
        for (int x = px0; x < px1; x++) {
            int L, cr, cb;
            chroma(g.r[y][x], g.g[y][x], g.b[y][x], L, cr, cb);
            sL += L; scr += cr; scb += cb;
            n++;
        }
    const float pL = (float)sL / n, pcr = (float)scr / n, pcb = (float)scb / n;
    float dev = 0, devL = 0;
    for (int y = py0; y <= py1; y++)
        for (int x = px0; x < px1; x++) {
            int L, cr, cb;
            chroma(g.r[y][x], g.g[y][x], g.b[y][x], L, cr, cb);
            dev += fabsf(cr - pcr) + fabsf(cb - pcb);
            devL += fabsf(L - pL);
        }
    dev /= (2.0f * n);
    devL /= n;

    /* 2. long-term floor colour: if the patch suddenly looks different, something
     *    is standing right at the nose and the patch must not be trusted */
    if (!s_model_ok) { s_mL = pL; s_mcr = pcr; s_mcb = pcb; s_model_ok = true; }
    const float jump = fabsf(pcr - s_mcr) + fabsf(pcb - s_mcb) + fabsf(pL - s_mL) * 0.15f;
    o.nose_blocked = jump > 34.0f || dev > 20.0f;
    if (!o.nose_blocked) {
        s_mL += (pL - s_mL) * 0.06f;
        s_mcr += (pcr - s_mcr) * 0.06f;
        s_mcb += (pcb - s_mcb) * 0.06f;
    }
    const float mL = o.nose_blocked ? s_mL : pL, mcr = o.nose_blocked ? s_mcr : pcr, mcb = o.nose_blocked ? s_mcb : pcb;
    const float tc = clampf(3.0f * dev + 9.0f, 12.0f, 28.0f);
    const float Llo = mL * 0.40f - 10.0f, Lhi = mL * 1.60f + 30.0f + 2.0f * devL;

    /* 3. follow every column up from the bottom until it stops being floor */
    const int top = horizon_row();
    uint8_t raw[VIS_W];
    int bottom_floor = 0;
    for (int x = 0; x < VIS_W; x++) {
        int count = 0, miss = 0;
        for (int y = VIS_H - 1; y >= top; y--) {
            int L, cr, cb;
            chroma(g.r[y][x], g.g[y][x], g.b[y][x], L, cr, cb);
            const bool fl = fabsf(cr - mcr) < tc && fabsf(cb - mcb) < tc && L > Llo && L < Lhi;
            if (fl) {
                count = VIS_H - y;
                miss = 0;
                if (y >= VIS_H - 4) bottom_floor++;
            } else if (++miss >= 2) {
                break;
            }
        }
        raw[x] = (uint8_t)count;
    }
    for (int x = 0; x < VIS_W; x++) { /* median of three: single noisy columns do not count */
        const int a = raw[x > 0 ? x - 1 : x], b = raw[x], c = raw[x < VIS_W - 1 ? x + 1 : x];
        const int lo = a < b ? a : b, hi = a < b ? b : a;
        o.free_rows[x] = (uint8_t)(c < lo ? lo : (c > hi ? hi : c));
    }
    if (o.nose_blocked)
        for (int x = px0; x < px1; x++) o.free_rows[x] = 0;

    /* 4. distances per sector, corridor, steering hint */
    const int per = VIS_W / VIS_SECTORS;
    float best = -1e9f;
    int best_s = VIS_SECTORS / 2;
    o.center_free_m = 3.0f;
    for (int s = 0; s < VIS_SECTORS; s++) {
        int mn = VIS_H;
        for (int x = s * per; x < (s + 1) * per; x++)
            if (o.free_rows[x] < mn) mn = o.free_rows[x];
        const float d = vis_row_to_distance((float)(VIS_H - mn));
        o.free_m[s] = d;
        if (s >= 5 && s <= 10 && d < o.center_free_m) o.center_free_m = d;
        const float dir = (s + 0.5f) / (VIS_SECTORS * 0.5f) - 1.0f;
        const float score = fminf(d, 1.5f) - 0.25f * fabsf(dir);
        if (score > best) { best = score; best_s = s; }
    }
    o.best_dir = (best_s + 0.5f) / (VIS_SECTORS * 0.5f) - 1.0f;
    o.blocked = o.nose_blocked || o.center_free_m < VIS_STOP_DIST_M;
    const float c1 = clampf(1.0f - dev / 26.0f, 0.0f, 1.0f);
    const float c2 = clampf((float)bottom_floor / (VIS_W * 4) * 1.3f, 0.0f, 1.0f);
    o.conf = c1 * c2 * (o.nose_blocked ? 0.5f : 1.0f);
}

/* ================================================================== */
/* image motion                                                        */
/* ================================================================== */

void vis_flow(const uint8_t ref[VIS_H][VIS_W], const uint8_t cur[VIS_H][VIS_W], VisFlow &o)
{
    const int BX = 4, BY = 3, B = 16, S = 4;
    int dxs[BX * BY], dys[BX * BY], nv = 0;
    float cxs[BX * BY], cys[BX * BY];
    for (int j = 0; j < BY; j++)
        for (int i = 0; i < BX; i++) {
            const int x0 = 8 + i * B, y0 = 6 + j * B;
            int lo = 255, hi = 0;
            for (int v = 0; v < B; v += 2)
                for (int u = 0; u < B; u += 2) {
                    const int p = ref[y0 + v][x0 + u];
                    if (p < lo) lo = p;
                    if (p > hi) hi = p;
                }
            if (hi - lo < 22) continue; /* nothing to lock on to */
            int best = 1 << 30, sad0 = 0, bx = 0, by = 0;
            for (int oy = -S; oy <= S; oy++)
                for (int ox = -S; ox <= S; ox++) {
                    int sad = 0;
                    for (int v = 0; v < B; v += 2) {
                        const uint8_t *a = &ref[y0 + v][x0], *c = &cur[y0 + v + oy][x0 + ox];
                        for (int u = 0; u < B; u += 2) sad += abs((int)a[u] - (int)c[u]);
                    }
                    if (ox == 0 && oy == 0) sad0 = sad;
                    /* small bias towards "no motion" so flat areas do not wander */
                    const int cost = sad + (abs(ox) + abs(oy)) * 6;
                    if (cost < best) { best = cost; bx = ox; by = oy; }
                }
            if (best > 64 * 14) continue;                        /* no good match anywhere */
            if ((bx || by) && sad0 - best < 64) { bx = by = 0; } /* not clearly better than staying */
            dxs[nv] = bx;
            dys[nv] = by;
            cxs[nv] = x0 + B * 0.5f - VIS_W * 0.5f;
            cys[nv] = y0 + B * 0.5f - VIS_H * 0.5f;
            nv++;
        }
    o.valid_blocks = nv;
    o.dx = o.dy = o.expansion = 0;
    if (nv >= 3) {
        int sx[BX * BY], sy[BX * BY];
        memcpy(sx, dxs, sizeof(int) * nv);
        memcpy(sy, dys, sizeof(int) * nv);
        for (int a = 1; a < nv; a++) /* insertion sort, n <= 12 */
            for (int b = a; b > 0; b--) {
                if (sx[b] < sx[b - 1]) { int t = sx[b]; sx[b] = sx[b - 1]; sx[b - 1] = t; }
                if (sy[b] < sy[b - 1]) { int t = sy[b]; sy[b] = sy[b - 1]; sy[b - 1] = t; }
            }
        o.dx = (float)sx[nv / 2];
        o.dy = (float)sy[nv / 2];
        float num = 0, den = 0; /* least-squares zoom about the image centre */
        for (int k = 0; k < nv; k++) {
            num += (dxs[k] - o.dx) * cxs[k] + (dys[k] - o.dy) * cys[k];
            den += cxs[k] * cxs[k] + cys[k] * cys[k];
        }
        if (den > 1.0f) o.expansion = num / den;
    }
    long diff = 0;
    int cnt = 0;
    for (int y = 0; y < VIS_H; y += 2)
        for (int x = 0; x < VIS_W; x += 2) {
            diff += abs((int)ref[y][x] - (int)cur[y][x]);
            cnt++;
        }
    o.motion = (float)diff / cnt;
}

/* ================================================================== */
/* colour target                                                       */
/* ================================================================== */

void vis_target_learn(const VisGrid &g, VisTarget &t)
{
    long r = 0, gg = 0, b = 0;
    int n = 0;
    for (int y = VIS_H / 2 - 5; y < VIS_H / 2 + 5; y++)
        for (int x = VIS_W / 2 - 5; x < VIS_W / 2 + 5; x++) {
            r += g.r[y][x]; gg += g.g[y][x]; b += g.b[y][x];
            n++;
        }
    t.rgb[0] = (uint8_t)(r / n);
    t.rgb[1] = (uint8_t)(gg / n);
    t.rgb[2] = (uint8_t)(b / n);
    chroma(t.rgb[0], t.rgb[1], t.rgb[2], t.l, t.cr, t.cb);
    t.set = true;
    t.found = false;
    t.x = t.y = 0;
    t.size = 0;
}

void vis_target_track(const VisGrid &g, VisTarget &t)
{
    if (!t.set) { t.found = false; return; }
    const int tol = 15, Llo = t.l * 2 / 5 - 8, Lhi = t.l * 9 / 5 + 24;
    /* search window: around the last position, the whole view when lost */
    int wx0 = 0, wx1 = VIS_W - 1, wy0 = 0, wy1 = VIS_H - 1;
    float cx = 0, cy = 0;
    int count = 0;
    for (int pass = 0; pass < 3; pass++) {
        long sx = 0, sy = 0;
        count = 0;
        for (int y = wy0; y <= wy1; y++)
            for (int x = wx0; x <= wx1; x++) {
                int L, cr, cb;
                chroma(g.r[y][x], g.g[y][x], g.b[y][x], L, cr, cb);
                if (abs(cr - t.cr) < tol && abs(cb - t.cb) < tol && L > Llo && L < Lhi) {
                    sx += x; sy += y;
                    count++;
                }
            }
        if (count < 5) break;
        cx = (float)sx / count;
        cy = (float)sy / count;
        const int half = (int)(sqrtf((float)count) * 1.3f) + 4; /* shrink on the blob */
        wx0 = clampi((int)cx - half, 0, VIS_W - 1);
        wx1 = clampi((int)cx + half, 0, VIS_W - 1);
        wy0 = clampi((int)cy - half, 0, VIS_H - 1);
        wy1 = clampi((int)cy + half, 0, VIS_H - 1);
    }
    t.found = count >= 5;
    if (t.found) {
        t.x = (cx + 0.5f) / (VIS_W * 0.5f) - 1.0f;
        t.y = (cy + 0.5f) / (VIS_H * 0.5f) - 1.0f;
        t.size = (float)count / (VIS_W * VIS_H);
    }
}

/* ================================================================== */
/* per-frame pipeline (camera task)                                    */
/* ================================================================== */

/* The grid is written and read in every direction (rotated views, columns
 * followed upwards), which is slow through the PSRAM cache; in internal RAM
 * the frame costs about 3 ms less (measured). The two luma history planes
 * are only read and written in rows and stay in PSRAM. */
struct VisBuf {
    uint8_t key[VIS_H][VIS_W];
    uint8_t prev[VIS_H][VIS_W];
};
static VisBuf *s_b;
static VisGrid *s_g;
static SemaphoreHandle_t s_mux, s_grid_mux;
static VisionState s_vs;
static VisTarget s_target;
static volatile bool s_learn = false, s_clear = false;
static int s_key_age = 0, s_warm = 0;
static bool s_have_key = false;
static float s_sm_free[VIS_SECTORS], s_sm_dir = 0;
static int64_t s_fps_t0 = 0;
static int s_fps_n = 0;

void vision_init(void)
{
    s_mux = xSemaphoreCreateMutex();
    s_grid_mux = xSemaphoreCreateMutex();
    s_g = (VisGrid *)heap_caps_malloc(sizeof(VisGrid), MALLOC_CAP_INTERNAL);
    if (!s_g) s_g = (VisGrid *)heap_caps_malloc(sizeof(VisGrid), MALLOC_CAP_SPIRAM);
    s_b = (VisBuf *)heap_caps_malloc(sizeof(VisBuf), MALLOC_CAP_SPIRAM);
    if (!s_b) s_b = (VisBuf *)heap_caps_malloc(sizeof(VisBuf), MALLOC_CAP_INTERNAL);
    if (!s_b || !s_g) { ESP_LOGE(TAG, "no memory"); s_b = NULL; return; }
    memset(s_b, 0, sizeof(VisBuf));
    memset(s_g, 0, sizeof(VisGrid));
    memset(&s_vs, 0, sizeof s_vs);
    memset(&s_target, 0, sizeof s_target);
    for (int i = 0; i < VIS_SECTORS; i++) s_sm_free[i] = 1.0f;
}

/* 320x320 sensor frame -> upright 320x240 view -> 80x60 grid.
 *
 * Fetching pixels out of the PSRAM frame is the expensive part of the whole
 * pipeline (every 32 bytes touched cost a cache refill). Each cell therefore
 * averages four neighbouring pixels of ONE sensor row instead of a 2x2 block
 * from two rows: the same noise reduction for half the refills. */
static void downsample(const uint16_t *src, int rot, bool mir, VisGrid &g)
{
    static int16_t colsrc[VIS_W * 4], rowsrc[VIS_H * 4]; /* view x / view y -> sensor coordinate */
    const int off = (CAM_H - 240) / 2;
    const bool swap = (rot == 1 || rot == 3); /* the view x axis runs along sensor columns */
    for (int vx = 0; vx < VIS_W * 4; vx++) {
        if (rot == 0) colsrc[vx] = (int16_t)(mir ? 319 - vx : vx);
        else if (rot == 2) colsrc[vx] = (int16_t)(mir ? vx : 319 - vx);
        else if (rot == 1) colsrc[vx] = (int16_t)(319 - (mir ? 319 - vx : vx));
        else colsrc[vx] = (int16_t)(mir ? 319 - vx : vx);
    }
    for (int vy = 0; vy < VIS_H * 4; vy++) {
        if (rot == 0) rowsrc[vy] = (int16_t)(vy + off);
        else if (rot == 2) rowsrc[vy] = (int16_t)(CAM_H - 1 - off - vy);
        else if (rot == 1) rowsrc[vy] = (int16_t)(off + vy);
        else rowsrc[vy] = (int16_t)(CAM_W - 1 - off - vy);
    }
    /* outer loop = the grid axis that maps to sensor rows, so the frame is read row by row */
    const int nOuter = swap ? VIS_W : VIS_H, nInner = swap ? VIS_H : VIS_W;
    const int16_t *outer_map = swap ? colsrc : rowsrc, *inner_map = swap ? rowsrc : colsrc;
    for (int a = 0; a < nOuter; a++) {
        const uint16_t *row = src + outer_map[a * 4 + 1] * CAM_W;
        for (int bi = 0; bi < nInner; bi++) {
            int r = 0, gg = 0, b = 0;
            for (int i = 0; i < 4; i++) {
                const uint16_t p = row[inner_map[bi * 4 + i]];
                const uint16_t v = (uint16_t)((p << 8) | (p >> 8)); /* frame is in LCD byte order */
                r += v >> 11;
                gg += (v >> 5) & 63;
                b += v & 31;
            }
            const int cx = swap ? a : bi, cy = swap ? bi : a;
            g.r[cy][cx] = (uint8_t)(r << 1);  /* 4 x 5 bit -> 8 bit */
            g.g[cy][cx] = (uint8_t)gg;        /* 4 x 6 bit -> 8 bit */
            g.b[cy][cx] = (uint8_t)(b << 1);
        }
    }
    vis_luma(g);
}

void vision_process(const uint16_t *frame, int rot, bool mirror)
{
    if (!s_b) return;
    const int64_t t0 = esp_timer_get_time();
    VisGrid &g = *s_g;

    xSemaphoreTake(s_grid_mux, portMAX_DELAY);
    downsample(frame, rot, mirror, g);
    xSemaphoreGive(s_grid_mux);
    const int64_t t1 = esp_timer_get_time();

    /* health */
    long sum = 0;
    for (int y = 0; y < VIS_H; y++)
        for (int x = 0; x < VIS_W; x++) sum += g.l[y][x];
    const int mean = (int)(sum / (VIS_W * VIS_H));
    long dv = 0;
    for (int y = 0; y < VIS_H; y += 2)
        for (int x = 0; x < VIS_W; x += 2) dv += abs((int)g.l[y][x] - mean);
    const int contrast = (int)(dv / (VIS_W * VIS_H / 4));

    /* The first pictures after the camera is switched on are old ones from its
     * queue or taken before exposure settled. The floor colour is not learned
     * from them and nothing is trusted until they have passed. */
    const bool warming = s_warm < VIS_WARMUP_FRAMES;
    if (warming) { s_warm++; vis_floor_reset(); }
    VisFloor fl;
    vis_floor(g, fl);
    if (warming) fl.conf = 0;
    const int64_t t2 = esp_timer_get_time();

    /* motion against a key frame: slow drifts add up to whole cells */
    VisFlow fw = {};
    float fdx = 0, fdy = 0, fexp = 0, motion = 0;
    if (s_have_key) {
        vis_flow(s_b->key, g.l, fw);
        s_key_age++;
        fdx = fw.dx / s_key_age;
        fdy = fw.dy / s_key_age;
        fexp = fw.expansion / s_key_age;
        long d = 0;
        int c = 0;
        for (int y = 0; y < VIS_H; y += 2)
            for (int x = 0; x < VIS_W; x += 2) { d += abs((int)s_b->prev[y][x] - (int)g.l[y][x]); c++; }
        motion = (float)d / c;
    }
    if (!s_have_key || s_key_age >= 6 || fabsf(fw.dx) + fabsf(fw.dy) >= 2.0f || fw.valid_blocks < 3) {
        memcpy(s_b->key, g.l, sizeof s_b->key);
        s_key_age = 0;
        s_have_key = true;
    }
    memcpy(s_b->prev, g.l, sizeof s_b->prev);
    const int64_t t3 = esp_timer_get_time();

    if (s_clear) { s_target.set = false; s_target.found = false; s_clear = false; }
    if (s_learn) { vis_target_learn(g, s_target); s_learn = false; }
    vis_target_track(g, s_target);

    /* frame rate */
    const int64_t now = esp_timer_get_time();
    s_fps_n++;
    float fps = s_vs.fps;
    if (!s_fps_t0) s_fps_t0 = now;
    if (now - s_fps_t0 >= 1000000) {
        fps = (float)s_fps_n * 1e6f / (float)(now - s_fps_t0);
        s_fps_t0 = now;
        s_fps_n = 0;
    }
    const float rate = fps > 1.0f ? fps : 20.0f;

    /* temporal smoothing of the free-space estimate */
    float center = 3.0f;
    for (int s = 0; s < VIS_SECTORS; s++) {
        s_sm_free[s] += (fl.free_m[s] - s_sm_free[s]) * 0.5f;
        fl.free_m[s] = s_sm_free[s];
        if (s >= 5 && s <= 10 && s_sm_free[s] < center) center = s_sm_free[s];
    }
    s_sm_dir += (fl.best_dir - s_sm_dir) * 0.35f;
    fl.center_free_m = center;
    fl.best_dir = s_sm_dir;
    fl.blocked = fl.nose_blocked || center < VIS_STOP_DIST_M;

    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_vs.active = true;
    s_vs.frames++;
    s_vs.fps = fps;
    s_vs.mean_luma = (uint8_t)mean;
    s_vs.contrast = (uint8_t)clampi(contrast, 0, 255);
    s_vs.dark = mean < 22;
    s_vs.blind = contrast < 4;
    s_vs.floor = fl;
    s_vs.flow_x += (fdx - s_vs.flow_x) * 0.5f;
    s_vs.flow_y += (fdy - s_vs.flow_y) * 0.5f;
    /* robot turning left makes the scene slide right */
    s_vs.visual_yaw_dps = s_vs.flow_x * (CAM_HFOV_DEG / VIS_W) * rate;
    s_vs.expansion_per_s += (fexp * rate - s_vs.expansion_per_s) * 0.4f;
    s_vs.motion += (motion - s_vs.motion) * 0.5f;
    s_vs.moving = s_vs.motion > 3.0f || fabsf(s_vs.flow_x) + fabsf(s_vs.flow_y) > 0.25f;
    s_vs.target = s_target;
    const int64_t t4 = esp_timer_get_time();
    const int64_t tt[5] = {t0, t1, t2, t3, now};
    for (int i = 0; i < 4; i++) s_vs.stage_ms[i] += ((float)(tt[i + 1] - tt[i]) * 1e-3f - s_vs.stage_ms[i]) * 0.2f;
    s_vs.proc_ms += ((float)(t4 - t0) * 1e-3f - s_vs.proc_ms) * 0.2f;
    xSemaphoreGive(s_mux);
}

void vision_idle(void)
{
    if (!s_mux) return;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_vs.active = false;
    s_vs.fps = 0;
    s_vs.target.found = false;
    xSemaphoreGive(s_mux);
    s_have_key = false;
    s_warm = 0;
    s_fps_t0 = 0;
    s_fps_n = 0;
}

void vision_get(VisionState *out)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    *out = s_vs;
    xSemaphoreGive(s_mux);
}

void vision_learn_target(void) { s_learn = true; }
void vision_clear_target(void) { s_clear = true; }

int vision_copy_thumb(uint8_t *rgb, int max_bytes)
{
    if (!s_b || max_bytes < VIS_W * VIS_H * 3) return 0;
    xSemaphoreTake(s_grid_mux, portMAX_DELAY);
    for (int y = 0; y < VIS_H; y++)
        for (int x = 0; x < VIS_W; x++) {
            *rgb++ = s_g->r[y][x];
            *rgb++ = s_g->g[y][x];
            *rgb++ = s_g->b[y][x];
        }
    xSemaphoreGive(s_grid_mux);
    return VIS_W * VIS_H * 3;
}
