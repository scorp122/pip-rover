#include "gfx2d.h"
#include <math.h>
#include <string.h>

namespace g2 {

static uint16_t *s_fb = nullptr;
static int s_cx0 = 0, s_cy0 = 0, s_cx1 = W - 1, s_cy1 = H - 1;
static int s_by0 = 0, s_by1 = H - 1; /* current band */

void bind(uint16_t *framebuffer) { s_fb = framebuffer; }

void clip(int x0, int y0, int x1, int y1)
{
    s_cx0 = x0 < 0 ? 0 : x0;
    s_cy0 = y0 < s_by0 ? s_by0 : y0;
    s_cx1 = x1 > W - 1 ? W - 1 : x1;
    s_cy1 = y1 > s_by1 ? s_by1 : y1;
}
void unclip() { s_cx0 = 0; s_cy0 = s_by0; s_cx1 = W - 1; s_cy1 = s_by1; }
void band(int y0, int y1)
{
    s_by0 = y0 < 0 ? 0 : y0;
    s_by1 = y1 > H - 1 ? H - 1 : y1;
    unclip();
}
uint16_t *raw() { return s_fb; }
void band_rows(int *y0, int *y1)
{
    *y0 = s_by0;
    *y1 = s_by1;
}

/* ---------- colour helpers ---------- */

/* Pixels live in the buffer in LCD byte order (high byte first). */
static inline uint16_t sw16(uint16_t v) { return (uint16_t)((v << 8) | (v >> 8)); }

/* 0xRRGGBB -> buffer pixel */
static inline uint16_t c565(rgb c)
{
    return sw16((uint16_t)(((c >> 8) & 0xF800) | ((c >> 5) & 0x07E0) | ((c >> 3) & 0x001F)));
}

rgb mix(rgb a, rgb b, float t)
{
    if (t <= 0) return a;
    if (t >= 1) return b;
    int k = (int)(t * 256.0f);
    int r = (int)((a >> 16) & 255) + ((((int)((b >> 16) & 255) - (int)((a >> 16) & 255)) * k) >> 8);
    int g = (int)((a >> 8) & 255) + ((((int)((b >> 8) & 255) - (int)((a >> 8) & 255)) * k) >> 8);
    int bl = (int)(a & 255) + ((((int)(b & 255) - (int)(a & 255)) * k) >> 8);
    return ((rgb)r << 16) | ((rgb)g << 8) | (rgb)bl;
}

/* Mix two buffer pixels, a: 0..31 (weight of fg in 1/32 steps). */
static inline uint16_t blend565(uint16_t bg, uint16_t fg, uint32_t a)
{
    bg = sw16(bg);
    fg = sw16(fg);
    uint32_t b = (bg | ((uint32_t)bg << 16)) & 0x07E0F81F;
    uint32_t f = (fg | ((uint32_t)fg << 16)) & 0x07E0F81F;
    uint32_t r = (b + (((f - b) * a) >> 5)) & 0x07E0F81F;
    return sw16((uint16_t)(r | (r >> 16)));
}

/* The S3 FPU has no sqrt instruction; two Newton steps are plenty here. */
static inline float fsqrt(float x)
{
    if (x < 1e-12f) return 0.0f;
    union { float f; uint32_t i; } u;
    u.f = x;
    u.i = 0x5f375a86u - (u.i >> 1);
    float y = u.f;
    y = y * (1.5f - 0.5f * x * y * y);
    y = y * (1.5f - 0.5f * x * y * y);
    return x * y;
}

/* ---------- plain fills ---------- */

void vgrad(int y0, int y1, rgb top, rgb bottom)
{
    if (y0 < s_cy0) y0 = s_cy0;
    if (y1 > s_cy1 + 1) y1 = s_cy1 + 1;
    if (y1 <= y0) return;
    const float r0 = (top >> 16) & 255, g0 = (top >> 8) & 255, b0 = top & 255;
    const float r1 = (bottom >> 16) & 255, g1 = (bottom >> 8) & 255, b1 = bottom & 255;
    const float inv = 1.0f / (float)(y1 - y0);
    for (int y = y0; y < y1; y++) {
        float t = (float)(y - y0) * inv;
        float r = (r0 + (r1 - r0) * t) * (31.0f / 255.0f);
        float g = (g0 + (g1 - g0) * t) * (63.0f / 255.0f);
        float b = (b0 + (b1 - b0) * t) * (31.0f / 255.0f);
        /* 2x2 ordered dither hides RGB565 banding */
        float ba = (y & 1) ? 0.75f : 0.25f, bb = (y & 1) ? 0.25f : 0.75f;
        uint16_t ca = sw16((uint16_t)(((int)(r + ba) << 11) | ((int)(g + ba) << 5) | (int)(b + ba)));
        uint16_t cb = sw16((uint16_t)(((int)(r + bb) << 11) | ((int)(g + bb) << 5) | (int)(b + bb)));
        uint16_t *row = s_fb + y * W;
        if (s_cx0 == 0 && s_cx1 == W - 1) { /* common case: write pixel pairs */
            uint32_t *p = (uint32_t *)row;
            const uint32_t pat = (uint32_t)ca | ((uint32_t)cb << 16);
            for (int i = 0; i < W / 2; i++) p[i] = pat;
        } else {
            for (int x = s_cx0; x <= s_cx1; x++) row[x] = (x & 1) ? cb : ca;
        }
    }
}

void rect(int x, int y, int w, int h, rgb c, int alpha)
{
    int x0 = x < s_cx0 ? s_cx0 : x, y0 = y < s_cy0 ? s_cy0 : y;
    int x1 = x + w - 1 > s_cx1 ? s_cx1 : x + w - 1, y1 = y + h - 1 > s_cy1 ? s_cy1 : y + h - 1;
    if (x1 < x0 || y1 < y0) return;
    uint16_t col = c565(c);
    uint32_t a = (uint32_t)(alpha * 32 + 128) >> 8;
    for (int yy = y0; yy <= y1; yy++) {
        uint16_t *row = s_fb + yy * W;
        if (a >= 32) for (int xx = x0; xx <= x1; xx++) row[xx] = col;
        else for (int xx = x0; xx <= x1; xx++) row[xx] = blend565(row[xx], col, a);
    }
}

/* ---------- SDF span marcher ---------- */

template <class F>
static inline void shade(float bx0, float by0, float bx1, float by1, F sdf,
                         rgb c0, rgb c1, int alpha, float feather)
{
    if (alpha <= 0) return;
    const float half = feather * 0.5f, inv = 1.0f / feather;
    int x0 = (int)floorf(bx0 - half), x1 = (int)ceilf(bx1 + half);
    int y0 = (int)floorf(by0 - half), y1 = (int)ceilf(by1 + half);
    if (x0 < s_cx0) x0 = s_cx0;
    if (y0 < s_cy0) y0 = s_cy0;
    if (x1 > s_cx1) x1 = s_cx1;
    if (y1 > s_cy1) y1 = s_cy1;
    if (x1 < x0 || y1 < y0) return;

    const bool grad = (c0 != c1);
    const float ginv = 1.0f / (by1 - by0 + 0.001f);
    uint16_t col = c565(c0);
    const float fa = (float)alpha * (32.0f / 255.0f);
    const uint32_t amax = (uint32_t)(fa + 0.5f);

    for (int y = y0; y <= y1; y++) {
        const float py = (float)y + 0.5f;
        if (grad) col = c565(mix(c0, c1, (py - by0) * ginv));
        uint16_t *row = s_fb + y * W;
        int x = x0;
        while (x <= x1) {
            float d = sdf((float)x + 0.5f, py);
            if (d >= half) {
                x += (int)(d - half) + 1;
            } else if (d <= -half) {
                int xe = x + (int)(-d - half) + 1;
                if (xe > x1 + 1) xe = x1 + 1;
                if (amax >= 32) for (; x < xe; x++) row[x] = col;
                else for (; x < xe; x++) row[x] = blend565(row[x], col, amax);
            } else {
                uint32_t a = (uint32_t)((half - d) * inv * fa + 0.5f);
                if (a) row[x] = (a >= 32) ? col : blend565(row[x], col, a);
                x++;
            }
        }
    }
}

static const float DEG = 0.01745329252f;

void circle(float cx, float cy, float r, rgb c, int alpha, float feather)
{
    if (r <= 0) return;
    shade(cx - r, cy - r, cx + r, cy + r,
          [=](float x, float y) {
              float dx = x - cx, dy = y - cy;
              return fsqrt(dx * dx + dy * dy) - r;
          },
          c, c, alpha, feather);
}

/* Soft-edged ellipse (feather > 1): marched like the other shapes. */
static void ellipse_soft(float cx, float cy, float rx, float ry, float rotDeg, rgb c0, rgb c1, int alpha, float feather)
{
    const float cs = cosf(rotDeg * DEG), sn = sinf(rotDeg * DEG);
    const float ex = fabsf(rx * cs) + fabsf(ry * sn), ey = fabsf(rx * sn) + fabsf(ry * cs);
    const float irx = 1.0f / rx, iry = 1.0f / ry, irx2 = irx * irx, iry2 = iry * iry;
    const float b = rx < ry ? rx : ry;
    const float lim = feather * 0.5f + 0.99f;
    shade(cx - ex, cy - ey, cx + ex, cy + ey,
          [=](float x, float y) {
              float dx = x - cx, dy = y - cy;
              float lx = dx * cs + dy * sn, ly = -dx * sn + dy * cs;
              float ax = lx * irx, ay = ly * iry;
              float k1 = fsqrt(ax * ax + ay * ay);
              float bound = b * (k1 - 1.0f);           /* conservative */
              if (bound > lim + 1.0f || bound < -(lim + 1.0f)) return bound;
              float gx = lx * irx2, gy = ly * iry2;
              float k2 = fsqrt(gx * gx + gy * gy);
              float e = k2 > 1e-6f ? k1 * (k1 - 1.0f) / k2 : -b; /* accurate near the edge */
              return e > lim ? lim : (e < -lim ? -lim : e);
          },
          c0, c1, alpha, feather);
}

/* Row/ellipse intersection: (x-span of a row) from the quadratic in dx. */
struct EllQ {
    float A, Bk, D, inv2A;
    bool ok;
};
static inline EllQ ellq(float a, float b, float cs, float sn)
{
    EllQ q = {0, 0, 0, 0, false};
    if (a < 0.05f || b < 0.05f) return q;
    const float ia = 1.0f / (a * a), ib = 1.0f / (b * b);
    q.A = cs * cs * ia + sn * sn * ib;
    q.Bk = 2.0f * cs * sn * (ia - ib);
    q.D = 4.0f * q.A * (sn * sn * ia + cs * cs * ib) - q.Bk * q.Bk;
    q.inv2A = 0.5f / q.A;
    q.ok = true;
    return q;
}
static inline bool ellspan(const EllQ &q, float dy, float &x0, float &x1)
{
    if (!q.ok) return false;
    const float disc = 4.0f * q.A - q.D * dy * dy;
    if (disc <= 0) return false;
    const float r = fsqrt(disc), m = -q.Bk * dy;
    x0 = (m - r) * q.inv2A;
    x1 = (m + r) * q.inv2A;
    return true;
}

/* Crisp ellipse: each row's interior is one span taken straight from the
 * quadratic; the distance estimate is evaluated only for the edge pixels
 * that lie between a slightly smaller and a slightly larger ellipse. */
void ellipse(float cx, float cy, float rx, float ry, float rotDeg, rgb c0, rgb c1, int alpha, float feather)
{
    if (rx < 0.3f || ry < 0.3f || alpha <= 0) return;
    if (feather > 1.01f) {
        ellipse_soft(cx, cy, rx, ry, rotDeg, c0, c1, alpha, feather);
        return;
    }
    const float cs = cosf(rotDeg * DEG), sn = sinf(rotDeg * DEG);
    const float m = 1.25f;
    const EllQ qo = ellq(rx + m, ry + m, cs, sn), qi = ellq(rx - m, ry - m, cs, sn);
    const float eyo = fabsf((rx + m) * sn) + fabsf((ry + m) * cs);
    const float eyn = fabsf(rx * sn) + fabsf(ry * cs);
    int y0 = (int)floorf(cy - eyo), y1 = (int)ceilf(cy + eyo);
    if (y0 < s_cy0) y0 = s_cy0;
    if (y1 > s_cy1) y1 = s_cy1;

    const float irx = 1.0f / rx, iry = 1.0f / ry, irx2 = irx * irx, iry2 = iry * iry;
    const float b = rx < ry ? rx : ry;
    const bool grad = (c0 != c1);
    const float gy0 = cy - eyn, ginv = 1.0f / (2.0f * eyn + 0.001f);
    uint16_t col = c565(c0);
    const float fa = (float)alpha * (32.0f / 255.0f);
    const uint32_t amax = (uint32_t)(fa + 0.5f);

    for (int y = y0; y <= y1; y++) {
        const float py = (float)y + 0.5f, dy = py - cy;
        float xo0, xo1;
        if (!ellspan(qo, dy, xo0, xo1)) continue;
        int xa = (int)floorf(cx + xo0), xb = (int)ceilf(cx + xo1);
        if (xa < s_cx0) xa = s_cx0;
        if (xb > s_cx1) xb = s_cx1;
        if (xb < xa) continue;
        int sa = xb + 1, sb = xb; /* solid span [sa, sb], empty by default */
        float xi0, xi1;
        if (ellspan(qi, dy, xi0, xi1)) {
            sa = (int)ceilf(cx + xi0 - 0.5f);
            sb = (int)floorf(cx + xi1 - 0.5f);
            if (sa < xa) sa = xa;
            if (sb > xb) sb = xb;
            if (sb < sa) { sa = xb + 1; sb = xb; }
        }
        if (grad) col = c565(mix(c0, c1, (py - gy0) * ginv));
        uint16_t *row = s_fb + y * W;
        int x = xa;
        for (int pass = 0; pass < 2; pass++) {
            const int xe = (pass == 0) ? (sa <= xb ? sa - 1 : xb) : xb;
            for (; x <= xe; x++) { /* edge pixels */
                const float dx = (float)x + 0.5f - cx;
                const float lx = dx * cs + dy * sn, ly = -dx * sn + dy * cs;
                const float ax = lx * irx, ay = ly * iry, gx = lx * irx2, gy = ly * iry2;
                const float k1 = fsqrt(ax * ax + ay * ay), k2 = fsqrt(gx * gx + gy * gy);
                const float cov = 0.5f - (k2 > 1e-6f ? k1 * (k1 - 1.0f) / k2 : -b);
                if (cov <= 0) continue;
                const uint32_t a = (uint32_t)((cov > 1.0f ? 1.0f : cov) * fa + 0.5f);
                if (a) row[x] = (a >= 32) ? col : blend565(row[x], col, a);
            }
            if (pass == 0 && sa <= sb) { /* interior */
                if (amax >= 32) for (x = sa; x <= sb; x++) row[x] = col;
                else for (x = sa; x <= sb; x++) row[x] = blend565(row[x], col, amax);
            }
        }
    }
}

void glow(float cx, float cy, float r, rgb c, int alpha)
{
    if (r <= 0.5f || alpha <= 0) return;
    int y0 = (int)floorf(cy - r), y1 = (int)ceilf(cy + r);
    if (y0 < s_cy0) y0 = s_cy0;
    if (y1 > s_cy1) y1 = s_cy1;
    const float r2 = r * r, inv = 1.0f / r2, fa = (float)(alpha > 255 ? 255 : alpha) * (32.0f / 255.0f);
    const uint16_t col = c565(c);
    for (int y = y0; y <= y1; y++) {
        const float dy = (float)y + 0.5f - cy, h2 = r2 - dy * dy;
        if (h2 <= 0) continue;
        const float hw = fsqrt(h2);
        int xa = (int)(cx - hw), xb = (int)(cx + hw);
        if (xa < s_cx0) xa = s_cx0;
        if (xb > s_cx1) xb = s_cx1;
        uint16_t *row = s_fb + y * W;
        const float dy2 = dy * dy;
        for (int x = xa; x <= xb; x++) {
            const float dx = (float)x + 0.5f - cx;
            const float t = 1.0f - (dx * dx + dy2) * inv; /* 1 at the centre, 0 at the rim */
            if (t <= 0) continue;
            const uint32_t a = (uint32_t)(t * t * fa + 0.5f);
            if (a) row[x] = (a >= 32) ? col : blend565(row[x], col, a);
        }
    }
}

void rbox(float cx, float cy, float hw, float hh, float rad, float rotDeg, rgb c0, rgb c1, int alpha, float feather)
{
    if (hw <= 0 || hh <= 0) return;
    if (rad > hw) rad = hw;
    if (rad > hh) rad = hh;
    const float cs = cosf(rotDeg * DEG), sn = sinf(rotDeg * DEG);
    const float ex = fabsf(hw * cs) + fabsf(hh * sn), ey = fabsf(hw * sn) + fabsf(hh * cs);
    const float iw = hw - rad, ih = hh - rad;
    shade(cx - ex, cy - ey, cx + ex, cy + ey,
          [=](float x, float y) {
              float dx = x - cx, dy = y - cy;
              float qx = fabsf(dx * cs + dy * sn) - iw, qy = fabsf(-dx * sn + dy * cs) - ih;
              if (qx <= 0) return (qy > 0 ? qy : (qx > qy ? qx : qy)) - rad;
              if (qy <= 0) return qx - rad;
              return fsqrt(qx * qx + qy * qy) - rad;
          },
          c0, c1, alpha, feather);
}

void capsule(float x0, float y0, float x1, float y1, float r, rgb c, int alpha)
{
    const float bx = x1 - x0, by = y1 - y0;
    const float l2 = bx * bx + by * by;
    const float il = l2 > 1e-6f ? 1.0f / l2 : 0.0f;
    shade((x0 < x1 ? x0 : x1) - r, (y0 < y1 ? y0 : y1) - r, (x0 > x1 ? x0 : x1) + r, (y0 > y1 ? y0 : y1) + r,
          [=](float x, float y) {
              float px = x - x0, py = y - y0;
              float h = (px * bx + py * by) * il;
              h = h < 0 ? 0 : (h > 1 ? 1 : h);
              float ex = px - bx * h, ey = py - by * h;
              return fsqrt(ex * ex + ey * ey) - r;
          },
          c, c, alpha, 1.0f);
}

void ring(float cx, float cy, float r, float thick, rgb c, int alpha)
{
    const float ht = thick * 0.5f, ro = r + ht;
    shade(cx - ro, cy - ro, cx + ro, cy + ro,
          [=](float x, float y) {
              float dx = x - cx, dy = y - cy;
              return fabsf(fsqrt(dx * dx + dy * dy) - r) - ht;
          },
          c, c, alpha, 1.0f);
}

void tri(float x0, float y0, float x1, float y1, float x2, float y2, rgb c, int alpha)
{
    float area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0);
    if (fabsf(area) < 0.01f) return;
    if (area < 0) { float t = x1; x1 = x2; x2 = t; t = y1; y1 = y2; y2 = t; }
    /* outward unit normals of the three edges */
    float n[3][2], o[3][2] = {{x0, y0}, {x1, y1}, {x2, y2}};
    const float px[4] = {x0, x1, x2, x0}, py[4] = {y0, y1, y2, y0};
    for (int i = 0; i < 3; i++) {
        float ex = px[i + 1] - px[i], ey = py[i + 1] - py[i];
        float l = fsqrt(ex * ex + ey * ey);
        if (l < 1e-4f) return;
        n[i][0] = ey / l;
        n[i][1] = -ex / l;
    }
    float bx0 = fminf(x0, fminf(x1, x2)), bx1 = fmaxf(x0, fmaxf(x1, x2));
    float by0 = fminf(y0, fminf(y1, y2)), by1 = fmaxf(y0, fmaxf(y1, y2));
    shade(bx0, by0, bx1, by1,
          [=](float x, float y) {
              float d0 = (x - o[0][0]) * n[0][0] + (y - o[0][1]) * n[0][1];
              float d1 = (x - o[1][0]) * n[1][0] + (y - o[1][1]) * n[1][1];
              float d2 = (x - o[2][0]) * n[2][0] + (y - o[2][1]) * n[2][1];
              float d = d0 > d1 ? d0 : d1;
              return d > d2 ? d : d2;
          },
          c, c, alpha, 1.0f);
}

void bezier(float x0, float y0, float cx, float cy, float x1, float y1, float r, rgb c)
{
    const int N = 7;
    float px = x0, py = y0;
    for (int i = 1; i <= N; i++) {
        float t = (float)i / N, u = 1.0f - t;
        float x = u * u * x0 + 2 * u * t * cx + t * t * x1;
        float y = u * u * y0 + 2 * u * t * cy + t * t * y1;
        capsule(px, py, x, y, r, c);
        px = x;
        py = y;
    }
}

void halfplane(float px, float py, float nx, float ny, rgb c, int alpha)
{
    shade(0, 0, W, H, [=](float x, float y) { return (x - px) * nx + (y - py) * ny; }, c, c, alpha, 1.0f);
}

void iris(float cx, float cy, float r, rgb c)
{
    shade(0, 0, W, H,
          [=](float x, float y) {
              float dx = x - cx, dy = y - cy;
              return r - fsqrt(dx * dx + dy * dy);
          },
          c, c, 255, 1.5f);
}

void coverage(const uint8_t *plane, int x0, int y0, int x1, int y1, rgb c, int alpha)
{
    if (x0 < s_cx0) x0 = s_cx0;
    if (y0 < s_cy0) y0 = s_cy0;
    if (x1 > s_cx1) x1 = s_cx1;
    if (y1 > s_cy1) y1 = s_cy1;
    if (x1 < x0 || y1 < y0 || alpha <= 0) return;
    const uint16_t col = c565(c);
    const uint32_t ka = (uint32_t)(alpha > 255 ? 255 : alpha) * 33u; /* (m * ka) >> 16 -> 0..32 */
    for (int y = y0; y <= y1; y++) {
        const uint8_t *m = plane + y * W;
        uint16_t *row = s_fb + y * W;
        for (int x = x0; x <= x1; x++) {
            const uint32_t v = m[x];
            if (!v) continue;
            const uint32_t a = (v * ka) >> 16;
            if (a >= 32) row[x] = col;
            else if (a) row[x] = blend565(row[x], col, a);
        }
    }
}

/* ---------- dirty tracking ---------- */

static uint32_t s_hash[(H / 16) * (W / 16)];
static bool s_hash_valid[H / 16];

bool dirty(int y0, int y1, int *first, int *last)
{
    int ty0 = 99, ty1 = -1;
    for (int ty = y0 / 16; ty <= y1 / 16 && ty < H / 16; ty++) {
        for (int tx = 0; tx < W / 16; tx++) {
            uint32_t h = 2166136261u;
            const uint32_t *p = (const uint32_t *)(s_fb + ty * 16 * W + tx * 16);
            for (int r = 0; r < 16; r++, p += W / 2)
                for (int i = 0; i < 8; i++) h = (h ^ p[i]) * 16777619u;
            uint32_t *slot = &s_hash[ty * (W / 16) + tx];
            if (*slot != h || !s_hash_valid[ty]) {
                *slot = h;
                if (ty < ty0) ty0 = ty;
                if (ty > ty1) ty1 = ty;
            }
        }
        s_hash_valid[ty] = true;
    }
    if (ty1 < 0) return false;
    *first = ty0 * 16;
    *last = ty1 * 16 + 15;
    return true;
}

} // namespace g2
