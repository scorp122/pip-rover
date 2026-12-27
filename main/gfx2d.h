/**
 * gfx2d -- tiny anti-aliased software rasterizer for the cartoon stage.
 *
 * Draws into a 320x240 RGB565 frame buffer that is kept in the LCD's byte
 * order (big-endian), so finished frames go to the panel by DMA untouched and
 * LVGL can draw its widgets on top (LV_COLOR_FORMAT_RGB565_SWAPPED).
 * Every shape is a signed distance function; rows are "sphere traced" so the
 * SDF is evaluated only near edges while interiors are filled as plain spans.
 * No allocation.
 */
#pragma once
#include <stdint.h>

namespace g2 {

constexpr int W = 320;
constexpr int H = 240;

typedef uint32_t rgb; /* 0xRRGGBB */

void bind(uint16_t *framebuffer);
uint16_t *raw();                      /* the frame itself, for blits in LCD byte order */
void band_rows(int *y0, int *y1);     /* rows of the band being drawn */
rgb  mix(rgb a, rgb b, float t);

/* Restrict all drawing to rows y0..y1 (a frame is drawn as horizontal bands). */
void band(int y0, int y1);
void clip(int x0, int y0, int x1, int y1); /* inclusive; always stays inside the band */
void unclip();

/* Full-width dithered vertical gradient over rows [y0, y1). */
void vgrad(int y0, int y1, rgb top, rgb bottom);
void rect(int x, int y, int w, int h, rgb c, int alpha = 255);

/* c0/c1 variants shade top->bottom in screen space ("light from above"). */
void circle(float cx, float cy, float r, rgb c, int alpha = 255, float feather = 1.0f);
void ellipse(float cx, float cy, float rx, float ry, float rotDeg, rgb c0, rgb c1,
             int alpha = 255, float feather = 1.0f);
void rbox(float cx, float cy, float hw, float hh, float rad, float rotDeg, rgb c0, rgb c1,
          int alpha = 255, float feather = 1.0f);
/* Soft round glow: full alpha in the centre fading smoothly to 0 at radius r. */
void glow(float cx, float cy, float r, rgb c, int alpha);
void capsule(float x0, float y0, float x1, float y1, float r, rgb c, int alpha = 255);
void ring(float cx, float cy, float r, float thick, rgb c, int alpha = 255);
void tri(float x0, float y0, float x1, float y1, float x2, float y2, rgb c, int alpha = 255);
void bezier(float x0, float y0, float cx, float cy, float x1, float y1, float r, rgb c);
/* Fill the half plane where dot(p - P, n) < 0 (n must be unit length). */
void halfplane(float px, float py, float nx, float ny, rgb c, int alpha = 255);
/* Tint an 8-bit coverage plane (W x H, same geometry as the frame) with one
 * colour and blend it in; used for text that LVGL rendered as coverage. */
void coverage(const uint8_t *plane, int x0, int y0, int x1, int y1, rgb c, int alpha = 255);
/* Cartoon iris wipe: paint everything outside the circle. */
void iris(float cx, float cy, float r, rgb c);

/* Compare rows y0..y1 (multiples of 16) with what was there on the previous
 * call (16x16 tile hashes). Returns false if nothing changed, otherwise the
 * first and last changed row. Call once per band, after all drawing. */
bool dirty(int y0, int y1, int *first, int *last);

} // namespace g2
