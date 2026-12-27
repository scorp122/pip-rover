#include "ui.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "board.h"
#include "brain.h"
#include "camera.h"
#include "driver/i2c_master.h"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "gfx2d.h"
#include "gps.h"
#include "imu.h"
#include "lvgl.h"
#include "pip.h"
#include "scenes.h"
#include "selftest.h"

static const char *TAG = "ui";

/* The frame: one 320x240 RGB565 buffer in LCD byte order, statically allocated
 * (no heap, no PSRAM). The stage is rasterized into it, the widgets are blended
 * on top and the rows that changed go to the panel by DMA. */
static uint16_t s_fb[g2::W * g2::H] __attribute__((aligned(4)));

/* LVGL's own render target: an 8-bit plane holding the coverage of every piece
 * of text. LVGL redraws a label there only when it actually changes (rendering
 * text costs about 1 ms per label on this chip); every frame the plane is
 * tinted and blended over the freshly drawn stage, which is cheap. */
static uint8_t *s_ui; /* g2::W * g2::H bytes, in PSRAM when there is some */

/* What LVGL cannot express in a coverage plane: the colours of a widget. */
struct Skin {
    uint32_t text;    /* text colour */
    uint32_t bg;      /* chip background colour */
    uint8_t bg_alpha; /* 0 = plain label */
    uint8_t radius;
};
static Skin s_skins[80];
static int s_skin_n = 0;
static inline Skin *skin(lv_obj_t *o) { return (Skin *)lv_obj_get_user_data(o); }

static Pip s_pip;
static ImuData s_imu;
static GpsData s_gps;
static CamInfo s_cam;
static RobotState s_robot;
static VisionState s_vis;
static NetInfo s_net;
static char s_say[40];
static float s_trail[240 * 2];
static int s_trail_n = 0;

static lv_obj_t *s_ov[PAGE_COUNT], *s_bubble;
/* home */
static lv_obj_t *h_gps, *h_spd;
/* robot */
static lv_obj_t *b_mode, *b_state, *b_line[3];
/* explorer */
static lv_obj_t *e_spd, *e_alt, *e_trip, *e_head, *e_sat, *e_coord, *e_hint;
/* imu */
static lv_obj_t *i_roll, *i_pitch, *i_state;
/* radar */
static lv_obj_t *r_fix, *r_row[7];
/* camera */
static lv_obj_t *v_title, *v_stat, *v_hint;
/* about */
static lv_obj_t *a_val[11];
/* calibration */
static lv_obj_t *c_title;

static int s_page = PAGE_HOME, s_next = PAGE_HOME;
static float s_trans = -1.0f; /* <0: idle, 0..1: iris close/open */
static float s_t = 0;
static int s_cal_step = 0;
static float s_cal_prog = 0, s_cal_timer = 0;
static float s_cal_v1[3];
/* smoothed frame statistics: stage render, LVGL widgets, waiting for the SPI bus, rows sent */
static float s_fps = 0, s_render_ms = 0, s_refr_ms = 0, s_wait_ms = 0, s_dirty_pct = 0;

#define COL_NAVY 0x1B2A49
#define COL_INK  0x2B3A67

/* ------------------------------------------------------------------ */
/* LVGL helpers                                                        */
/* ------------------------------------------------------------------ */

static lv_obj_t *mk_overlay(lv_obj_t *parent)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_size(o, g2::W, g2::H);
    lv_obj_set_scrollable(o, false);
    lv_obj_set_clickable(o, false);
    lv_obj_set_hidden(o, true);
    return o;
}

static lv_obj_t *mk_label(lv_obj_t *parent, const lv_font_t *font, uint32_t color, lv_align_t align, int x, int y,
                          const char *text)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_white(), 0); /* = full coverage in the plane */
    Skin *k = &s_skins[s_skin_n < 79 ? s_skin_n++ : 79];
    k->text = color;
    k->bg = 0;
    k->bg_alpha = 0;
    k->radius = 0;
    lv_obj_set_user_data(l, k);
    lv_label_set_text(l, text);
    lv_obj_align(l, align, x, y);
    return l;
}

/* rounded translucent "chip": LVGL lays out the padded label, the pill behind
 * it is painted by the compositor */
static lv_obj_t *mk_chip(lv_obj_t *parent, const lv_font_t *font, lv_align_t align, int x, int y)
{
    lv_obj_t *l = mk_label(parent, font, 0xFFFFFF, align, x, y, "");
    lv_obj_set_style_pad_hor(l, 9, 0);
    lv_obj_set_style_pad_ver(l, 4, 0);
    skin(l)->bg = 0x0E1838;
    skin(l)->bg_alpha = 165;
    skin(l)->radius = 13;
    return l;
}

static void set_txt(lv_obj_t *l, const char *s)
{
    if (strcmp(lv_label_get_text(l), s) != 0) lv_label_set_text(l, s);
}
static void set_col(lv_obj_t *l, uint32_t c) { skin(l)->text = c; }

static uint32_t state_colour(GpsState s)
{
    switch (s) {
    case GPS_FIX_3D: return 0x3DDBB4;
    case GPS_FIX_2D: return 0x9BE15D;
    case GPS_SEARCHING: return 0xFFC93C;
    case GPS_LOST: return 0xFF8A3C;
    default: return 0xFF7A7A;
    }
}
static const char *state_name(GpsState s)
{
    switch (s) {
    case GPS_FIX_3D: return "3D fix";
    case GPS_FIX_2D: return "2D fix";
    case GPS_SEARCHING: return "Searching";
    case GPS_LOST: return "Signal lost";
    default: return "No GPS";
    }
}

/* ------------------------------------------------------------------ */
/* building the overlays                                               */
/* ------------------------------------------------------------------ */

static void build(void)
{
    /* Black screen = zero coverage everywhere there is no text. */
    lv_obj_t *scr = lv_screen_active();
    lv_obj_remove_style_all(scr);
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_scrollable(scr, false);

    for (int i = 0; i < PAGE_COUNT; i++) s_ov[i] = mk_overlay(scr);
    lv_obj_t *o;

    /* HOME */
    o = s_ov[PAGE_HOME];
    h_gps = mk_chip(o, &lv_font_montserrat_14, LV_ALIGN_TOP_LEFT, 8, 8);
    h_spd = mk_chip(o, &lv_font_montserrat_14, LV_ALIGN_TOP_RIGHT, -8, 8);

    /* ROBOT */
    o = s_ov[PAGE_ROBOT];
    b_mode = mk_chip(o, &lv_font_montserrat_14, LV_ALIGN_TOP_LEFT, 8, 8);
    b_state = mk_chip(o, &lv_font_montserrat_14, LV_ALIGN_TOP_LEFT, 8, 38);
    for (int i = 0; i < 3; i++)
        b_line[i] = mk_label(o, &lv_font_montserrat_12, 0xDCE8FF, LV_ALIGN_TOP_LEFT, 10, 180 + i * 15, "");

    /* EXPLORER */
    o = s_ov[PAGE_EXPLORER];
    e_spd = mk_label(o, &lv_font_montserrat_36, COL_INK, LV_ALIGN_TOP_LEFT, 12, 4, "--");
    mk_label(o, &lv_font_montserrat_14, 0x8A6F3C, LV_ALIGN_TOP_LEFT, 14, 44, "km/h");
    e_alt = mk_label(o, &lv_font_montserrat_14, COL_INK, LV_ALIGN_TOP_LEFT, 12, 66, "");
    e_trip = mk_label(o, &lv_font_montserrat_14, COL_INK, LV_ALIGN_TOP_LEFT, 12, 86, "");
    mk_label(o, &lv_font_montserrat_14, 0xE0483C, LV_ALIGN_CENTER, 228 - 160, 49 - 120, "N");
    mk_label(o, &lv_font_montserrat_14, COL_INK, LV_ALIGN_CENTER, 263 - 160, 84 - 120, "E");
    mk_label(o, &lv_font_montserrat_14, COL_INK, LV_ALIGN_CENTER, 228 - 160, 119 - 120, "S");
    mk_label(o, &lv_font_montserrat_14, COL_INK, LV_ALIGN_CENTER, 193 - 160, 84 - 120, "W");
    e_head = mk_label(o, &lv_font_montserrat_14, COL_INK, LV_ALIGN_CENTER, 228 - 160, 149 - 120, "--");
    e_sat = mk_chip(o, &lv_font_montserrat_12, LV_ALIGN_TOP_RIGHT, -5, 5);
    e_coord = mk_label(o, &lv_font_montserrat_12, COL_INK, LV_ALIGN_CENTER, 230 - 160, 218 - 120, "");
    e_hint = mk_label(o, &lv_font_montserrat_12, 0xA98F5C, LV_ALIGN_CENTER, 230 - 160, 186 - 120, "");

    /* IMU WORLD */
    o = s_ov[PAGE_IMU];
    i_roll = mk_chip(o, &lv_font_montserrat_14, LV_ALIGN_TOP_LEFT, 8, 8);
    i_pitch = mk_chip(o, &lv_font_montserrat_14, LV_ALIGN_TOP_RIGHT, -8, 8);
    i_state = mk_chip(o, &lv_font_montserrat_14, LV_ALIGN_TOP_MID, 0, 8);

    /* GPS RADAR */
    o = s_ov[PAGE_RADAR];
    mk_label(o, &lv_font_montserrat_12, 0x8FD0FF, LV_ALIGN_CENTER, 104 - 160, 22 - 120, "N");
    r_fix = mk_chip(o, &lv_font_montserrat_14, LV_ALIGN_TOP_LEFT, 202, 8);
    skin(r_fix)->text = 0x0B1437;
    skin(r_fix)->bg_alpha = 255;
    for (int i = 0; i < 7; i++)
        r_row[i] = mk_label(o, &lv_font_montserrat_14, 0xDCE8FF, LV_ALIGN_TOP_LEFT, 206, 40 + i * 20, "");

    /* PIP'S EYE */
    o = s_ov[PAGE_CAMERA];
    v_title = mk_chip(o, &lv_font_montserrat_14, LV_ALIGN_TOP_LEFT, 8, 8);
    v_stat = mk_chip(o, &lv_font_montserrat_14, LV_ALIGN_TOP_RIGHT, -8, 8);
    v_hint = mk_label(o, &lv_font_montserrat_14, 0xDCE8FF, LV_ALIGN_TOP_LEFT, 20, 176, "");

    /* ABOUT */
    o = s_ov[PAGE_ABOUT];
    mk_label(o, &lv_font_montserrat_20, 0xFFFFFF, LV_ALIGN_TOP_LEFT, 12, 6, FW_NAME);
    static const char *keys[11] = {"Firmware", "Board", "Chip", "Display", "IMU", "GPS", "Camera", "UTC", "Uptime", "Memory", "Render"};
    for (int i = 0; i < 11; i++) {
        mk_label(o, &lv_font_montserrat_12, 0x9FB0D8, LV_ALIGN_TOP_LEFT, 12, 34 + i * 16, keys[i]);
        a_val[i] = mk_label(o, &lv_font_montserrat_12, 0xFFFFFF, LV_ALIGN_TOP_LEFT, 76, 34 + i * 16, "");
    }
    mk_label(o, &lv_font_montserrat_12, 0xFFC93C, LV_ALIGN_TOP_LEFT, 12, 214, "Hold button: calibrate motion axes");

    /* CALIBRATION */
    o = s_ov[PAGE_CAL];
    c_title = mk_label(o, &lv_font_montserrat_20, 0xFFFFFF, LV_ALIGN_TOP_MID, 0, 10, "");
    lv_obj_set_width(c_title, 300);
    lv_obj_set_style_text_align(c_title, LV_TEXT_ALIGN_CENTER, 0);
    mk_label(o, &lv_font_montserrat_12, 0xD8FFF8, LV_ALIGN_BOTTOM_RIGHT, -10, -8, "Press button to skip");

    /* speech bubble (home screen) */
    s_bubble = mk_label(scr, &lv_font_montserrat_14, COL_NAVY, LV_ALIGN_BOTTOM_RIGHT, -6, -(g2::H - 86), "");
    skin(s_bubble)->bg = 0xFFFFFF;
    skin(s_bubble)->bg_alpha = 240;
    skin(s_bubble)->radius = 12;
    lv_obj_set_style_pad_hor(s_bubble, 9, 0);
    lv_obj_set_style_pad_ver(s_bubble, 6, 0);
    lv_obj_set_style_max_width(s_bubble, 108, 0);
    lv_label_set_long_mode(s_bubble, LV_LABEL_LONG_MODE_WRAP);
    lv_obj_set_hidden(s_bubble, true);

    lv_obj_set_hidden(s_ov[s_page], false);
}

/* ------------------------------------------------------------------ */
/* text refresh (5 Hz)                                                 */
/* ------------------------------------------------------------------ */

static void fmt_dist(char *b, size_t n, float m)
{
    if (m < 1000.0f) snprintf(b, n, "%d m", (int)m);
    else snprintf(b, n, "%.2f km", m / 1000.0f);
}

static void refresh_text(void)
{
    char b[64], d[24];
    const GpsData &g = s_gps;
    const ImuData &m = s_imu;

    switch (s_page) {
    case PAGE_HOME:
        if (g.state == GPS_FIX_3D || g.state == GPS_FIX_2D)
            snprintf(b, sizeof b, LV_SYMBOL_GPS "  %s fix  %d sats", g.state == GPS_FIX_3D ? "3D" : "2D", g.num_sv);
        else if (g.state == GPS_SEARCHING) snprintf(b, sizeof b, LV_SYMBOL_GPS "  Searching  %d", g.num_sv);
        else snprintf(b, sizeof b, LV_SYMBOL_WARNING "  %s", state_name(g.state));
        set_txt(h_gps, b);
        set_col(h_gps, state_colour(g.state));
        if (g.pos_valid) snprintf(b, sizeof b, "%.1f km/h", g.speed_mps * 3.6f);
        else snprintf(b, sizeof b, "-- km/h");
        set_txt(h_spd, b);
        break;

    case PAGE_ROBOT: {
        const RobotState &r = s_robot;
        snprintf(b, sizeof b, "%s  %s", r.drive.armed ? LV_SYMBOL_PLAY : LV_SYMBOL_PAUSE, robot_mode_name(r.mode));
        set_txt(b_mode, b);
        set_col(b_mode, r.drive.armed ? 0xFFB23E : 0xFFFFFF);
        if (r.drive.fault != DF_NONE) snprintf(b, sizeof b, LV_SYMBOL_WARNING "  %s", drive_fault_name(r.drive.fault));
        else snprintf(b, sizeof b, "%.39s", r.mode == RM_IDLE ? "resting" : r.note);
        set_txt(b_state, b);
        set_col(b_state, r.drive.fault != DF_NONE ? 0xFF7A7A : (r.blocked && r.mode != RM_IDLE ? 0xFFD54A : 0x8CFFB0));
        if (s_net.started) snprintf(b, sizeof b, LV_SYMBOL_WIFI " %s  key %s", s_net.ssid, NET_AP_PASSWORD);
        else snprintf(b, sizeof b, LV_SYMBOL_WIFI " off");
        set_txt(b_line[0], b);
        snprintf(b, sizeof b, "http://%s  %s", s_net.started ? s_net.ip : "-", r.link ? "phone linked" : (s_net.clients ? "phone joined" : "no phone"));
        set_txt(b_line[1], b);
        set_col(b_line[1], r.link ? 0x8CFFB0 : 0xDCE8FF);
        snprintf(b, sizeof b, "wheels: %s%s", r.drive.backend ? r.drive.backend : "?", r.drive.simulated ? " (virtual)" : (r.drive.backend_ready ? "" : " missing"));
        set_txt(b_line[2], b);
        set_col(b_line[2], r.drive.simulated ? 0xFFD54A : 0xDCE8FF);
        break;
    }

    case PAGE_EXPLORER:
        if (g.pos_valid) snprintf(b, sizeof b, "%.1f", g.speed_mps * 3.6f); else snprintf(b, sizeof b, "--");
        set_txt(e_spd, b);
        if (g.alt_valid) snprintf(b, sizeof b, LV_SYMBOL_UP "  %d m", (int)lroundf(g.alt_m)); else snprintf(b, sizeof b, LV_SYMBOL_UP "  -- m");
        set_txt(e_alt, b);
        fmt_dist(d, sizeof d, g.trip_m);
        snprintf(b, sizeof b, "Trip  %s", d);
        set_txt(e_trip, b);
        if (g.course_valid) {
            static const char *w[8] = {"N", "NE", "E", "SE", "S", "SW", "W", "NW"};
            int deg = ((int)lroundf(g.course_deg) % 360 + 360) % 360;
            snprintf(b, sizeof b, "%s  %d\xC2\xB0", w[((deg + 22) / 45) % 8], deg);
        } else snprintf(b, sizeof b, "%s", g.pos_valid ? "standing still" : "--");
        set_txt(e_head, b);
        snprintf(b, sizeof b, "%d sats  %s", g.num_sv, state_name(g.state));
        set_txt(e_sat, b);
        set_col(e_sat, state_colour(g.state));
        if (g.pos_valid)
            snprintf(b, sizeof b, "%.5f %c  %.5f %c", fabs(g.lat), g.lat >= 0 ? 'N' : 'S', fabs(g.lon), g.lon >= 0 ? 'E' : 'W');
        else if (g.has_last) /* clearly marked as the last known position */
            snprintf(b, sizeof b, "last %.4f %c %.4f %c", fabs(g.lat), g.lat >= 0 ? 'N' : 'S', fabs(g.lon), g.lon >= 0 ? 'E' : 'W');
        else snprintf(b, sizeof b, "%s", g.state == GPS_NO_DATA ? "GPS not answering" : "Waiting for a GPS fix");
        set_txt(e_coord, b);
        set_txt(e_hint, s_trail_n >= 2 ? "" : "Move to draw your trail");
        break;

    case PAGE_IMU:
        if (m.ok) {
            snprintf(b, sizeof b, "Roll  %+d\xC2\xB0", (int)lroundf(m.lean_deg));
            set_txt(i_roll, b);
            snprintf(b, sizeof b, "Pitch  %+d\xC2\xB0", (int)lroundf(s_pip.pitch_rel));
            set_txt(i_pitch, b);
            const char *s = m.gyro_dps > 230 ? "Spinning!" : (m.jolt_g > 0.6f ? "Shake!" : (m.still_s > 0.4f ? "Steady" : "Moving"));
            set_txt(i_state, s);
            set_col(i_state, m.still_s > 0.4f ? 0x8CFFB0 : 0xFFD54A);
        } else {
            set_txt(i_roll, "Roll  --");
            set_txt(i_pitch, "Pitch  --");
            set_txt(i_state, LV_SYMBOL_WARNING "  IMU offline");
            set_col(i_state, 0xFF7A7A);
        }
        break;

    case PAGE_RADAR:
        set_txt(r_fix, state_name(g.state));
        skin(r_fix)->bg = state_colour(g.state);
        if (g.sat_fresh) snprintf(b, sizeof b, "Sats  %d / %d", g.sat_used, g.sat_n);
        else if (g.state != GPS_NO_DATA) snprintf(b, sizeof b, "Sats  %d", g.num_sv);
        else snprintf(b, sizeof b, "Sats  --");
        set_txt(r_row[0], b);
        if (g.pos_valid) snprintf(b, sizeof b, "%.1f km/h", g.speed_mps * 3.6f); else snprintf(b, sizeof b, "-- km/h");
        set_txt(r_row[1], b);
        if (g.alt_valid) snprintf(b, sizeof b, "Alt  %d m", (int)lroundf(g.alt_m)); else snprintf(b, sizeof b, "Alt  --");
        set_txt(r_row[2], b);
        if (g.pos_valid) {
            snprintf(b, sizeof b, "%.5f %c", fabs(g.lat), g.lat >= 0 ? 'N' : 'S');
            set_txt(r_row[3], b);
            snprintf(b, sizeof b, "%.5f %c", fabs(g.lon), g.lon >= 0 ? 'E' : 'W');
            set_txt(r_row[4], b);
            snprintf(b, sizeof b, "Acc  %.1f m", g.hacc_m);
            set_txt(r_row[5], b);
        } else {
            set_txt(r_row[3], "Lat  --");
            set_txt(r_row[4], "Lon  --");
            set_txt(r_row[5], "Acc  --");
        }
        if (g.state != GPS_NO_DATA && g.pdop > 0 && g.pdop < 99) snprintf(b, sizeof b, "DOP  %.1f", g.pdop);
        else snprintf(b, sizeof b, "DOP  --");
        set_txt(r_row[6], b);
        break;

    case PAGE_CAMERA:
        set_txt(v_title, LV_SYMBOL_EYE_OPEN "  Pip's eye");
        if (s_cam.ok) {
            snprintf(b, sizeof b, "OV%04x  %.0f fps", s_cam.pid, s_cam.fps);
            set_txt(v_stat, b);
            set_col(v_stat, 0x8CFFB0);
            set_txt(v_hint, "");
        } else if (s_cam.pid) {
            set_txt(v_stat, "waking up...");
            set_col(v_stat, 0xFFD54A);
            set_txt(v_hint, "");
        } else {
            set_txt(v_stat, LV_SYMBOL_WARNING "  no camera");
            set_col(v_stat, 0xFF7A7A);
            set_txt(v_hint, "I can't find my eye.\nIs the camera ribbon plugged in?");
        }
        break;

    case PAGE_ABOUT: {
        esp_chip_info_t ci;
        esp_chip_info(&ci);
        set_txt(a_val[0], "v" FW_VERSION "  (" __DATE__ ")");
        set_txt(a_val[1], "Waveshare ESP32-S3-LCD-2");
        snprintf(b, sizeof b, "ESP32-S3 v%d.%d, %d cores", ci.revision / 100, ci.revision % 100, ci.cores);
        set_txt(a_val[2], b);
        snprintf(b, sizeof b, "ST7789 320x240, LVGL %d.%d.%d", lv_version_major(), lv_version_minor(), lv_version_patch());
        set_txt(a_val[3], b);
        if (!m.ok) snprintf(b, sizeof b, "QMI8658 not found");
        else snprintf(b, sizeof b, "QMI8658 ok, %s", m.axes_cal ? "calibrated" : "default axes");
        set_txt(a_val[4], b);
        set_col(a_val[4], m.ok ? 0x8CFFB0 : 0xFF7A7A);
        if (g.state == GPS_NO_DATA) snprintf(b, sizeof b, "%s", g.bytes ? "no UBX frames" : "no data on UART");
        else snprintf(b, sizeof b, "UBX %.0f Hz, %s", g.rate_hz, state_name(g.state));
        set_txt(a_val[5], b);
        set_col(a_val[5], state_colour(g.state));
        if (s_cam.pid == 0) snprintf(b, sizeof b, "not found");
        else if (s_cam.enabled) snprintf(b, sizeof b, "OV%04x, %.0f fps", s_cam.pid, s_cam.fps);
        else snprintf(b, sizeof b, "OV%04x ready", s_cam.pid);
        set_txt(a_val[6], b);
        set_col(a_val[6], s_cam.pid ? 0x8CFFB0 : 0xFF7A7A);
        if (g.time_valid) snprintf(b, sizeof b, "%02d:%02d:%02d", g.hour, g.min, g.sec); else snprintf(b, sizeof b, "--");
        set_txt(a_val[7], b);
        uint32_t s = (uint32_t)(esp_timer_get_time() / 1000000);
        snprintf(b, sizeof b, "%ud %02u:%02u:%02u", (unsigned)(s / 86400), (unsigned)(s / 3600 % 24), (unsigned)(s / 60 % 60), (unsigned)(s % 60));
        set_txt(a_val[8], b);
        snprintf(b, sizeof b, "%uk free, %uk lowest", (unsigned)(esp_get_free_heap_size() / 1024),
                 (unsigned)(esp_get_minimum_free_heap_size() / 1024));
        set_txt(a_val[9], b);
        snprintf(b, sizeof b, "%d fps, %d ms/frame", (int)lroundf(s_fps), (int)lroundf(s_render_ms));
        set_txt(a_val[10], b);
        break;
    }

    case PAGE_CAL:
        if (s_cal_step == 0) set_txt(c_title, "Lay me flat on a table,\nscreen facing up");
        else if (s_cal_step == 1) set_txt(c_title, "Now stand me upright,\nlike a picture frame");
        else if (s_cal_step == 2) set_txt(c_title, "Got it! Thank you!");
        else set_txt(c_title, s_imu.ok ? "That didn't work.\nTry again from About." : "I can't find my\nmotion sensor");
        break;
    }
}

/* ------------------------------------------------------------------ */
/* navigation                                                          */
/* ------------------------------------------------------------------ */

static void go(int page)
{
    if (s_trans >= 0 || page == s_page) return;
    s_next = page;
    s_trans = 0;
}

static void cal_begin(void)
{
    s_cal_step = 0;
    s_cal_prog = 0;
    s_cal_timer = 0;
    go(PAGE_CAL);
}

static void cal_update(float dt)
{
    const ImuData &m = s_imu;
    if (s_cal_step >= 2) {
        s_cal_timer -= dt;
        if (s_cal_timer <= 0) go(PAGE_HOME);
        return;
    }
    if (!m.ok) { s_cal_step = 3; s_cal_timer = 2.5f; return; }
    s_cal_timer += dt; /* time on this step: give the user a moment to read */
    bool still = m.still_s > 0.3f && s_cal_timer > 2.5f;
    if (s_cal_step == 0) {
        s_cal_prog = still ? s_cal_prog + dt / 1.6f : 0.0f;
        if (s_cal_prog >= 1.0f) {
            memcpy(s_cal_v1, m.up_sensor, sizeof s_cal_v1);
            s_cal_step = 1;
            s_cal_prog = 0;
            s_cal_timer = 0;
        }
    } else {
        float dot = s_cal_v1[0] * m.up_sensor[0] + s_cal_v1[1] * m.up_sensor[1] + s_cal_v1[2] * m.up_sensor[2];
        bool pose = fabsf(dot) < 0.5f; /* at least 60 degrees away from the flat pose */
        s_cal_prog = (still && pose) ? s_cal_prog + dt / 1.6f : 0.0f;
        if (s_cal_prog >= 1.0f) {
            bool ok = imu_set_axes_from_poses(s_cal_v1, m.up_sensor);
            s_cal_step = ok ? 2 : 3;
            s_cal_timer = 2.0f;
            s_pip.recenter();
        }
    }
}

static void on_short_press(void)
{
    if (s_page == PAGE_CAL) {
        imu_accept_default_axes();
        go(PAGE_HOME);
    } else {
        go((s_page + 1) % PAGE_USER_COUNT);
    }
}

static void on_long_press(void)
{
    switch (s_page) {
    case PAGE_HOME:
    case PAGE_IMU:
        s_pip.recenter();
        s_pip.say("Centered!", 1.6f);
        break;
    case PAGE_ROBOT: /* the button on the robot itself is a stop button */
        brain_estop();
        s_pip.say("Stopped!", 1.6f);
        break;
    case PAGE_EXPLORER:
        gps_trip_reset();
        s_pip.say("New adventure!", 2.0f);
        break;
    case PAGE_CAMERA: camera_rotate_view(); break; /* turn the picture a quarter turn */
    case PAGE_ABOUT: cal_begin(); break;
    default: break;
    }
}

/* ------------------------------------------------------------------ */
/* the frame                                                           */
/* ------------------------------------------------------------------ */

/* ---- serial diagnostics ---- */
static bool s_force_vision = false;

static void i2c_scan(void)
{
    char line[160];
    int n = snprintf(line, sizeof line, "I2C devices:");
    i2c_master_bus_handle_t bus = board_i2c_bus();
    for (int a = 0x08; a < 0x78 && bus; a++)
        if (i2c_master_probe(bus, a, 10) == ESP_OK && n < (int)sizeof line - 8) n += snprintf(line + n, sizeof line - n, " 0x%02X", a);
    printf("%s\n", line);
}

/* The 80x60 picture the perception works on, as hex, plus what it concluded. */
static void dump_thumb_task(void *)
{
    const int bytes = VIS_W * VIS_H * 3;
    uint8_t *rgb = (uint8_t *)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
    if (rgb) {
        camera_request(CAM_USER_VISION_UI, true);
        vTaskDelay(pdMS_TO_TICKS(1200)); /* sensor wake-up, exposure, a few frames of smoothing */
        VisionState v;
        vision_get(&v);
        if (vision_copy_thumb(rgb, bytes) == bytes && v.active) {
            printf("THUMB BEGIN %d %d\n", VIS_W, VIS_H);
            for (int y = 0; y < VIS_H; y++) {
                char line[VIS_W * 6 + 2];
                for (int i = 0; i < VIS_W * 3; i++) sprintf(line + i * 2, "%02x", rgb[y * VIS_W * 3 + i]);
                printf("%s\n", line);
                if ((y & 7) == 7) vTaskDelay(1);
            }
            printf("THUMB END\n");
            printf("VISROWS");
            for (int x = 0; x < VIS_W; x++) printf(" %d", v.floor.free_rows[x]);
            printf("\n");
            printf("VIS conf=%.2f free=%.2f dir=%.2f blocked=%d nose=%d luma=%d contrast=%d dark=%d blind=%d flow=%.2f,%.2f yaw=%.1f exp=%.2f motion=%.1f fps=%.1f ms=%.1f (grid %.1f floor %.1f motion %.1f target %.1f)\n",
                   v.floor.conf, v.floor.center_free_m, v.floor.best_dir, v.floor.blocked, v.floor.nose_blocked, v.mean_luma,
                   v.contrast, v.dark, v.blind, v.flow_x, v.flow_y, v.visual_yaw_dps, v.expansion_per_s, v.motion, v.fps, v.proc_ms,
                   v.stage_ms[0], v.stage_ms[1], v.stage_ms[2], v.stage_ms[3]);
        } else {
            printf("THUMB FAILED active=%d\n", v.active);
        }
        heap_caps_free(rgb);
    }
    vTaskDelete(NULL);
}
static void dump_thumb_start(void) { xTaskCreatePinnedToCore(dump_thumb_task, "thumb", 6144, NULL, 2, NULL, 0); }

/* LVGL renders into s_ui only; nothing is sent to the panel from here. */
static void flush_cb(lv_display_t *disp, const lv_area_t *, uint8_t *) { lv_display_flush_ready(disp); }

/* Blend one LVGL widget over the stage: optional pill, then its text. */
static void compose(lv_obj_t *o, int fade)
{
    const Skin *k = skin(o);
    if (!k || fade <= 0 || lv_obj_is_hidden(o)) return;
    lv_area_t a;
    lv_obj_get_coords(o, &a);
    const int w = a.x2 - a.x1 + 1, h = a.y2 - a.y1 + 1;
    if (w <= 2 || h <= 2) return;
    if (k->bg_alpha && lv_label_get_text(o)[0])
        g2::rbox(a.x1 + w * 0.5f, a.y1 + h * 0.5f, w * 0.5f, h * 0.5f, k->radius, 0, k->bg, k->bg, k->bg_alpha * fade / 255);
    g2::coverage(s_ui, a.x1, a.y1, a.x2, a.y2, k->text, fade);
}

static void compose_children(lv_obj_t *parent, int fade)
{
    const uint32_t n = lv_obj_get_child_count(parent);
    for (uint32_t i = 0; i < n; i++) compose(lv_obj_get_child(parent, i), fade);
}

static void log_health(void)
{
    int text_px = 0; /* pixels of text currently in LVGL's coverage plane (sanity figure) */
    for (int i = 0; i < g2::W * g2::H; i += 4) text_px += s_ui[i] > 127; /* every 4th pixel */
    ESP_LOGI(TAG, "page=%d fps=%.1f draw=%.1fms lvgl=%.1fms spi-wait=%.1fms sent=%.0f%% text=%d cam=%04x@%.0ffps heap=%u min=%u largest=%u psram=%uk "
                  "stack(lvgl/imu/gps/drive/brain/cam)=%u/%u/%u/%u/%u/%u imu=%d gps=%s sv=%d robot=%s/%s vis=%.0ffps,%.1fms wifi=%d",
             s_page + 1, s_fps, s_render_ms, s_refr_ms, s_wait_ms, s_dirty_pct, text_px, s_cam.pid, s_cam.fps,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL), (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024),
             (unsigned)uxTaskGetStackHighWaterMark(NULL), (unsigned)imu_stack_free(), (unsigned)gps_stack_free(),
             (unsigned)drive_stack_free(), (unsigned)brain_stack_free(), (unsigned)camera_stack_free(),
             (int)s_imu.ok, state_name(s_gps.state), s_gps.num_sv, robot_mode_name(s_robot.mode), s_robot.drive.backend ? s_robot.drive.backend : "?",
             s_vis.fps, s_vis.proc_ms, s_net.clients);
}

static void frame_cb(lv_timer_t *)
{
    static int64_t last_us = 0;
    static float text_t = 0, log_t = 0, btn_t = 0, trail_t = 0, stat_t = 0;
    static bool btn_was = false, btn_long = false, prev_fix = false, boot_cal_checked = false;

    int64_t now = esp_timer_get_time();
    float dt = last_us ? (float)(now - last_us) * 1e-6f : 0.033f;
    last_us = now;
    if (dt > 0.001f) s_fps += (1.0f / dt - s_fps) * 0.05f;
    if (dt > 0.06f) dt = 0.06f;
    s_t += dt;

    /* USB console keys (diagnostics): 1-5 = screen, n = next, c = calibrate */
    char key;
    if (read(STDIN_FILENO, &key, 1) == 1) {
        if (key >= '1' && key < '1' + PAGE_USER_COUNT) go(key - '1');
        else if (key == 'r') camera_rotate_view();
        else if (key == 'm') camera_toggle_mirror();
        else if (key == 'n') on_short_press();
        else if (key == 'c') cal_begin();
        else if (key == 't') selftest_start();
        else if (key == 'F') dump_thumb_start();
        else if (key == 'i') i2c_scan();
        else if (key == 'x') brain_estop();
        else if (key == 'V') s_force_vision = !s_force_vision;
    }

    imu_get(&s_imu);
    gps_get(&s_gps);
    /* the camera only runs while its screen is (about to be) shown */
    const bool cam_page = s_page == PAGE_CAMERA || (s_trans >= 0 && s_next == PAGE_CAMERA);
    camera_request(CAM_USER_SCREEN, cam_page);
    camera_request(CAM_USER_VISION_UI, cam_page || s_force_vision); /* show what the robot perceives */
    camera_info(&s_cam);
    brain_get(&s_robot);
    vision_get(&s_vis);

    /* button: short = next screen, long = screen action */
    bool down = board_button_down();
    if (down) {
        btn_t += dt;
        if (btn_t > 0.7f && !btn_long) { btn_long = true; on_long_press(); }
    } else {
        if (btn_was && !btn_long && btn_t > 0.03f) on_short_press();
        btn_t = 0;
        btn_long = false;
    }
    btn_was = down;

    /* first boot: learn how the IMU sits relative to the screen */
    if (!boot_cal_checked && s_t > 2.0f) {
        boot_cal_checked = true;
        if (s_imu.ok && !imu_axes_decided()) cal_begin();
    }
    if (s_page == PAGE_CAL && s_trans < 0) cal_update(dt);

    /* character */
    PipInput in = {};
    in.imu_ok = s_imu.ok;
    in.lean_deg = s_imu.lean_deg;
    in.pitch_deg = s_imu.pitch_deg;
    in.gyro_dps = s_imu.gyro_dps;
    in.jolt_g = s_imu.jolt_g;
    in.still_s = s_imu.still_s;
    in.gps_state = s_gps.state;
    in.walk = (s_gps.pos_valid && s_gps.speed_mps > 0.5f) ? fminf(1.0f, s_gps.speed_mps / 2.0f) : 0.0f;
    in.fix_event = s_gps.pos_valid && !prev_fix;
    in.lost_event = !s_gps.pos_valid && prev_fix;
    prev_fix = s_gps.pos_valid;
    /* the robot's life drives the face: legs walk with the wheels, eyes go
     * where the attention is, worry when something is in the way */
    static uint32_t say_seq = 0;
    if (s_robot.mode != RM_IDLE) {
        const float spd = fabsf(s_robot.drive.v_cmd) + 0.5f * fabsf(s_robot.drive.w_cmd);
        if (spd > 0.03f) in.walk = fminf(1.0f, 0.25f + spd * 1.5f);
        in.gaze_on = s_robot.vis_ok || fabsf(s_robot.drive.w_cmd) > 0.05f;
        /* the LCD faces backwards on the rover: the robot's right is the screen's left */
        in.gaze_x = -(s_robot.vis_ok ? s_robot.gaze_x : -s_robot.drive.w_cmd * 1.5f);
        in.worry = s_robot.worried;
        in.cheer = s_robot.happy;
    }
    if (s_robot.say_seq != say_seq) {
        say_seq = s_robot.say_seq;
        snprintf(s_say, sizeof s_say, "%.39s", s_robot.say);
        if (s_say[0]) s_pip.say(s_say, 2.6f);
    }
    s_pip.update(dt, in);

    if (s_page == PAGE_EXPLORER) {
        trail_t -= dt;
        if (trail_t <= 0) { trail_t = 0.5f; s_trail_n = gps_trail(s_trail, 240); }
    }

    /* transition: iris closes on the old screen, opens on the new one */
    bool force_text = false;
    if (s_trans >= 0) {
        float prev = s_trans;
        s_trans += dt / 0.5f;
        if (prev < 0.5f && s_trans >= 0.5f) {
            lv_obj_set_hidden(s_ov[s_page], true);
            s_page = s_next;
            lv_obj_set_hidden(s_ov[s_page], false);
            trail_t = 0;
            stat_t = 4.0f;
            force_text = true;
        }
        if (s_trans >= 1.0f) s_trans = -1.0f;
    }

    /* widget content first, so it is part of this frame */
    bool bubble = (s_page == PAGE_HOME || s_page == PAGE_ROBOT) && s_trans < 0 && s_pip.speech;
    if (bubble) {
        set_txt(s_bubble, s_pip.speech);
        lv_obj_set_hidden(s_bubble, false);
    } else if (!lv_obj_is_hidden(s_bubble)) {
        lv_obj_set_hidden(s_bubble, true);
    }
    text_t -= dt;
    if (text_t <= 0 || force_text) { text_t = 0.2f; net_get(&s_net); refresh_text(); }

    /* 1. LVGL brings its coverage plane up to date (only what changed) */
    int64_t l0 = esp_timer_get_time();
    lv_refr_now(NULL);
    int64_t r0 = esp_timer_get_time();
    s_refr_ms += ((float)(r0 - l0) * 1e-3f - s_refr_ms) * 0.05f;

    /* 2. The frame is drawn and sent as two bands. While the SPI bus clocks out
     *    one band by DMA, the other one is being drawn, so sending costs almost
     *    no frame time. A band is only repainted after its own previous
     *    transfer has finished (each push waits for the bus to be idle). */
    static const int BAND[2][2] = {{0, 127}, {128, g2::H - 1}};
    const float iris_k = s_trans >= 0 ? fabsf(2.0f * s_trans - 1.0f) : 1.0f;
    const int fade = (int)(255 * iris_k * iris_k); /* widgets fade with the iris wipe */
    int64_t wait_us = 0;
    float sent = 0;
    const uint16_t *cam = (s_page == PAGE_CAMERA) ? camera_pin() : NULL;
    for (int b = 0; b < 2; b++) {
        g2::band(BAND[b][0], BAND[b][1]);

        /* stage (scene state advances only once per frame: dt = 0 for the second band) */
        SceneCtx c = {s_t, b == 0 ? dt : 0.0f, &s_imu, &s_gps, &s_pip, s_trail, s_trail_n, s_cal_step, s_cal_prog, cam, &s_cam, &s_robot, &s_vis};
        scene_render(s_page, c);
        scene_page_dots(s_page);
        if (s_trans >= 0) g2::iris(160, 120, 205.0f * iris_k * iris_k, 0x0B1437);

        /* widgets: chip backgrounds + tinted text coverage */
        compose_children(s_ov[s_page], fade);
        if (bubble) compose(s_bubble, 255);

        /* send only the rows that differ from the previous frame */
        int y0, y1;
        if (g2::dirty(BAND[b][0], BAND[b][1], &y0, &y1)) {
            const int64_t w0 = esp_timer_get_time();
            board_lcd_wait();
            wait_us += esp_timer_get_time() - w0;
            board_lcd_push(s_fb, y0, y1);
            sent += (float)(y1 - y0 + 1) * (100.0f / g2::H);
        }
    }
    g2::band(0, g2::H - 1);
    camera_unpin(cam);
    s_render_ms += ((float)(esp_timer_get_time() - r0 - wait_us) * 1e-3f - s_render_ms) * 0.05f;
    s_wait_ms += ((float)wait_us * 1e-3f - s_wait_ms) * 0.05f;
    s_dirty_pct += (sent - s_dirty_pct) * 0.05f;

    /* health log: every 10 s, and once 4 s after each screen change */
    log_t += dt;
    if (stat_t > 0) {
        stat_t -= dt;
        if (stat_t <= 0) { log_t = 0; log_health(); }
    }
    if (log_t > 10.0f) {
        log_t = 0;
        log_health();
    }
}

void ui_start(void)
{
    g2::bind(s_fb);
    const size_t ui_bytes = (size_t)g2::W * g2::H;
    s_ui = (uint8_t *)heap_caps_aligned_alloc(4, ui_bytes, MALLOC_CAP_SPIRAM);
    if (!s_ui) s_ui = (uint8_t *)heap_caps_aligned_alloc(4, ui_bytes, MALLOC_CAP_INTERNAL); /* board without PSRAM */
    if (!s_ui) {
        ESP_LOGE(TAG, "no memory for the text plane");
        return;
    }
    memset(s_ui, 0, ui_bytes);

    /* LVGL display: 8-bit luminance, direct mode, rendering into the coverage
     * plane. White text on a black screen = coverage 0..255. */
    lv_display_t *disp = lv_display_create(g2::W, g2::H);
    lv_display_set_color_format(disp, LV_COLOR_FORMAT_L8);
    lv_display_set_buffers(disp, s_ui, NULL, ui_bytes, LV_DISPLAY_RENDER_MODE_DIRECT);
    lv_display_set_flush_cb(disp, flush_cb);

    build();
    refresh_text();
    lv_timer_create(frame_cb, 30, NULL);
}
