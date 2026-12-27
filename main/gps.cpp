#include "gps.h"
#include "board.h"
#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "gps";

#define TRAIL_MAX 240

static SemaphoreHandle_t s_mux;
static TaskHandle_t s_task;
static GpsData s_d;                 /* guarded by s_mux */
static float s_trail[TRAIL_MAX * 2];
static int s_trail_n = 0;

/* task-private state */
static uint32_t s_last_frame_ms = 0, s_last_pvt_ms = 0, s_last_fix_ms = 0, s_last_sat_ms = 0;
static bool s_had_fix = false, s_fix_now = false, s_have_anchor = false, s_have_origin = false;
static double s_anchor_lat, s_anchor_lon, s_origin_lat, s_origin_lon;
static uint8_t s_fix_type = 0;

static inline uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static inline uint16_t u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static inline uint32_t u32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static inline int32_t i32(const uint8_t *p) { return (int32_t)u32(p); }

/* metres east/north of (lat0,lon0); fine for trail-sized distances */
static void enu(double lat0, double lon0, double lat, double lon, float *e, float *n)
{
    const double R = 6371000.0, D = 0.017453292519943295;
    *n = (float)((lat - lat0) * D * R);
    *e = (float)((lon - lon0) * D * R * cos(lat0 * D));
}

static void trail_push(float e, float n)
{
    if (s_trail_n >= TRAIL_MAX) { /* full: keep every other point so the whole journey stays */
        for (int i = 0; i < TRAIL_MAX / 2; i++) {
            s_trail[i * 2] = s_trail[i * 4];
            s_trail[i * 2 + 1] = s_trail[i * 4 + 1];
        }
        s_trail_n = TRAIL_MAX / 2;
    }
    s_trail[s_trail_n * 2] = e;
    s_trail[s_trail_n * 2 + 1] = n;
    s_trail_n++;
}

static void on_nav_pvt(const uint8_t *p)
{
    uint32_t t = now_ms();
    uint8_t valid = p[11], fix = p[20], flags = p[21];
    bool fix_ok = (flags & 0x01) && (fix == 2 || fix == 3 || fix == 4);
    double lat = i32(p + 28) * 1e-7, lon = i32(p + 24) * 1e-7;
    float hacc = u32(p + 40) * 0.001f;
    float speed = i32(p + 60) * 0.001f;

    xSemaphoreTake(s_mux, portMAX_DELAY);
    if (s_last_pvt_ms) {
        float hz = 1000.0f / (float)(t - s_last_pvt_ms + 1);
        s_d.rate_hz = s_d.rate_hz > 0.1f ? s_d.rate_hz + (hz - s_d.rate_hz) * 0.1f : hz;
    }
    s_last_pvt_ms = t;
    s_fix_now = fix_ok;
    s_fix_type = fix;
    s_d.num_sv = p[23];
    s_d.pdop = u16(p + 76) * 0.01f;
    s_d.time_valid = (valid & 0x02) != 0;
    s_d.hour = p[8];
    s_d.min = p[9];
    s_d.sec = p[10];
    if (fix_ok) {
        s_last_fix_ms = t;
        s_had_fix = true;
        s_d.has_last = true;
        s_d.lat = lat;
        s_d.lon = lon;
        s_d.alt_m = i32(p + 36) * 0.001f;   /* height above mean sea level */
        s_d.speed_mps = speed;
        s_d.course_deg = i32(p + 64) * 1e-5f;
        s_d.hacc_m = hacc;

        /* adventure counter + breadcrumb trail */
        if (hacc < 30.0f) {
            if (!s_have_origin) {
                s_have_origin = true;
                s_origin_lat = lat;
                s_origin_lon = lon;
                trail_push(0, 0);
            }
            if (!s_have_anchor) {
                s_have_anchor = true;
                s_anchor_lat = lat;
                s_anchor_lon = lon;
            } else {
                float e, n;
                enu(s_anchor_lat, s_anchor_lon, lat, lon, &e, &n);
                float d = sqrtf(e * e + n * n);
                float thr = hacc * 0.7f > 3.0f ? hacc * 0.7f : 3.0f;
                if (d > 500.0f) { /* implausible jump: re-anchor, add nothing */
                    s_anchor_lat = lat;
                    s_anchor_lon = lon;
                } else if (d > thr && speed > 0.4f) {
                    s_d.trip_m += d;
                    s_anchor_lat = lat;
                    s_anchor_lon = lon;
                    enu(s_origin_lat, s_origin_lon, lat, lon, &e, &n);
                    trail_push(e, n);
                }
            }
        }
    } else {
        s_have_anchor = false; /* do not bridge gaps in the fix */
    }
    xSemaphoreGive(s_mux);
}

static void on_nav_sat(const uint8_t *p, int len)
{
    int n = p[5];
    if (8 + n * 12 > len) n = (len - 8) / 12;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    int k = 0, used = 0;
    for (int i = 0; i < n; i++) {
        const uint8_t *s = p + 8 + i * 12;
        bool u = (u32(s + 8) & 0x08) != 0;
        if (u) used++;
        if (s[2] == 0 && !u) continue; /* not tracked at all */
        if (k < 40) {
            s_d.sats[k].gnss = s[0];
            s_d.sats[k].sv = s[1];
            s_d.sats[k].cno = s[2];
            s_d.sats[k].elev = (int8_t)s[3];
            s_d.sats[k].azim = (int16_t)u16(s + 4);
            s_d.sats[k].used = u;
            k++;
        }
    }
    s_d.sat_n = (uint8_t)k;
    s_d.sat_used = (uint8_t)used;
    s_last_sat_ms = now_ms();
    xSemaphoreGive(s_mux);
}

#if GPS_REQUEST_NAV_SAT
/* UBX-CFG-VALSET, RAM layer: CFG-MSGOUT-UBX_NAV_SAT_UART1 (0x20910016) = every 5th epoch */
static void request_nav_sat(void)
{
    const uint8_t m[] = {0xB5, 0x62, 0x06, 0x8A, 9, 0, /* payload: */ 0x00, 0x01, 0x00, 0x00, 0x16, 0x00, 0x91, 0x20, 5};
    uint8_t out[sizeof m + 2];
    memcpy(out, m, sizeof m);
    uint8_t a = 0, b = 0;
    for (size_t i = 2; i < sizeof m; i++) { a += m[i]; b += a; }
    out[sizeof m] = a;
    out[sizeof m + 1] = b;
    uart_write_bytes(GPS_UART, out, sizeof out);
    ESP_LOGI(TAG, "asked receiver for UBX-NAV-SAT (RAM only)");
}
#endif

static void gps_task(void *)
{
    static uint8_t pl[800];
    uint8_t rx[256];
    int st = 0, cls = 0, id = 0, len = 0, idx = 0;
    uint8_t ca = 0, cb = 0;
    uint32_t frames = 0, bytes = 0, ckerr = 0;
    int sat_requests = 0;
    uint32_t next_sat_req = 3000;

    for (;;) {
        int n = uart_read_bytes(GPS_UART, rx, sizeof rx, pdMS_TO_TICKS(20));
        for (int i = 0; i < n; i++) {
            uint8_t c = rx[i];
            switch (st) {
            case 0: if (c == 0xB5) st = 1; break;
            case 1: st = (c == 0x62) ? 2 : (c == 0xB5 ? 1 : 0); break;
            case 2: cls = c; ca = c; cb = c; st = 3; break;
            case 3: id = c; ca += c; cb += ca; st = 4; break;
            case 4: len = c; ca += c; cb += ca; st = 5; break;
            case 5: len |= c << 8; ca += c; cb += ca; idx = 0; st = len ? 6 : 7; break;
            case 6:
                if (idx < (int)sizeof pl) pl[idx] = c;
                idx++;
                ca += c; cb += ca;
                if (idx >= len) st = 7;
                break;
            case 7: st = (c == ca) ? 8 : 0; if (st == 0) ckerr++; break;
            case 8:
                st = 0;
                if (c != cb) { ckerr++; break; }
                frames++;
                s_last_frame_ms = now_ms();
                if (len <= (int)sizeof pl) {
                    if (cls == 0x01 && id == 0x07 && len >= 92) on_nav_pvt(pl);
                    else if (cls == 0x01 && id == 0x35 && len >= 8) on_nav_sat(pl, len);
                }
                break;
            }
        }
        if (n > 0) bytes += n;

        uint32_t t = now_ms();
#if GPS_REQUEST_NAV_SAT
        if (frames > 0 && sat_requests < 3 && t > next_sat_req && (s_last_sat_ms == 0 || t - s_last_sat_ms > 8000)) {
            request_nav_sat();
            sat_requests++;
            next_sat_req = t + 10000;
        }
#else
        (void)sat_requests; (void)next_sat_req;
#endif

        /* publish derived state */
        xSemaphoreTake(s_mux, portMAX_DELAY);
        bool talking = s_last_frame_ms && (t - s_last_frame_ms < 3000);
        bool pvt_fresh = s_last_pvt_ms && (t - s_last_pvt_ms < 2500);
        GpsState stt;
        if (!talking || !pvt_fresh) stt = GPS_NO_DATA;
        else if (s_fix_now) stt = (s_fix_type == 2) ? GPS_FIX_2D : GPS_FIX_3D;
        else if (s_had_fix && (t - s_last_fix_ms < 30000)) stt = GPS_LOST;
        else stt = GPS_SEARCHING;
        s_d.state = stt;
        s_d.pos_valid = (stt == GPS_FIX_2D || stt == GPS_FIX_3D);
        s_d.alt_valid = (stt == GPS_FIX_3D);
        s_d.course_valid = s_d.pos_valid && s_d.speed_mps > 0.6f;
        if (!s_d.pos_valid) s_d.speed_mps = 0;
        if (stt == GPS_NO_DATA) { s_d.num_sv = 0; s_d.rate_hz = 0; s_d.time_valid = false; s_have_anchor = false; }
        s_d.pvt_age_ms = s_last_pvt_ms ? t - s_last_pvt_ms : 0xFFFFFFFF;
        s_d.sat_fresh = s_last_sat_ms && (t - s_last_sat_ms < 5000) && stt != GPS_NO_DATA;
        s_d.frames = frames;
        s_d.bytes = bytes;
        s_d.ck_err = ckerr;
        xSemaphoreGive(s_mux);
    }
}

void gps_start(void)
{
    s_mux = xSemaphoreCreateMutex();
    memset(&s_d, 0, sizeof s_d);

    uart_config_t uc = {};
    uc.baud_rate = GPS_BAUD;
    uc.data_bits = UART_DATA_8_BITS;
    uc.parity = UART_PARITY_DISABLE;
    uc.stop_bits = UART_STOP_BITS_1;
    uc.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    uc.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_driver_install(GPS_UART, 4096, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(GPS_UART, &uc));
    ESP_ERROR_CHECK(uart_set_pin(GPS_UART, PIN_GPS_TX, PIN_GPS_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    xTaskCreatePinnedToCore(gps_task, "gps", 4096, NULL, 5, &s_task, 0);
    ESP_LOGI(TAG, "UBX on UART%d rx=%d tx=%d @ %d", (int)GPS_UART, (int)PIN_GPS_RX, (int)PIN_GPS_TX, GPS_BAUD);
}

void gps_get(GpsData *out)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    *out = s_d;
    xSemaphoreGive(s_mux);
}

void gps_trip_reset(void)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_d.trip_m = 0;
    s_trail_n = 0;
    s_have_origin = false;
    s_have_anchor = false;
    xSemaphoreGive(s_mux);
}

int gps_trail(float *xy, int max_points)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    int n = s_trail_n < max_points ? s_trail_n : max_points;
    memcpy(xy, s_trail, (size_t)n * 2 * sizeof(float));
    xSemaphoreGive(s_mux);
    return n;
}

uint32_t gps_stack_free(void) { return s_task ? uxTaskGetStackHighWaterMark(s_task) : 0; }
