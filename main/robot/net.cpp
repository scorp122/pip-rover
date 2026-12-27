#include "net.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "battery.h"
#include "brain.h"
#include "camera.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "gps.h"
#include "img_converters.h"
#include "imu.h"
#include "robot_config.h"
#include "vision.h"

static const char *TAG = "net";

extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[] asm("_binary_index_html_end");

static NetInfo s_info;
static httpd_handle_t s_http, s_stream;

/* ------------------------------------------------------------------ */
/* telemetry                                                           */
/* ------------------------------------------------------------------ */

static volatile bool s_hd = false; /* video at 320x240 instead of 160x120 */

/* signal strength of the (first) phone as the robot hears it, dBm; 0 = nobody connected */
static int phone_rssi(void)
{
    wifi_sta_list_t l = {};
    if (esp_wifi_ap_get_sta_list(&l) != ESP_OK || l.num < 1) return 0;
    return l.sta[0].rssi;
}

int net_state_json(char *b, int size)
{
    RobotState rs;
    brain_get(&rs);
    VisionState vs;
    vision_get(&vs);
    GpsData g;
    gps_get(&g);
    ImuData imu;
    imu_get(&imu);
    BatteryInfo bat;
    battery_get(&bat);
    static const char *gs[] = {"no data", "searching", "2D", "3D", "lost"};

    int n = snprintf(b, size,
        "{\"mode\":%d,\"act\":\"%s\",\"note\":\"%s\",\"armed\":%d,\"fault\":\"%s\",\"backend\":\"%s\",\"sim\":%d,"
        "\"drv_ok\":%d,\"assist\":%d,\"scale\":%.2f,\"v\":%.2f,\"w\":%.2f,\"mps\":%.2f,\"tilt\":%.0f,"
        "\"bat\":{\"v\":%.2f,\"pct\":%d,\"present\":%d,\"low\":%d},"
        "\"pose\":{\"x\":%.1f,\"y\":%.1f,\"hdg\":%.0f,\"ok\":%d,\"hok\":%d,\"sim\":%d,\"odo\":%.1f},"
        "\"gps\":{\"state\":\"%s\",\"sats\":%d,\"lat\":%.6f,\"lon\":%.6f,\"acc\":%.1f,\"fix\":%d},"
        "\"vis\":{\"ok\":%d,\"conf\":%.2f,\"free\":%.2f,\"dir\":%.2f,\"blocked\":%d,\"fps\":%.0f,\"ms\":%.1f,"
        "\"luma\":%d,\"yaw\":%.0f,\"exp\":%.2f,\"moving\":%d,\"tset\":%d,\"tfound\":%d,\"tx\":%.2f,\"ty\":%.2f,"
        "\"tsize\":%.3f,\"trgb\":[%d,%d,%d],\"fs\":[",
        rs.mode, robot_act_name(rs.act), rs.note, rs.drive.armed, drive_fault_name(rs.drive.fault),
        rs.drive.backend ? rs.drive.backend : "?", rs.drive.simulated, rs.drive.backend_ready, rs.assist,
        rs.drive.speed_scale, rs.drive.v_cmd, rs.drive.w_cmd, rs.drive.speed_mps, rs.drive.tilt_deg,
        bat.volts, bat.percent, bat.present, bat.low,
        rs.x_m, rs.y_m, rs.heading_deg, rs.pos_valid, rs.heading_valid, rs.pos_simulated, rs.drive.dist_m,
        gs[g.state <= GPS_LOST ? g.state : 0], g.num_sv, g.has_last ? g.lat : 0.0, g.has_last ? g.lon : 0.0,
        g.hacc_m, g.pos_valid,
        rs.vis_ok, vs.floor.conf, vs.floor.center_free_m, vs.floor.best_dir, vs.floor.blocked, vs.fps, vs.proc_ms,
        vs.mean_luma, vs.visual_yaw_dps, vs.expansion_per_s, vs.moving, vs.target.set, vs.target.found,
        vs.target.x, vs.target.y, vs.target.size, vs.target.rgb[0], vs.target.rgb[1], vs.target.rgb[2]);
    for (int i = 0; i < VIS_SECTORS && n < size - 16; i++)
        n += snprintf(b + n, size - n, "%s%d", i ? "," : "", (int)(vs.floor.free_m[i] * 100.0f));
    if (n < size - 8) n += snprintf(b + n, size - n, "]},\"wp\":{\"n\":%d,\"i\":%d,\"d\":%.1f,\"pts\":[", rs.wp_count, rs.wp_index, rs.wp_dist_m);
    for (int i = 0; i < rs.wp_count && n < size - 32; i++)
        n += snprintf(b + n, size - n, "%s[%.1f,%.1f]", i ? "," : "", rs.wp_x[i], rs.wp_y[i]);
    if (n < size - 8)
        n += snprintf(b + n, size - n, "]},\"say\":\"%s\",\"say_seq\":%u,\"gaze\":%.2f,\"up\":%u,\"heap\":%u,\"clients\":%d,\"sfps\":%.0f,\"hd\":%d,\"rssi\":%d}",
                      rs.say, (unsigned)rs.say_seq, rs.gaze_x, (unsigned)(esp_timer_get_time() / 1000000),
                      (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL), s_info.clients, s_info.stream_fps, (int)s_hd, s_info.rssi);
    return n < size ? n : size - 1;
}

/* ------------------------------------------------------------------ */
/* HTTP API                                                            */
/* ------------------------------------------------------------------ */

static bool qval(httpd_req_t *req, const char *key, char *out, size_t n)
{
    char q[96];
    if (httpd_req_get_url_query_str(req, q, sizeof q) != ESP_OK) return false;
    return httpd_query_key_value(q, key, out, n) == ESP_OK;
}
static bool qfloat(httpd_req_t *req, const char *key, float *v)
{
    char s[16];
    if (!qval(req, key, s, sizeof s)) return false;
    *v = strtof(s, NULL);
    return true;
}

static esp_err_t reply_ok(httpd_req_t *req)
{
    s_info.requests++;
    brain_link_seen();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, "{\"ok\":1}");
}

static esp_err_t h_index(httpd_req_t *req)
{
    s_info.requests++;
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    /* EMBED_TXTFILES appends a terminating zero that must not be sent */
    return httpd_resp_send(req, index_html_start, index_html_end - index_html_start - 1);
}

/* browsers ask for it on every visit; answering saves them a retry and us a socket */
static esp_err_t h_favicon(httpd_req_t *req)
{
    httpd_resp_set_status(req, "204 No Content");
    httpd_resp_set_hdr(req, "Cache-Control", "max-age=86400");
    return httpd_resp_send(req, NULL, 0);
}

static esp_err_t h_state(httpd_req_t *req)
{
    static char buf[1700];
    s_info.requests++;
    brain_link_seen();
    s_info.rssi = phone_rssi();
    int n = net_state_json(buf, sizeof buf);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, buf, n);
}

static esp_err_t h_drive(httpd_req_t *req)
{
    float v = 0, w = 0;
    qfloat(req, "v", &v);
    qfloat(req, "w", &w);
    brain_manual(v, w);
    return reply_ok(req);
}

static esp_err_t h_mode(httpd_req_t *req)
{
    float m = 0;
    if (qfloat(req, "m", &m) && m >= 0 && (int)m < (int)RM_COUNT) brain_set_mode((RobotMode)(int)m);
    return reply_ok(req);
}

static esp_err_t h_arm(httpd_req_t *req)
{
    float on = 0;
    qfloat(req, "on", &on);
    brain_arm(on > 0.5f);
    return reply_ok(req);
}

static esp_err_t h_stop(httpd_req_t *req)
{
    brain_estop();
    return reply_ok(req);
}

static esp_err_t h_set(httpd_req_t *req)
{
    float v;
    if (qfloat(req, "assist", &v)) brain_set_assist(v > 0.5f);
    if (qfloat(req, "speed", &v)) drive_set_speed_scale(v);
    if (qfloat(req, "hd", &v)) s_hd = v > 0.5f;
    return reply_ok(req);
}

static esp_err_t h_target(httpd_req_t *req)
{
    float v;
    if (qfloat(req, "learn", &v) && v > 0.5f) vision_learn_target();
    if (qfloat(req, "clear", &v) && v > 0.5f) vision_clear_target();
    return reply_ok(req);
}

static esp_err_t h_wp(httpd_req_t *req)
{
    float v;
    if (qfloat(req, "mark", &v) && v > 0.5f) brain_wp_mark();
    if (qfloat(req, "clear", &v) && v > 0.5f) brain_wp_clear();
    return reply_ok(req);
}

/* ------------------------------------------------------------------ */
/* video                                                               */
/* ------------------------------------------------------------------ */

#define VIEW_W 320
#define VIEW_H 240
#define JPG_MAX (48 * 1024)

struct JpgSink {
    uint8_t *buf;
    size_t len;
    bool overflow;
};

static size_t jpg_cb(void *arg, size_t index, const void *data, size_t len)
{
    JpgSink *s = (JpgSink *)arg;
    if (!data || !len) return 0;
    if (index + len > JPG_MAX) { s->overflow = true; return 0; }
    memcpy(s->buf + index, data, len);
    if (index + len > s->len) s->len = index + len;
    return len;
}

/* newest camera frame -> upright 320x240 (or 160x120) -> JPEG in `sink` */
static bool grab_jpeg(uint16_t *view, JpgSink *sink, int quality, bool half)
{
    const uint16_t *f = camera_pin();
    if (!f) return false;
    const int64_t t0 = esp_timer_get_time();
    if (half) camera_blit_half(f, view);
    else camera_blit(f, view, 0, VIEW_H - 1);
    camera_unpin(f);
    const int64_t t1 = esp_timer_get_time();
    const int w = half ? VIEW_W / 2 : VIEW_W, h = half ? VIEW_H / 2 : VIEW_H;
    sink->len = 0;
    sink->overflow = false;
    const bool ok = fmt2jpg_cb((uint8_t *)view, w * h * 2, w, h, PIXFORMAT_RGB565, quality, jpg_cb, sink) &&
                    !sink->overflow && sink->len > 0;
    s_info.blit_ms += ((float)(t1 - t0) * 1e-3f - s_info.blit_ms) * 0.2f;
    s_info.jpeg_ms += ((float)(esp_timer_get_time() - t1) * 1e-3f - s_info.jpeg_ms) * 0.2f;
    return ok;
}

static uint16_t *s_view;      /* PSRAM work buffers, shared by /snap.jpg and /stream */
static uint8_t *s_jpg;
static SemaphoreHandle_t s_vid_mux;

static esp_err_t h_snap(httpd_req_t *req)
{
    s_info.requests++;
    if (!s_view || !s_jpg) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no memory");
    camera_request(CAM_USER_STREAM, true);
    JpgSink sink = {s_jpg, 0, false};
    bool ok = false;
    xSemaphoreTake(s_vid_mux, portMAX_DELAY);
    for (int tries = 0; tries < 30 && !ok; tries++) { /* the sensor may just be waking up */
        ok = grab_jpeg(s_view, &sink, 80, false);
        if (!ok) vTaskDelay(pdMS_TO_TICKS(50));
    }
    esp_err_t r;
    if (ok) {
        httpd_resp_set_type(req, "image/jpeg");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store");
        r = httpd_resp_send(req, (const char *)s_jpg, sink.len);
    } else {
        r = httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no camera frame");
    }
    xSemaphoreGive(s_vid_mux);
    if (!s_info.streaming) camera_request(CAM_USER_STREAM, false);
    return r;
}

static esp_err_t h_stream(httpd_req_t *req)
{
    if (!s_view || !s_jpg) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no memory");
    httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=pipframe");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    camera_request(CAM_USER_STREAM, true);
    s_info.streaming = true;
    JpgSink sink = {s_jpg, 0, false};
    int64_t t0 = esp_timer_get_time();
    int n = 0, idle = 0;
    esp_err_t r = ESP_OK;
    while (r == ESP_OK) {
        const int64_t f0 = esp_timer_get_time();
        xSemaphoreTake(s_vid_mux, portMAX_DELAY);
        const bool hd = s_hd;
        const bool ok = grab_jpeg(s_view, &sink, hd ? 62 : 72, !hd);
        if (ok) {
            char hdr[96];
            int hl = snprintf(hdr, sizeof hdr, "\r\n--pipframe\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", (unsigned)sink.len);
            r = httpd_resp_send_chunk(req, hdr, hl);
            if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)s_jpg, sink.len);
        }
        xSemaphoreGive(s_vid_mux);
        if (!ok) {
            if (++idle > 100) break; /* 5 s without a frame */
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        idle = 0;
        brain_link_seen();
        if (++n >= 10) {
            const int64_t now = esp_timer_get_time();
            s_info.stream_fps = (float)n * 1e6f / (float)(now - t0);
            t0 = now;
            n = 0;
        }
        /* at most 10 pictures/s, and always a pause: encoding must never keep the
         * rest of this core (and its watchdog) from running */
        const int spent_ms = (int)((esp_timer_get_time() - f0) / 1000);
        vTaskDelay(pdMS_TO_TICKS(spent_ms < 90 ? 100 - spent_ms : 10));
    }
    s_info.streaming = false;
    s_info.stream_fps = 0;
    camera_request(CAM_USER_STREAM, false);
    return r;
}

/* ------------------------------------------------------------------ */
/* Wi-Fi access point                                                  */
/* ------------------------------------------------------------------ */

static void wifi_event(void *, esp_event_base_t, int32_t id, void *)
{
    if (id == WIFI_EVENT_AP_STACONNECTED) s_info.clients++;
    else if (id == WIFI_EVENT_AP_STADISCONNECTED && s_info.clients > 0) s_info.clients--;
}

static bool wifi_ap_start(void)
{
    if (esp_netif_init() != ESP_OK) return false;
    esp_err_t e = esp_event_loop_create_default();
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) return false;
    esp_netif_create_default_wifi_ap();
    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&ic) != ESP_OK) return false;
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL, NULL);

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(s_info.ssid, sizeof s_info.ssid, "%s%02X%02X", NET_AP_SSID_PREFIX, mac[4], mac[5]);
    snprintf(s_info.ip, sizeof s_info.ip, "192.168.4.1");

    wifi_config_t wc = {};
    snprintf((char *)wc.ap.ssid, sizeof wc.ap.ssid, "%s", s_info.ssid);
    wc.ap.ssid_len = (uint8_t)strlen(s_info.ssid);
    snprintf((char *)wc.ap.password, sizeof wc.ap.password, "%s", NET_AP_PASSWORD);
    wc.ap.channel = NET_AP_CHANNEL;
    wc.ap.max_connection = NET_MAX_CLIENTS;
    wc.ap.authmode = strlen(NET_AP_PASSWORD) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (esp_wifi_set_mode(WIFI_MODE_AP) != ESP_OK) return false;
    if (esp_wifi_set_config(WIFI_IF_AP, &wc) != ESP_OK) return false;
    if (esp_wifi_start() != ESP_OK) return false;
    ESP_LOGI(TAG, "access point \"%s\" up, http://%s/", s_info.ssid, s_info.ip);
    return true;
}

static void add(httpd_handle_t h, const char *uri, esp_err_t (*fn)(httpd_req_t *))
{
    httpd_uri_t u = {};
    u.uri = uri;
    u.method = HTTP_GET;
    u.handler = fn;
    httpd_register_uri_handler(h, &u);
}

void net_start(void)
{
    memset(&s_info, 0, sizeof s_info);
    s_vid_mux = xSemaphoreCreateMutex();
    s_view = (uint16_t *)heap_caps_malloc(VIEW_W * VIEW_H * 2, MALLOC_CAP_SPIRAM);
    s_jpg = (uint8_t *)heap_caps_malloc(JPG_MAX, MALLOC_CAP_SPIRAM);
    if (!wifi_ap_start()) {
        ESP_LOGE(TAG, "Wi-Fi access point failed to start");
        return;
    }
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.server_port = 80;
    c.ctrl_port = 32768;
    c.max_uri_handlers = 12;
    c.max_open_sockets = 5;
    c.lru_purge_enable = true;
    c.stack_size = 6144;
    c.core_id = 0;
    c.task_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT; /* internal RAM is for DMA and drivers */
    if (httpd_start(&s_http, &c) == ESP_OK) {
        add(s_http, "/", h_index);
        add(s_http, "/api/state", h_state);
        add(s_http, "/api/drive", h_drive);
        add(s_http, "/api/mode", h_mode);
        add(s_http, "/api/arm", h_arm);
        add(s_http, "/api/stop", h_stop);
        add(s_http, "/api/set", h_set);
        add(s_http, "/api/target", h_target);
        add(s_http, "/api/wp", h_wp);
        add(s_http, "/snap.jpg", h_snap);
        add(s_http, "/favicon.ico", h_favicon);
    }
    httpd_config_t sc = HTTPD_DEFAULT_CONFIG();
    sc.server_port = 81;
    sc.ctrl_port = 32769;
    sc.max_uri_handlers = 2;
    sc.max_open_sockets = 2;
    sc.lru_purge_enable = true;
    sc.stack_size = 6144;
    sc.core_id = 0;
    sc.task_priority = 3; /* below the camera task (4): perception comes before video */
    sc.task_caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    if (httpd_start(&s_stream, &sc) == ESP_OK) add(s_stream, "/stream", h_stream);
    s_info.started = s_http != NULL;
}

void net_get(NetInfo *out) { *out = s_info; }
