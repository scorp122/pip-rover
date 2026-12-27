#include "camera.h"
#include <string.h>
#include "board.h"
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "vision.h"

static const char *TAG = "camera";

static SemaphoreHandle_t s_mux;
static TaskHandle_t s_task;
static CamInfo s_info;
static volatile unsigned s_users = 0; /* CAM_USER_* bits: who wants frames */

/* Frame hand-over without copying: the driver owns FB_COUNT buffers. `s_front`
 * is the newest complete frame. Readers (screen, video stream) pin it; a
 * pinned frame goes back to the driver only when its last reader lets go and
 * a newer frame has replaced it. */
#define FB_COUNT 4
static camera_fb_t *s_front = NULL;
static struct { camera_fb_t *fb; int refs; } s_pins[FB_COUNT];

static int pin_slot(camera_fb_t *fb)
{
    for (int i = 0; i < FB_COUNT; i++)
        if (s_pins[i].fb == fb && s_pins[i].refs > 0) return i;
    return -1;
}

static void save_view(void)
{
    nvs_handle_t h;
    if (nvs_open("pip", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "camrot", s_info.rot);
    nvs_set_u8(h, "cammir", s_info.mirror ? 1 : 0);
    nvs_commit(h);
    nvs_close(h);
}

static void load_view(void)
{
    nvs_handle_t h;
    if (nvs_open("pip", NVS_READONLY, &h) != ESP_OK) return;
    uint8_t v;
    if (nvs_get_u8(h, "camrot", &v) == ESP_OK) s_info.rot = v & 3;
    if (nvs_get_u8(h, "cammir", &v) == ESP_OK) s_info.mirror = v != 0;
    nvs_close(h);
}

static bool sensor_init(void)
{
    if (heap_caps_get_total_size(MALLOC_CAP_SPIRAM) < 1024 * 1024) {
        ESP_LOGW(TAG, "no PSRAM: camera disabled");
        return false;
    }
    camera_config_t c = {};
    c.pin_pwdn = PIN_CAM_PWDN;
    c.pin_reset = -1; /* software reset */
    c.pin_xclk = PIN_CAM_XCLK;
    c.pin_sccb_sda = PIN_CAM_SIOD;
    c.pin_sccb_scl = PIN_CAM_SIOC;
    c.pin_d7 = PIN_CAM_D7;
    c.pin_d6 = PIN_CAM_D6;
    c.pin_d5 = PIN_CAM_D5;
    c.pin_d4 = PIN_CAM_D4;
    c.pin_d3 = PIN_CAM_D3;
    c.pin_d2 = PIN_CAM_D2;
    c.pin_d1 = PIN_CAM_D1;
    c.pin_d0 = PIN_CAM_D0;
    c.pin_vsync = PIN_CAM_VSYNC;
    c.pin_href = PIN_CAM_HREF;
    c.pin_pclk = PIN_CAM_PCLK;
    c.xclk_freq_hz = 20000000;
    c.ledc_timer = LEDC_TIMER_1;     /* timer 0 / channel 0 drive the LCD backlight */
    c.ledc_channel = LEDC_CHANNEL_1;
    c.pixel_format = PIXFORMAT_RGB565;
    c.frame_size = FRAMESIZE_320X320;
    c.jpeg_quality = 12;
    c.fb_count = FB_COUNT;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAMERA_GRAB_WHEN_EMPTY; /* the sensor pipeline idles when nobody takes frames */
    c.sccb_i2c_port = 1;             /* I2C0 belongs to the IMU */

    esp_err_t err = esp_camera_init(&c);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "camera init failed: 0x%x (%s)", (unsigned)err, esp_err_to_name(err));
        return false;
    }
    sensor_t *s = esp_camera_sensor_get();
    if (!s) return false;
    s->set_hmirror(s, CAM_SENSOR_HMIRROR);
    s->set_vflip(s, CAM_SENSOR_VFLIP);
    if (s->id.PID == OV5640_PID && s->set_pll) {
        /* For this frame size the driver leaves the OV5640 at a 16 MHz pixel clock,
         * which is 8 frames/s. Same dividers with PLL x20 instead of x8:
         * 40 MHz sensor clock (about 20 frames/s), 20 MHz PCLK. */
        s->set_pll(s, 0, 20, 1, 0, 1, 1, 1, 4);
    }
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_info.pid = s->id.PID;
    xSemaphoreGive(s_mux);
    ESP_LOGI(TAG, "sensor PID 0x%04x, %dx%d RGB565, frames in PSRAM", s->id.PID, CAM_W, CAM_H);
    return true;
}

static void release_front(void)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    camera_fb_t *f = s_front;
    s_front = NULL;
    const bool held = f && pin_slot(f) >= 0;
    xSemaphoreGive(s_mux);
    if (f && !held) esp_camera_fb_return(f); /* a pinned frame is returned by camera_unpin() */
}

static void camera_task(void *)
{
    bool ready = sensor_init();
    if (!ready) {
        s_task = NULL;
        vTaskDelete(NULL);
        return;
    }
    int64_t t0 = esp_timer_get_time();
    int count = 0, misses = 0;
    bool was_on = false;
    for (;;) {
        if (!s_users) {
            if (was_on) {
                was_on = false;
                release_front();
                vision_idle();
                xSemaphoreTake(s_mux, portMAX_DELAY);
                s_info.enabled = false;
                s_info.fps = 0;
                xSemaphoreGive(s_mux);
            }
            vTaskDelay(pdMS_TO_TICKS(50));
            t0 = esp_timer_get_time();
            count = 0;
            continue;
        }
        was_on = true;
        camera_fb_t *fb = esp_camera_fb_get();
        /* Pictures that queued up while this task was busy are history. Perception
         * and video both want the newest one, so older ones go straight back to
         * the driver (measured before this: up to 0.3 s of delay under load). */
        while (fb && esp_camera_available_frames()) {
            esp_camera_fb_return(fb);
            fb = esp_camera_fb_get();
        }
        if (!fb || fb->len < (size_t)CAM_W * CAM_H * 2) {
            if (fb) esp_camera_fb_return(fb);
            if (++misses > 2) {
                xSemaphoreTake(s_mux, portMAX_DELAY);
                s_info.ok = false;
                xSemaphoreGive(s_mux);
            }
            continue;
        }
        misses = 0;
        count++;

        /* perception runs right here, on the frame the sensor just delivered */
        if (s_users & (CAM_USER_VISION | CAM_USER_VISION_UI)) vision_process((const uint16_t *)fb->buf, s_info.rot, s_info.mirror);
        else vision_idle();

        xSemaphoreTake(s_mux, portMAX_DELAY);
        camera_fb_t *old = s_front;
        s_front = fb;
        const bool old_held = old && pin_slot(old) >= 0;
        s_info.ok = true;
        s_info.enabled = true;
        s_info.frames++;
        int64_t now = esp_timer_get_time();
        if (now - t0 >= 1000000) {
            s_info.fps = (float)count * 1e6f / (float)(now - t0);
            t0 = now;
            count = 0;
        }
        xSemaphoreGive(s_mux);
        if (old && !old_held) esp_camera_fb_return(old);
    }
}

void camera_start(void)
{
    s_mux = xSemaphoreCreateMutex();
    memset(&s_info, 0, sizeof s_info);
    load_view();
    xTaskCreatePinnedToCore(camera_task, "camera", 5120, NULL, 4, &s_task, 0); /* vision runs in this task */
}

void camera_request(unsigned who, bool on)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    if (on) s_users |= who;
    else s_users &= ~who;
    xSemaphoreGive(s_mux);
}

void camera_info(CamInfo *out)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    *out = s_info;
    xSemaphoreGive(s_mux);
}

const uint16_t *camera_pin(void)
{
    const uint16_t *p = NULL;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    if (s_front) {
        int i = pin_slot(s_front);
        if (i < 0)
            for (i = 0; i < FB_COUNT; i++)
                if (s_pins[i].refs == 0) { s_pins[i].fb = s_front; break; }
        if (i >= 0 && i < FB_COUNT) {
            s_pins[i].refs++;
            p = (const uint16_t *)s_front->buf;
        }
    }
    xSemaphoreGive(s_mux);
    return p;
}

void camera_unpin(const uint16_t *frame)
{
    if (!frame) return;
    camera_fb_t *give_back = NULL;
    xSemaphoreTake(s_mux, portMAX_DELAY);
    for (int i = 0; i < FB_COUNT; i++) {
        if (s_pins[i].refs > 0 && (const uint16_t *)s_pins[i].fb->buf == frame) {
            if (--s_pins[i].refs == 0) {
                if (s_pins[i].fb != s_front) give_back = s_pins[i].fb; /* replaced while being read */
                s_pins[i].fb = NULL;
            }
            break;
        }
    }
    xSemaphoreGive(s_mux);
    if (give_back) esp_camera_fb_return(give_back);
}

void camera_rotate_view(void)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_info.rot = (s_info.rot + 1) & 3;
    xSemaphoreGive(s_mux);
    save_view();
}

void camera_toggle_mirror(void)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    s_info.mirror = !s_info.mirror;
    xSemaphoreGive(s_mux);
    save_view();
}

/* View geometry. The screen shows 320x240 out of the 320x320 frame:
 *   rot 0: rows 40..279 as they are        rot 2: the same, turned upside down
 *   rot 1 / 3: columns 40..279 become the screen rows (quarter turns)
 * The frame is in PSRAM, so it is always read along its rows. */
void camera_blit(const uint16_t *src, uint16_t *frame, int y0, int y1)
{
    const int rot = s_info.rot;
    const bool mir = s_info.mirror;
    const int off = (CAM_H - 240) / 2;
    if (rot == 0 || rot == 2) {
        const bool flip_x = (rot == 2) != mir;
        for (int y = y0; y <= y1; y++) {
            const uint16_t *s = src + (rot == 0 ? y + off : CAM_H - 1 - off - y) * CAM_W;
            uint16_t *d = frame + y * 320;
            if (!flip_x) memcpy(d, s, 320 * 2);
            else for (int x = 0; x < 320; x++) d[x] = s[319 - x];
        }
    } else {
        for (int sy = 0; sy < CAM_H; sy++) {
            /* this source row becomes one screen column */
            int x = (rot == 1) ? CAM_H - 1 - sy : sy;
            if (mir) x = 319 - x;
            const uint16_t *s = src + sy * CAM_W;
            uint16_t *d = frame + y0 * 320 + x;
            if (rot == 1) for (int y = y0; y <= y1; y++, d += 320) *d = s[off + y];
            else for (int y = y0; y <= y1; y++, d += 320) *d = s[CAM_W - 1 - off - y];
        }
    }
}

void camera_blit_half(const uint16_t *src, uint16_t *dst)
{
    const int rot = s_info.rot;
    const bool mir = s_info.mirror;
    const int off = (CAM_H - 240) / 2;
    if (rot == 0 || rot == 2) {
        const bool flip_x = (rot == 2) != mir;
        for (int y = 0; y < 120; y++) {
            const int vy = y * 2;
            const uint16_t *s = src + (rot == 0 ? vy + off : CAM_H - 1 - off - vy) * CAM_W;
            uint16_t *d = dst + y * 160;
            if (!flip_x) for (int x = 0; x < 160; x++) d[x] = s[x * 2];
            else for (int x = 0; x < 160; x++) d[x] = s[319 - x * 2];
        }
    } else {
        for (int x = 0; x < 160; x++) {
            /* inverse of camera_blit(): which source row is this view column? */
            const int t = mir ? 319 - x * 2 : x * 2;
            const int sy = (rot == 1) ? CAM_H - 1 - t : t;
            const uint16_t *s = src + sy * CAM_W;
            uint16_t *d = dst + x;
            if (rot == 1) for (int y = 0; y < 120; y++, d += 160) *d = s[off + y * 2];
            else for (int y = 0; y < 120; y++, d += 160) *d = s[CAM_W - 1 - off - y * 2];
        }
    }
}

uint32_t camera_stack_free(void) { return s_task ? uxTaskGetStackHighWaterMark(s_task) : 0; }
