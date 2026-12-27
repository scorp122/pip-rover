#include "imu.h"
#include "board.h"
#include <math.h>
#include <string.h>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"

static const char *TAG = "imu";

/* QMI8658 registers */
#define REG_WHO_AM_I 0x00 /* reads 0x05 */
#define REG_CTRL1    0x02
#define REG_CTRL2    0x03 /* accel range / ODR */
#define REG_CTRL3    0x04 /* gyro range / ODR */
#define REG_CTRL5    0x06 /* low-pass filters */
#define REG_CTRL7    0x08 /* sensor enable */
#define REG_AX_L     0x35 /* 12 bytes: ax ay az gx gy gz, little endian */
#define REG_RESET    0x60

#define ACC_LSB_PER_G   4096.0f /* +-8 g */
#define GYR_LSB_PER_DPS 32.0f   /* +-1024 dps */

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static SemaphoreHandle_t s_mux;
static TaskHandle_t s_task;
static ImuData s_pub;
static float s_M[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}; /* rows: screen X,Y,Z in sensor coords */
static bool s_axes_cal = false, s_axes_decided = false;

static bool rd(uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, buf, n, 20) == ESP_OK;
}
static bool wr(uint8_t reg, uint8_t v)
{
    uint8_t b[2] = {reg, v};
    return i2c_master_transmit(s_dev, b, 2, 20) == ESP_OK;
}

static bool chip_init(void)
{
    uint8_t id = 0;
    if (!rd(REG_WHO_AM_I, &id, 1) || id != 0x05) return false;
    wr(REG_RESET, 0xB0);
    vTaskDelay(pdMS_TO_TICKS(40));
    bool ok = wr(REG_CTRL1, 0x40);  /* register auto-increment, little endian */
    ok &= wr(REG_CTRL7, 0x00);
    ok &= wr(REG_CTRL2, 0x25);      /* accel +-8 g, ~224 Hz */
    ok &= wr(REG_CTRL3, 0x65);      /* gyro +-1024 dps, ~224 Hz */
    ok &= wr(REG_CTRL5, 0x77);      /* both low-pass filters on, widest setting */
    ok &= wr(REG_CTRL7, 0x03);      /* accel + gyro on */
    vTaskDelay(pdMS_TO_TICKS(30));
    return ok;
}

static inline float vlen(const float v[3]) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
static inline void vnorm(float v[3])
{
    float l = vlen(v);
    if (l > 1e-6f) { v[0] /= l; v[1] /= l; v[2] /= l; }
}

static void load_axes(void)
{
    nvs_handle_t h;
    if (nvs_open("pip", NVS_READONLY, &h) != ESP_OK) return;
    float m[9];
    size_t n = sizeof m;
    uint8_t src = 0;
    if (nvs_get_u8(h, "axsrc", &src) == ESP_OK && src) {
        s_axes_decided = true;
        if (src == 1 && nvs_get_blob(h, "axes", m, &n) == ESP_OK && n == sizeof m) {
            memcpy(s_M, m, sizeof m);
            s_axes_cal = true;
        }
    }
    nvs_close(h);
}

static void save_axes(uint8_t src)
{
    nvs_handle_t h;
    if (nvs_open("pip", NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_u8(h, "axsrc", src);
    if (src == 1) nvs_set_blob(h, "axes", s_M, sizeof s_M);
    nvs_commit(h);
    nvs_close(h);
}

bool imu_set_axes_from_poses(const float v_flat[3], const float v_upright[3])
{
    float Z[3] = {v_flat[0], v_flat[1], v_flat[2]};
    vnorm(Z);
    float d = v_upright[0] * Z[0] + v_upright[1] * Z[1] + v_upright[2] * Z[2];
    float Y[3] = {v_upright[0] - Z[0] * d, v_upright[1] - Z[1] * d, v_upright[2] - Z[2] * d};
    if (vlen(Y) < 0.5f) return false; /* poses too similar */
    vnorm(Y);
    float X[3] = {Y[1] * Z[2] - Y[2] * Z[1], Y[2] * Z[0] - Y[0] * Z[2], Y[0] * Z[1] - Y[1] * Z[0]};
    xSemaphoreTake(s_mux, portMAX_DELAY);
    for (int i = 0; i < 3; i++) { s_M[0][i] = X[i]; s_M[1][i] = Y[i]; s_M[2][i] = Z[i]; }
    s_axes_cal = true;
    s_axes_decided = true;
    xSemaphoreGive(s_mux);
    save_axes(1);
    ESP_LOGI(TAG, "axes calibrated: X=(%.2f %.2f %.2f) Y=(%.2f %.2f %.2f) Z=(%.2f %.2f %.2f)",
             X[0], X[1], X[2], Y[0], Y[1], Y[2], Z[0], Z[1], Z[2]);
    return true;
}

void imu_accept_default_axes(void)
{
    if (s_axes_decided) return;
    s_axes_decided = true;
    save_axes(2);
}

bool imu_axes_decided(void) { return s_axes_decided; }

static void imu_task(void *)
{
    const float dt = 0.01f;
    bool ok = false, init = false;
    int fail = 0, retry = 100; /* probe immediately, then once per second */
    float aL[3] = {0, 0, 1}, wL[3] = {0, 0, 0}, bias[3] = {0, 0, 0}, u[3] = {0, 0, 1};
    float still = 0, jolt = 0, yaw = 0;
    uint32_t samples = 0, errors = 0;
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));

        if (!ok) {
            if (++retry >= 100) {
                retry = 0;
                ok = chip_init();
                if (ok) { ESP_LOGI(TAG, "QMI8658 online"); init = false; fail = 0; wake = xTaskGetTickCount(); }
            }
            if (!ok) {
                xSemaphoreTake(s_mux, portMAX_DELAY);
                s_pub.ok = false;
                s_pub.errors = errors;
                xSemaphoreGive(s_mux);
                continue;
            }
        }

        uint8_t b[12];
        if (!rd(REG_AX_L, b, 12)) {
            errors++;
            if (++fail > 8) { ok = false; ESP_LOGW(TAG, "QMI8658 lost"); }
            continue;
        }
        fail = 0;
        samples++;

        float a[3], w[3];
        for (int i = 0; i < 3; i++) {
            a[i] = (float)(int16_t)(b[i * 2] | (b[i * 2 + 1] << 8)) / ACC_LSB_PER_G;
            w[i] = (float)(int16_t)(b[6 + i * 2] | (b[7 + i * 2] << 8)) / GYR_LSB_PER_DPS;
        }

        /* slow averages: reference for "is anything changing?" */
        float dyn2 = 0, wdev2 = 0;
        for (int i = 0; i < 3; i++) {
            aL[i] += (a[i] - aL[i]) * 0.08f;
            wL[i] += (w[i] - wL[i]) * 0.02f;
            dyn2 += (a[i] - aL[i]) * (a[i] - aL[i]);
            wdev2 += (w[i] - wL[i]) * (w[i] - wL[i]);
        }
        float dyn = sqrtf(dyn2), wdev = sqrtf(wdev2);
        if (dyn < 0.035f && wdev < 2.5f) still += dt; else still = 0;
        /* learn gyro zero-rate offset only while really at rest */
        if (still > 1.5f) for (int i = 0; i < 3; i++) bias[i] += (wL[i] - bias[i]) * 0.02f;
        for (int i = 0; i < 3; i++) w[i] -= bias[i];

        /* complementary filter on the gravity ("up") direction */
        float an = vlen(a);
        if (!init) {
            if (an > 0.5f) { for (int i = 0; i < 3; i++) u[i] = a[i] / an; init = true; }
        } else {
            const float k = 0.01745329f * dt;
            float du[3] = {(u[1] * w[2] - u[2] * w[1]) * k, (u[2] * w[0] - u[0] * w[2]) * k,
                           (u[0] * w[1] - u[1] * w[0]) * k};
            for (int i = 0; i < 3; i++) u[i] += du[i];
            if (fabsf(an - 1.0f) < 0.2f) /* trust the accelerometer only near 1 g */
                for (int i = 0; i < 3; i++) u[i] += (a[i] / an - u[i]) * (dt / 0.4f);
            vnorm(u);
        }
        jolt = jolt * 0.94f;
        if (dyn > jolt) jolt = dyn;

        xSemaphoreTake(s_mux, portMAX_DELAY);
        float us[3], ws[3];
        for (int r = 0; r < 3; r++) {
            us[r] = s_M[r][0] * u[0] + s_M[r][1] * u[1] + s_M[r][2] * u[2];
            ws[r] = s_M[r][0] * w[0] + s_M[r][1] * w[1] + s_M[r][2] * w[2];
        }
        ImuData *p = &s_pub;
        p->ok = true;
        p->axes_cal = s_axes_cal;
        memcpy(p->up, us, sizeof us);
        memcpy(p->up_sensor, u, sizeof u);
        float sx = us[0] < -1 ? -1 : (us[0] > 1 ? 1 : us[0]);
        p->lean_deg = asinf(-sx) * 57.29578f;
        p->pitch_deg = atan2f(us[2], us[1]) * 57.29578f;
        p->planar = sqrtf(us[0] * us[0] + us[1] * us[1]);
        if (p->planar > 0.12f) p->theta_deg = atan2f(us[0], us[1]) * 57.29578f;
        p->gyro_dps = vlen(w);
        p->spin_dps = ws[2];
        p->jolt_g = jolt;
        p->acc_g = an;
        p->still_s = still;
        /* rotation about the vertical: gyro projected on "up" (works in any mounting) */
        const float yr = w[0] * u[0] + w[1] * u[1] + w[2] * u[2];
        p->yaw_rate_dps = yr;
        if (init && fabsf(yr) > 0.4f) {
            yaw += yr * dt;
            if (yaw > 180.0f) yaw -= 360.0f;
            if (yaw < -180.0f) yaw += 360.0f;
        }
        p->yaw_deg = yaw;
        p->samples = samples;
        p->errors = errors;
        xSemaphoreGive(s_mux);
    }
}

void imu_start(void)
{
    s_mux = xSemaphoreCreateMutex();
    memset(&s_pub, 0, sizeof s_pub);
    s_pub.up[1] = 1;
    s_pub.planar = 1;
    load_axes();

    s_bus = board_i2c_bus();
    if (!s_bus) return;

    i2c_device_config_t dc = {};
    dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dc.device_address = IMU_I2C_ADDR;
    dc.scl_speed_hz = IMU_I2C_HZ;
    if (i2c_master_bus_add_device(s_bus, &dc, &s_dev) != ESP_OK) { ESP_LOGE(TAG, "I2C device add failed"); return; }

    xTaskCreatePinnedToCore(imu_task, "imu", 4096, NULL, 6, &s_task, 0);
}

void imu_get(ImuData *out)
{
    xSemaphoreTake(s_mux, portMAX_DELAY);
    *out = s_pub;
    xSemaphoreGive(s_mux);
}

uint32_t imu_stack_free(void) { return s_task ? uxTaskGetStackHighWaterMark(s_task) : 0; }
