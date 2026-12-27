/**
 * gps -- u-blox UBX receiver on a UART (own task, incremental parser).
 *
 * Only real receiver data is ever reported: position fields are flagged
 * invalid whenever the receiver does not claim a fix or stops talking.
 */
#pragma once
#include <stdint.h>

enum GpsState : uint8_t {
    GPS_NO_DATA,   /* receiver silent / not connected */
    GPS_SEARCHING, /* talking, no fix yet */
    GPS_FIX_2D,
    GPS_FIX_3D,
    GPS_LOST,      /* had a fix, lost it recently */
};

struct GpsSat {
    uint8_t gnss;  /* 0 GPS, 1 SBAS, 2 Galileo, 3 BeiDou, 5 QZSS, 6 GLONASS */
    uint8_t sv;
    uint8_t cno;   /* dBHz */
    int8_t  elev;  /* deg */
    int16_t azim;  /* deg */
    bool    used;
};

struct GpsData {
    GpsState state;
    bool   pos_valid;      /* lat/lon are live */
    bool   has_last;       /* lat/lon hold a last-known position */
    bool   alt_valid;
    bool   course_valid;   /* moving fast enough for course to mean something */
    bool   time_valid;
    double lat, lon;
    float  alt_m, speed_mps, course_deg, hacc_m, pdop;
    uint8_t num_sv;
    uint8_t hour, min, sec;
    float  trip_m;         /* distance travelled since boot / reset */
    float  rate_hz;        /* measured navigation rate */
    uint32_t pvt_age_ms;
    uint32_t frames, bytes, ck_err;
    bool   sat_fresh;      /* per-satellite data (UBX-NAV-SAT) is current */
    uint8_t sat_n, sat_used;
    GpsSat sats[40];
};

void gps_start(void);
void gps_get(GpsData *out);
void gps_trip_reset(void);
/* Copy the breadcrumb trail (east, north metres from the first fix). */
int  gps_trail(float *xy, int max_points);
uint32_t gps_stack_free(void);
