/*
 * fpvos_motion.h — Dynamic HUD: the side panels lag behind the aircraft's turns and spring back.
 *
 * Ported from kestrel-gnd (github.com/gehee/kestrel-gnd, GPL-3.0): the spring and its numbers from
 * msp/msp_osd.cpp, the camera IMU's messages from radio/air_imu.cpp, the axes from motion/imu_stream.cpp.
 * As in its flat frontend the panels stay level: pitch and yaw move them, roll does not tilt them.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_MOTION_INCLUDED
#define FPVOS_MOTION_INCLUDED

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* kestrel's view: 1080 / (2 tan(0.785 / 2) 3.2) pixels to one of the spring's units */
#define FPVOS_MOTION_PX     407.9f
#define FPVOS_MOTION_CAM_US 100000u /* a camera IMU that has said nothing for this long is not used */
#define FPVOS_MOTION_FC_US  200000u /* the same for the flight controller's gyro */
#define FPVOS_MOTION_STEP_US 16667u /* the panels are moved this often */

/* the aircraft's rates, degrees a second: [0] pitch (+ nose up), [1] yaw (+ turning right) */
typedef struct {
    float    cam[2], fc[2];
    uint64_t cam_us, fc_us;
    float    fc_lsb;  /* gyro units a degree a second, 0: Betaflight's */
    unsigned cam_n, fc_n; /* messages taken, for the log */
} fpvos_motion_in;

/* MSP_FC_VARIANT's four letters: INAV sends degrees a second, Betaflight its gyro's own counts */
static inline void fpvos_motion_variant(fpvos_motion_in *in, const uint8_t *p, size_t len) {
    if (len >= 4u) in->fc_lsb = memcmp(p, "INAV", 4) ? 16.4f : 1.0f;
}

/* MSP_RAW_IMU: accelerometer, gyro (roll, pitch nose down, yaw nose left), magnetometer */
static inline void fpvos_motion_raw_imu(fpvos_motion_in *in, const uint8_t *p, size_t len, uint64_t now_us) {
    if (len < 12u) return;
    const float k = 1.0f / (in->fc_lsb > 0.0f ? in->fc_lsb : 16.4f);
    const int16_t pitch = (int16_t)(p[8] | p[9] << 8), yaw = (int16_t)(p[10] | p[11] << 8);
    in->fc[0] = -(float)pitch * k;
    in->fc[1] = -(float)yaw * k;
    in->fc_us = now_us;
    in->fc_n++;
}

/* one SEI NAL unit (its 2-byte header first): the mean of the last 20 ms of kestrel-air's IMU samples, in the
 * sensor's axes, degrees a second. 1: it was that message. */
static inline int fpvos_motion_sei_nal(const uint8_t *nal, size_t len, float gyro[3]) {
    uint8_t rb[2048];
    size_t n = 0u, zeros = 0u;
    for (size_t i = 2u; i < len && n < sizeof rb; i++) { /* emulation prevention bytes out */
        const uint8_t c = nal[i];
        if (zeros >= 2u && c == 3u) { zeros = 0u; continue; }
        rb[n++] = c;
        zeros = c ? 0u : zeros + 1u;
    }
    for (size_t i = 0u; i + 2u <= n && rb[i] != 0x80u;) {
        unsigned type = 0u, size = 0u;
        while (i < n && rb[i] == 0xffu) type += 255u, i++;
        if (i >= n) break;
        type += rb[i++];
        while (i < n && rb[i] == 0xffu) size += 255u, i++;
        if (i >= n) break;
        size += rb[i++];
        if (size > n - i) break;
        const uint8_t *p = rb + i;
        i += size;
        /* UUID | version | flags | u16 picture | u64 capture | u64 first sample | u16 n | u16 gyro LSB per 0.1 dps |
         * u16 accel LSB per g | n x { u16 us after the first, 3 x i16 gyro, 3 x i16 accel } */
        if (type != 5u || size < 42u || memcmp(p, "kestrel-air-IMU1", 16) || p[16] != 1u) continue;
        const unsigned count = p[36] | p[37] << 8, lsb = p[38] | p[39] << 8;
        if (!count || !lsb || 42u + count * 14u > size) continue;
        const uint8_t *last = p + 42u + (count - 1u) * 14u;
        const unsigned newest = last[0] | last[1] << 8;
        float sum[3] = { 0.0f, 0.0f, 0.0f };
        unsigned used = 0u;
        for (unsigned k = count; k--;) {
            const uint8_t *s = p + 42u + k * 14u;
            if (newest - (unsigned)(s[0] | s[1] << 8) > 20000u) break;
            for (int a = 0; a < 3; a++) sum[a] += (float)(int16_t)(s[2 + 2 * a] | s[3 + 2 * a] << 8);
            used++;
        }
        for (int a = 0; a < 3; a++) gyro[a] = sum[a] / (float)used * 10.0f / (float)lsb;
        return 1;
    }
    return 0;
}

/* a picture, Annex B: kestrel-air puts the message after the last slice, so it is looked for from the end.
 * `turned`: the camera is set to 180 degrees. The camera's tilt on the airframe is not known here and taken as 0. */
static inline void fpvos_motion_picture(fpvos_motion_in *in, const uint8_t *d, size_t len, int turned, uint64_t now_us) {
    size_t end = len;
    for (size_t i = len; i >= 5u; i--) {
        const size_t at = i - 5u; /* 00 00 01, then the 2-byte header */
        if (d[at] || d[at + 1u] || d[at + 2u] != 1u) continue;
        const unsigned type = d[at + 3u] >> 1 & 63u;
        if (type < 32u) return; /* a slice: past where the message would be */
        float g[3];
        if ((type == 39u || type == 40u) && fpvos_motion_sei_nal(d + at + 3u, end - at - 3u, g)) {
            /* into the camera's axes (x right, y down): x = -g0, y = g1; then the aircraft's pitch and yaw */
            in->cam[0] = turned ? g[0] : -g[0];
            in->cam[1] = turned ? -g[1] : g[1];
            in->cam_us = now_us;
            in->cam_n++;
            return;
        }
        end = at;
    }
}

/* the rates to move by: the camera's IMU while it sends, else the flight controller's gyro. 0: neither does */
static inline int fpvos_motion_rates(const fpvos_motion_in *in, uint64_t now_us, float w[2]) {
    w[0] = w[1] = 0.0f;
    if (in->cam_us && now_us - in->cam_us <= FPVOS_MOTION_CAM_US) w[0] = in->cam[0], w[1] = in->cam[1];
    else if (in->fc_us && now_us - in->fc_us <= FPVOS_MOTION_FC_US) w[0] = in->fc[0], w[1] = in->fc[1];
    else return 0;
    return 1;
}

typedef struct {
    float    x, y, vx, vy;
    uint64_t at_us;
} fpvos_motion;

/* against the motion, nothing under 3 deg/s (the gyro's noise), full at 360 deg/s, never past max */
static inline float fpvos_motion_slide(float rate, float max) {
    if (rate > -3.0f && rate < 3.0f) return 0.0f;
    const float v = -(rate / 360.0f) * max;
    return v > max ? max : v < -max ? -max : v;
}

/*
 * One step. `scale`: 0.5 SMALL, 1 MEDIUM, 3 EXTREME. Sets the panels' offset in pixels.
 */
static inline void fpvos_motion_step(fpvos_motion *m, const fpvos_motion_in *in, float scale, uint64_t now_us,
                                     int *ox, int *oy) {
    float w[2];
    (void)fpvos_motion_rates(in, now_us, w);
    const float max = 0.12f * scale;
    float tx = fpvos_motion_slide(w[1], max), ty = fpvos_motion_slide(w[0], max); /* yaw sideways, pitch up and down */
    float dt = m->at_us && now_us > m->at_us ? (float)(now_us - m->at_us) * 1e-6f : 0.0f;
    m->at_us = now_us;
    if (dt > 0.1f) dt = 0.1f;
    /* steps of at most 10 ms: with these constants longer ones run away */
    const int steps = (int)(dt / 0.010f) + 1;
    const float h = dt / (float)steps;
    for (int i = 0; i < steps; i++) {
        m->vx += (-220.0f * (m->x - tx) - 16.0f * m->vx) * h;
        m->vy += (-220.0f * (m->y - ty) - 16.0f * m->vy) * h;
        m->x += m->vx * h;
        m->y += m->vy * h;
    }
    const float ex = m->x - tx, ey = m->y - ty;
    if (ex > -0.0005f && ex < 0.0005f && ey > -0.0005f && ey < 0.0005f && m->vx > -0.005f && m->vx < 0.005f &&
        m->vy > -0.005f && m->vy < 0.005f)
        m->x = tx, m->y = ty, m->vx = m->vy = 0.0f;
    const float px = m->x * FPVOS_MOTION_PX, py = -m->y * FPVOS_MOTION_PX;
    *ox = (int)(px < 0.0f ? px - 0.5f : px + 0.5f);
    *oy = (int)(py < 0.0f ? py - 0.5f : py + 0.5f);
}

#endif /* FPVOS_MOTION_INCLUDED */
