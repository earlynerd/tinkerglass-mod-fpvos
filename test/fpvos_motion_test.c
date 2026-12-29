/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "../include/fpvos_motion.h"

#define CHECK(x) do { if (!(x)) { printf("%s:%d: %s\n", __FILE__, __LINE__, #x); return 1; } } while (0)

static void le16(uint8_t *p, int v) { p[0] = (uint8_t)v, p[1] = (uint8_t)(v >> 8); }

/* an Annex B picture: a slice, then the SEI as kestrel-air writes it, with emulation prevention */
static size_t picture(uint8_t *out, int gx, int gy, int gz, unsigned samples) {
    uint8_t msg[1024] = { 0 };
    const unsigned size = 42u + samples * 14u;
    size_t n = 0;
    msg[n++] = 5;
    for (unsigned left = size; ; left -= 255u) {
        msg[n++] = (uint8_t)(left < 255u ? left : 255u);
        if (left < 255u) break;
    }
    uint8_t *p = msg + n;
    memcpy(p, "kestrel-air-IMU1", 16);
    p[16] = 1;
    le16(p + 36, (int)samples), le16(p + 38, 164); /* 16.4 LSB a degree a second */
    for (unsigned k = 0; k < samples; k++) {
        uint8_t *s = p + 42 + k * 14;
        le16(s, (int)(k * 1000u));
        le16(s + 2, gx), le16(s + 4, gy), le16(s + 6, gz);
    }
    n += size;
    msg[n++] = 0x80;
    size_t at = 0, zeros = 0;
    static const uint8_t head[] = { 0, 0, 0, 1, 0x26, 1, 0xaa, 0xbb, 0xcc, 0, 0, 1, 0x50, 1 }; /* IDR, then a suffix SEI */
    memcpy(out, head, sizeof head), at = sizeof head;
    for (size_t i = 0; i < n; i++) {
        if (zeros >= 2 && msg[i] <= 3) out[at++] = 3, zeros = 0;
        out[at++] = msg[i];
        zeros = msg[i] ? 0 : zeros + 1;
    }
    return at;
}

int main(void) {
    fpvos_motion_in in;
    memset(&in, 0, sizeof in);
    float w[2];
    CHECK(!fpvos_motion_rates(&in, 1000000u, w) && w[0] == 0.0f && w[1] == 0.0f);

    /* the flight controller's gyro: pitch nose down and yaw nose left there, the other way here */
    uint8_t raw[18] = { 0 };
    le16(raw + 8, -1640), le16(raw + 10, -820);
    fpvos_motion_raw_imu(&in, raw, sizeof raw, 1000000u);
    CHECK(fpvos_motion_rates(&in, 1000000u, w) && fabsf(w[0] - 100.0f) < 0.1f && fabsf(w[1] - 50.0f) < 0.1f);
    CHECK(!fpvos_motion_rates(&in, 1000000u + FPVOS_MOTION_FC_US + 1u, w));
    fpvos_motion_variant(&in, (const uint8_t *)"INAV", 4);
    le16(raw + 8, -100), le16(raw + 10, 0);
    fpvos_motion_raw_imu(&in, raw, sizeof raw, 1000000u);
    CHECK(fpvos_motion_rates(&in, 1000000u, w) && w[0] == 100.0f);
    fpvos_motion_raw_imu(&in, raw, 11, 5000000u); /* too short: not taken */
    CHECK(in.fc_n == 2u);

    /* the camera IMU wins while it sends; samples with zeros in them need the prevention bytes taken out */
    static uint8_t au[4096];
    size_t n = picture(au, 328, -164, 0, 30);
    fpvos_motion_picture(&in, au, n, 0, 1000000u);
    CHECK(in.cam_n == 1u && fpvos_motion_rates(&in, 1000000u, w));
    CHECK(fabsf(w[0] + 20.0f) < 0.1f && fabsf(w[1] + 10.0f) < 0.1f); /* pitch -g0, yaw g1 */
    fpvos_motion_picture(&in, au, n, 1, 1000000u);
    CHECK(fabsf(in.cam[0] - 20.0f) < 0.1f && fabsf(in.cam[1] - 10.0f) < 0.1f);
    CHECK(fpvos_motion_rates(&in, 1000000u + FPVOS_MOTION_CAM_US + 1u, w) && w[0] == 100.0f); /* back to the FC's */
    /* a picture without it, cut short, or noise: nothing taken */
    const unsigned had = in.cam_n;
    fpvos_motion_picture(&in, au, 12, 0, 1000000u);
    fpvos_motion_picture(&in, au, n / 2, 0, 1000000u);
    for (int round = 0; round < 2000; round++) {
        uint8_t junk[96];
        for (size_t i = 0; i < sizeof junk; i++) junk[i] = (uint8_t)(rand() % 5 ? rand() % 4 : rand());
        float g[3];
        (void)fpvos_motion_sei_nal(junk, (size_t)(rand() % sizeof junk), g);
        fpvos_motion_picture(&in, junk, (size_t)(rand() % sizeof junk), 0, 1000000u);
    }
    CHECK(in.cam_n == had);

    CHECK(fpvos_motion_slide(2.9f, 0.12f) == 0.0f);
    CHECK(fabsf(fpvos_motion_slide(360.0f, 0.12f) + 0.12f) < 1e-6f);
    CHECK(fpvos_motion_slide(-1000.0f, 0.12f) == 0.12f);

    /* a steady turn right at MEDIUM: the panels go left by 0.12 units (49 pixels), and come back after it */
    memset(&in, 0, sizeof in);
    fpvos_motion m;
    memset(&m, 0, sizeof m);
    int ox = 0, oy = 0;
    uint64_t t = 1000000u;
    for (int i = 0; i < 90; i++, t += FPVOS_MOTION_STEP_US) {
        in.fc[0] = 0.0f, in.fc[1] = 360.0f, in.fc_us = t;
        fpvos_motion_step(&m, &in, 1.0f, t, &ox, &oy);
        CHECK(ox <= 0 && ox >= -70); /* it may overshoot, not run away */
    }
    CHECK(ox == -49 && oy == 0);
    for (int i = 0; i < 90; i++, t += FPVOS_MOTION_STEP_US) fpvos_motion_step(&m, &in, 1.0f, t, &ox, &oy);
    CHECK(ox == 0 && oy == 0 && m.vx == 0.0f && m.x == 0.0f);
    /* nose up: the panels go down; a long gap does not blow the spring up */
    in.fc[0] = 360.0f, in.fc[1] = 0.0f;
    for (int i = 0; i < 90; i++, t += 500000u) {
        in.fc_us = t;
        fpvos_motion_step(&m, &in, 3.0f, t, &ox, &oy);
        CHECK(oy >= -220 && oy <= 220);
    }
    CHECK(oy == 147 && ox == 0);
    puts("fpvos_motion_test: ok");
    return 0;
}
