/*
 * fpvos_enlarge.c — see fpvos_enlarge.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include "fpvos_enlarge.h"

#include <dlfcn.h>
#include <stddef.h>
#include <string.h>
#include <time.h>

typedef struct { uint32_t x, y, w, h; } c2d_rect;
typedef struct {
    uint32_t cap;       /* 0: the whole picture, scaled to the output window */
    c2d_rect crop;
    uint32_t more[7];
    void    *frame;
} c2d_plane;
typedef struct {
    uint32_t  blending; /* 0: one plane */
    uint8_t   software, enable[2], pad;
    c2d_plane plane[2];
    uint32_t  cap;
    c2d_rect  window;
    uint32_t  format, rotate, more[9];
    uint32_t  one, pad2;
    void     *out;
    uint32_t  result, pad3;
    uint64_t  pad4;
} c2d_param;
#define C2D_OUT_WINDOW 2u
#define C2D_PLANE_CROP 4u /* a plane's: only its crop rectangle */
#define C2D_NV12       2u

_Static_assert(sizeof(void *) != 8 || (sizeof(c2d_param) == 0xd8 && offsetof(c2d_param, plane[0].frame) == 0x38 &&
               offsetof(c2d_param, plane[1].frame) == 0x70 && offsetof(c2d_param, cap) == 0x78 && offsetof(c2d_param, window) == 0x7c &&
               offsetof(c2d_param, format) == 0x8c && offsetof(c2d_param, one) == 0xb8 && offsetof(c2d_param, out) == 0xc0 &&
               offsetof(c2d_param, result) == 0xc8), "as duss_hal_2d_draw() reads it");

static uint64_t mono_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

int fpvos_enlarge_open(fpvos_enlarge *e, void *hal, int width) {
    memset(e, 0, sizeof *e);
    e->width = (uint32_t)width;
    int (*device_open)(void *, void **) = NULL;
    int (*create)(void *, const uint8_t *, void **) = NULL;
    void *p = dlsym(hal, "duss_hal_2d_draw");
    memcpy(&e->draw, &p, sizeof p);
    p = dlsym(hal, "duss_hal_2d_device_open");
    memcpy(&device_open, &p, sizeof p);
    p = dlsym(hal, "duss_hal_2d_create_instance");
    memcpy(&create, &p, sizeof p);
    static uint64_t zero;
    static const uint8_t config[4] = { 0u, 1u, 1u }; /* the first: draw returns when it is done */
    void *dev = NULL;
    if (!e->draw || !device_open || !create || device_open(&zero, &dev) != 0) return -1;
    return create(dev, config, &e->inst) == 0 ? 0 : -1;
}

int fpvos_enlarge_rows(fpvos_enlarge *e, void *to, void *from, int w, int from_y, int rows, int to_y) {
    c2d_param p;
    memset(&p, 0, sizeof p);
    p.enable[0] = 1u;
    p.plane[0].cap = C2D_PLANE_CROP;
    p.plane[0].crop = (c2d_rect){ 0u, (uint32_t)from_y, (uint32_t)w, (uint32_t)rows };
    p.plane[0].frame = from;
    p.cap = C2D_OUT_WINDOW;
    p.window = (c2d_rect){ 0u, (uint32_t)to_y, (uint32_t)w, (uint32_t)rows };
    p.format = C2D_NV12;
    p.one = 1u;
    p.out = to;
    const int r = e->draw(e->inst, &p);
    return r ? r : (int)p.result;
}

int fpvos_enlarge_picture_to(fpvos_enlarge *e, void *to, void *from, int w, int h) {
    const uint64_t t0 = mono_us();
    c2d_param p;
    memset(&p, 0, sizeof p);
    p.enable[0] = 1u;
    p.plane[0].frame = from;
    p.cap = C2D_OUT_WINDOW;
    p.window = (c2d_rect){ 0u, 0u, (uint32_t)w, (uint32_t)h };
    p.format = C2D_NV12;
    p.one = 1u;
    p.out = to;
    const int r = e->draw(e->inst, &p);
    if (r || p.result) return r ? r : (int)p.result;
    const uint32_t us = (uint32_t)(mono_us() - t0);
    e->n++;
    e->us_sum += us;
    if (us > e->us_worst) e->us_worst = us;
    return 0;
}

int fpvos_enlarge_picture(fpvos_enlarge *e, void *to, void *from) {
    return fpvos_enlarge_picture_to(e, to, from, (int)e->width, FPVOS_ENLARGE_TO_H);
}
