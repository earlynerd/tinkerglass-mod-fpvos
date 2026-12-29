/*
 * fpvos_picture.h — "Picture Size": video and HUD shrink together, black all round, for optics that clip the frame
 * (as in fpvOS). The video goes through the goggles' 2D engine; the HUD's layer is shrunk here.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_PICTURE_H
#define FPVOS_PICTURE_H

#include <stdint.h>
#include <string.h>

#define FPVOS_PICTURE_LEAST 60

/* The size of a w x h picture at `pct` percent: as the 2D engine and the display take it */
static inline void fpvos_picture_dims(int w, int h, int pct, int *out_w, int *out_h) {
    if (pct >= 100) { *out_w = w, *out_h = h; return; }
    if (pct < FPVOS_PICTURE_LEAST) pct = FPVOS_PICTURE_LEAST;
    *out_w = w * pct / 100 & ~15;
    *out_h = h * pct / 100 & ~1;
}

/* A w x h straight-alpha picture, shrunk into the middle of another of the same size; the rest is see-through.
 * `dst` is not `src`. */
static inline void fpvos_picture_shrink(uint32_t *dst, const uint32_t *src, int w, int h, int pct) {
    int sw, sh;
    fpvos_picture_dims(w, h, pct, &sw, &sh);
    const int left = (w - sw) / 2 & ~1, top = (h - sh) / 2 & ~1;
    memset(dst, 0, (size_t)w * (size_t)h * 4u);
    const uint32_t step_x = (uint32_t)(((uint64_t)w << 16) / (uint32_t)sw), step_y = (uint32_t)(((uint64_t)h << 16) / (uint32_t)sh);
    for (int y = 0; y < sh; y++) {
        const uint32_t fy = (uint32_t)y * step_y;
        const int y0 = (int)(fy >> 16), y1 = y0 + 1 < h ? y0 + 1 : y0;
        const uint32_t wy = fy >> 8 & 0xffu;
        const uint32_t *a = src + (size_t)y0 * (size_t)w, *b = src + (size_t)y1 * (size_t)w;
        uint32_t *out = dst + (size_t)(top + y) * (size_t)w + left;
        uint32_t fx = 0;
        for (int x = 0; x < sw; x++, fx += step_x) {
            const int x0 = (int)(fx >> 16), x1 = x0 + 1 < w ? x0 + 1 : x0;
            const uint32_t p[4] = { a[x0], a[x1], b[x0], b[x1] };
            if (!((p[0] | p[1] | p[2] | p[3]) >> 24)) continue; /* most of a HUD */
            const uint32_t wx = fx >> 8 & 0xffu;
            const uint32_t k[4] = { (256u - wx) * (256u - wy), wx * (256u - wy), (256u - wx) * wy, wx * wy };
            uint64_t al = 0, r = 0, g = 0, bl = 0;
            for (int i = 0; i < 4; i++) { /* weighted by alpha: see-through neighbours have no colour */
                const uint64_t q = (uint64_t)k[i] * (p[i] >> 24);
                al += q;
                r += q * (p[i] >> 16 & 0xffu);
                g += q * (p[i] >> 8 & 0xffu);
                bl += q * (p[i] & 0xffu);
            }
            if (!al) continue;
            out[x] = (uint32_t)(al >> 16) << 24 | (uint32_t)(r / al) << 16 | (uint32_t)(g / al) << 8 | (uint32_t)(bl / al);
        }
    }
}

#endif /* FPVOS_PICTURE_H */
