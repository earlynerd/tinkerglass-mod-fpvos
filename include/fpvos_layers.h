/*
 * fpvos_layers.h — the HUD as layers, put together and sent only where it changed.
 *
 * The screen layer is 1920 x 1080 x 4 bytes, and most of it is clear. An "ink" says which parts of a picture
 * may not be: one span a row in each half of the screen. Clearing, composing and copying work on those spans
 * only. The side panels are a layer of their own under everything else, so that they can be moved (fpvos_motion.h)
 * without drawing anything again.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_LAYERS_INCLUDED
#define FPVOS_LAYERS_INCLUDED

#include <stdint.h>
#include <string.h>

#define FPVOS_INK_W    1920
#define FPVOS_INK_H    1080
#define FPVOS_INK_HALF (FPVOS_INK_W / 2)

/* The panels are drawn wider and taller than the screen, so that no gap opens at its edges when they are moved: columns past each side, rows past the foot. */
#define FPVOS_PAN_MX       320
#define FPVOS_PAN_MB       96
#define FPVOS_PAN_STRIDE   (FPVOS_INK_W + 2 * FPVOS_PAN_MX)
#define FPVOS_PAN_ROWS(y0) (FPVOS_INK_H - (y0) + FPVOS_PAN_MB)

/* [from, to) of each row's two halves; from >= to: nothing there */
typedef struct {
    int16_t from[FPVOS_INK_H][2], to[FPVOS_INK_H][2];
} fpvos_ink;

/* the side panels as drawn last, not moved: rows y0 to the bottom of the screen, straight alpha */
typedef struct {
    const uint32_t *px; /* FPVOS_INK_W + 2 * mx wide; the screen's column 0 is its column mx */
    int y0;
    int mx, rows;       /* rows: how many px has, 0: those down to the screen's foot */
    int on[2];          /* 0: that side shows none */
    int dy[2];          /* each panel's own lift or sink */
    int16_t from[2][FPVOS_INK_H], to[2][FPVOS_INK_H]; /* the screen's columns of px's rows that each panel reaches */
} fpvos_panels;

static inline void fpvos_ink_reset(fpvos_ink *k) { memset(k, 0, sizeof *k); }

static inline void fpvos_ink_full(fpvos_ink *k) {
    for (int y = 0; y < FPVOS_INK_H; y++)
        for (int s = 0; s < 2; s++)
            k->from[y][s] = (int16_t)(s * FPVOS_INK_HALF), k->to[y][s] = (int16_t)((s + 1) * FPVOS_INK_HALF);
}

/* [x0, x1) of row y, anything outside the screen left off */
static inline void fpvos_ink_add(fpvos_ink *k, int y, int x0, int x1) {
    if (y < 0 || y >= FPVOS_INK_H) return;
    for (int s = 0; s < 2; s++) {
        const int lo = s * FPVOS_INK_HALF, hi = lo + FPVOS_INK_HALF;
        const int a = x0 > lo ? x0 : lo, b = x1 < hi ? x1 : hi;
        if (a >= b) continue;
        if (k->from[y][s] >= k->to[y][s]) k->from[y][s] = (int16_t)a, k->to[y][s] = (int16_t)b;
        else {
            if (a < k->from[y][s]) k->from[y][s] = (int16_t)a;
            if (b > k->to[y][s]) k->to[y][s] = (int16_t)b;
        }
    }
}

static inline void fpvos_ink_or(fpvos_ink *k, const fpvos_ink *more) {
    for (int y = 0; y < FPVOS_INK_H; y++)
        for (int s = 0; s < 2; s++)
            if (more->from[y][s] < more->to[y][s]) fpvos_ink_add(k, y, more->from[y][s], more->to[y][s]);
}

static inline uint64_t fpvos_ink_two(const uint32_t *p) {
    uint64_t v;
    memcpy(&v, p, sizeof v);
    return v;
}

/* where px is not clear */
static inline void fpvos_ink_scan(fpvos_ink *k, const uint32_t *px) {
    for (int y = 0; y < FPVOS_INK_H; y++)
        for (int s = 0; s < 2; s++) {
            const uint32_t *p = px + y * FPVOS_INK_W + s * FPVOS_INK_HALF;
            int a = 0, b = FPVOS_INK_HALF;
            while (a + 16 <= b && !(fpvos_ink_two(p + a) | fpvos_ink_two(p + a + 2) | fpvos_ink_two(p + a + 4) |
                                    fpvos_ink_two(p + a + 6) | fpvos_ink_two(p + a + 8) | fpvos_ink_two(p + a + 10) |
                                    fpvos_ink_two(p + a + 12) | fpvos_ink_two(p + a + 14)))
                a += 16;
            while (a < b && !p[a]) a++;
            while (b - 16 >= a && !(fpvos_ink_two(p + b - 2) | fpvos_ink_two(p + b - 4) | fpvos_ink_two(p + b - 6) |
                                    fpvos_ink_two(p + b - 8) | fpvos_ink_two(p + b - 10) | fpvos_ink_two(p + b - 12) |
                                    fpvos_ink_two(p + b - 14) | fpvos_ink_two(p + b - 16)))
                b -= 16;
            while (b > a && !p[b - 1]) b--;
            k->from[y][s] = (int16_t)(a < b ? s * FPVOS_INK_HALF + a : 0);
            k->to[y][s] = (int16_t)(a < b ? s * FPVOS_INK_HALF + b : 0);
        }
}

static inline void fpvos_ink_clear(uint32_t *px, const fpvos_ink *k) {
    for (int y = 0; y < FPVOS_INK_H; y++)
        for (int s = 0; s < 2; s++)
            if (k->from[y][s] < k->to[y][s])
                memset(px + y * FPVOS_INK_W + k->from[y][s], 0, (size_t)(k->to[y][s] - k->from[y][s]) * 4u);
}

static inline void fpvos_ink_copy(uint32_t *to, const uint32_t *from, const fpvos_ink *k) {
    for (int y = 0; y < FPVOS_INK_H; y++)
        for (int s = 0; s < 2; s++)
            if (k->from[y][s] < k->to[y][s]) {
                const int at = y * FPVOS_INK_W + k->from[y][s];
                memcpy(to + at, from + at, (size_t)(k->to[y][s] - k->from[y][s]) * 4u);
            }
}

static inline int fpvos_layers_round(float v) { return (int)(v < 0.0f ? v - 0.5f : v + 0.5f); }

/* The panels moved by (ox, oy): into `out` (NULL: not drawn), and where they land into `k` (NULL: not wanted) */
static inline void fpvos_panels_put(uint32_t *out, fpvos_ink *k, const fpvos_panels *p, int ox, int oy) {
    for (int side = 0; side < 2; side++) {
        if (!p || !p->on[side]) continue;
        const int rows = p->rows ? p->rows : FPVOS_INK_H - p->y0, stride = FPVOS_INK_W + 2 * p->mx;
        for (int r = 0; r < rows; r++) {
            if (p->from[side][r] >= p->to[side][r]) continue;
            const int y = r + p->y0 + p->dy[side] + oy;
            if (y < 0 || y >= FPVOS_INK_H) continue;
            int from = p->from[side][r] + ox, to = p->to[side][r] + ox;
            if (from < 0) from = 0;
            if (to > FPVOS_INK_W) to = FPVOS_INK_W;
            if (from >= to) continue;
            if (out) memcpy(out + y * FPVOS_INK_W + from, p->px + r * stride + p->mx + from - ox, (size_t)(to - from) * 4u);
            if (k) fpvos_ink_add(k, y, from, to);
        }
    }
}

/* straight alpha: f over b */
static inline uint32_t fpvos_over(uint32_t f, uint32_t b) {
    const uint32_t fa = f >> 24, ba = b >> 24;
    if (!fa) return b;
    if (fa == 255u || !ba) return f;
    const uint32_t under = (ba * (255u - fa) + 127u) / 255u, a = fa + under;
    uint32_t out = a << 24;
    for (int sh = 0; sh < 24; sh += 8)
        out |= (((f >> sh & 255u) * fa + (b >> sh & 255u) * under + a / 2u) / a) << sh;
    return out;
}

/* What is in `out`, between one composing and the next */
typedef struct {
    fpvos_ink ink;    /* where `out` is not clear */
    fpvos_ink panels; /* where its panels are */
} fpvos_composed;

/*
 * `out` = the panels (NULL: none) moved by (ox, oy), with `fixed` over them. `whole` 0: only the panels
 * have moved, so only where they were and are now is done again; 1: `fixed` or the panels have been drawn anew.
 * `dirty` comes back as what of `out` was written.
 */
static inline void fpvos_compose(fpvos_composed *c, uint32_t *out, const fpvos_panels *p, const uint32_t *fixed,
                                 const fpvos_ink *fixed_ink, int ox, int oy, int whole, fpvos_ink *dirty) {
    fpvos_ink now;
    fpvos_ink_reset(&now);
    fpvos_panels_put(NULL, &now, p, ox, oy);
    if (whole) {
        *dirty = c->ink;
        fpvos_ink_or(dirty, fixed_ink);
    } else *dirty = c->panels;
    fpvos_ink_or(dirty, &now);
    fpvos_ink_clear(out, dirty);
    fpvos_panels_put(out, NULL, p, ox, oy);
    for (int y = 0; y < FPVOS_INK_H; y++)
        for (int s = 0; s < 2; s++) {
            const int a = dirty->from[y][s] > fixed_ink->from[y][s] ? dirty->from[y][s] : fixed_ink->from[y][s];
            const int b = dirty->to[y][s] < fixed_ink->to[y][s] ? dirty->to[y][s] : fixed_ink->to[y][s];
            for (int x = a; x < b; x++) {
                const uint32_t f = fixed[y * FPVOS_INK_W + x];
                if (f) out[y * FPVOS_INK_W + x] = fpvos_over(f, out[y * FPVOS_INK_W + x]);
            }
        }
    c->panels = now;
    c->ink = *fixed_ink;
    fpvos_ink_or(&c->ink, &now);
}

#endif /* FPVOS_LAYERS_INCLUDED */
