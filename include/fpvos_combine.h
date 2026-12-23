/* Two or four antennas to one signal, before the resampler. For each quarter of a block the DSP measures how the antennas'
 * samples go together (op 5 for 2-ant 16-bit, op 7 for 4-ant 8-bit in dsp/ceva/build_fpvos_dsp.py), the bridge makes a weight
 * for each antenna from it, and the DSP adds them up with these. Whole numbers only, and no 64-bit division: the weights are
 * made on the bridge; the host tests run the same code, and fpvos_comb_measure[4]() / fpvos_comb_add[4]() are the DSP's part
 * in C, bit for bit.
 *
 * Each antenna has a DC offset of its own, up to ten times the noise at low gain and different from block to block. It is
 * taken out of the measurement and of the sum: with weights that change within a block it would jump, and spread over all tones.
 *
 * What the quarter has more than the quietest one of late is the signal: that takes the noise and a steady interferer out of
 * the measurement. The weights are for the most signal over noise, and they are turned and sized so that the signal goes on
 * through the change as it was: the receiver learns the channel once a burst. Antennas that clip the converter are excluded
 * with hysteresis so a saturated near-field chain never poisons the sum.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_COMBINE_H
#define FPVOS_COMBINE_H

#include <stdint.h>

#ifndef FPVOS_COMB_FN
#define FPVOS_COMB_FN         static inline
#endif
#define FPVOS_COMB_MAX        4u        /* max antennas supported (2 or 4) */
#define FPVOS_COMB_PAIRS      6u        /* 4*(4-1)/2 upper-triangular pairs: (0,1),(0,2),(0,3),(1,2),(1,3),(2,3) */
#define FPVOS_COMB_PARTS      4u        /* quarters of a block */
#define FPVOS_COMB_PART       1400      /* samples at 5.6 MS/s */
#define FPVOS_COMB_LEAST      200       /* of a burst's in the block's last part, to measure it there */
#define FPVOS_COMB_AGE        128u      /* blocks, after which the quietest part is looked for anew */
#define FPVOS_COMB_FIRST      16384     /* the weights' sizes together at a burst's start: as loud as one antenna without weights */
#define FPVOS_COMB_MOST       24000     /* and at most. Below 2^15 nothing can overflow */
#define FPVOS_COMB_FLOOR      48        /* the least noise believed in */

/* A part as the DSP measures it: samples times 2^up, products / 2^15, summed; x: of x_i conj(x_j); and the samples' own sums.
 * 4-ant 8-bit mode also appends 4 per-antenna clipped-component counts (out of 2 * FPVOS_COMB_TAKEN = 2816). */
#define FPVOS_COMB_RAW_WORDS  9u        /* 2-ant: up, p[2], x01[2], sum[2][2] */
#define FPVOS_COMB_RAW4_WORDS 29u       /* 4-ant: up, p[4], x[6][2], sum[4][2], clip[4] */
#define FPVOS_COMB_TAKEN      1408      /* samples in these sums */
#define FPVOS_COMB_CLIP_THR   0x07c0u   /* 12-bit |x| >= 1984 (8-bit |b8| >= 124) counts as clipped */
#define FPVOS_COMB_CLIP_HI    28u       /* >= 1.0% of 2816 I/Q components clipped -> exclude antenna */
#define FPVOS_COMB_CLIP_LO    8u        /* < 0.3% clipped -> re-admit antenna (hysteresis) */

typedef struct {
    int32_t  p[FPVOS_COMB_MAX];
    int32_t  x[FPVOS_COMB_PAIRS][2];    /* counts^2 / 16, whatever `up` was */
    uint16_t clip[FPVOS_COMB_MAX];      /* clipped I/Q components (0..2816); 0 in 2-ant legacy mode */
} fpvos_comb_cov;

typedef struct {
    uint32_t       n;                   /* active antennas: 2 or 4 */
    uint32_t       in_burst, age;
    uint32_t       excl;                /* bitmask of antennas excluded for clipping (with hysteresis) */
    int32_t        w[FPVOS_COMB_MAX][2];/* the last weights, 2^15 is 1; the sum of w x is the signal */
    int64_t        least[2];            /* the quietest part's power: until now since the last change, and before that */
    fpvos_comb_cov quiet[2];
} fpvos_comb;

/* The noise is no longer what it was (another gain) */
FPVOS_COMB_FN void fpvos_comb_forget(fpvos_comb *c) {
    c->age = 0u;
    c->least[0] = c->least[1] = INT64_MAX;
}

FPVOS_COMB_FN void fpvos_comb_init_n(fpvos_comb *c, uint32_t n, uint32_t first) {
    fpvos_comb_forget(c);
    c->n = (n > 2u) ? FPVOS_COMB_MAX : 2u;
    c->in_burst = 0u;
    c->excl = 0u;
    if (first >= c->n) first = 0u;
    for (uint32_t i = 0u; i < FPVOS_COMB_MAX; i++) {
        c->w[i][0] = (i == first) ? FPVOS_COMB_FIRST : 0;
        c->w[i][1] = 0;
    }
}

static inline void fpvos_comb_init(fpvos_comb *c, uint32_t first) {
    fpvos_comb_init_n(c, 2u, first);
}

FPVOS_COMB_FN int32_t fpvos_comb_scale(int32_t v, int32_t s) {
    return s >= 0 ? v * (1 << s) : v >> -s;
}

FPVOS_COMB_FN int32_t fpvos_comb_dc_term(int32_t a, int32_t b, int32_t c, int32_t d) {
    return (int32_t)((((int64_t)a * c + (int64_t)b * d) * (FPVOS_COMB_TAKEN / 16)) >> 20);
}

FPVOS_COMB_FN void fpvos_comb_read_n(const volatile int32_t *raw, uint32_t n, fpvos_comb_cov *r) {
    const int32_t s = 11 - 2 * raw[0];
    const uint32_t np = n * (n - 1u) / 2u;
    const uint32_t sum_off = 1u + n + 2u * np;
    int32_t m[2u * FPVOS_COMB_MAX];
    for (uint32_t i = 0u; i < 2u * n; i++) m[i] = raw[sum_off + i] * 8 / (FPVOS_COMB_TAKEN / 128);
    for (uint32_t i = 0u; i < n; i++) {
        const int32_t u = fpvos_comb_scale(raw[1u + i], s);
        const int32_t d = fpvos_comb_dc_term(m[2u * i], m[2u * i + 1u], m[2u * i], m[2u * i + 1u]);
        r->p[i] = u > d ? u - d : 0;
        r->clip[i] = n > 2u ? (uint16_t)raw[sum_off + 2u * n + i] : 0u;
    }
    for (uint32_t i = 0u, k = 0u; i < n; i++) {
        for (uint32_t j = i + 1u; j < n; j++, k++) {
            const int32_t dcr = fpvos_comb_dc_term(m[2u * i], m[2u * i + 1u], m[2u * j], m[2u * j + 1u]);
            const int32_t dci = fpvos_comb_dc_term(m[2u * i + 1u], -m[2u * i], m[2u * j], m[2u * j + 1u]);
            r->x[k][0] = fpvos_comb_scale(raw[1u + n + 2u * k], s) - dcr;
            r->x[k][1] = fpvos_comb_scale(raw[1u + n + 2u * k + 1u], s) - dci;
        }
    }
}

static inline void fpvos_comb_read(const volatile int32_t raw[FPVOS_COMB_RAW_WORDS], fpvos_comb_cov *r) {
    fpvos_comb_read_n(raw, 2u, r);
}

/* What a block's offsets come to in each part of the sum, for fpvos_comb_add[4]().
 * `raw` has stride `stride` (FPVOS_COMB_RAW_WORDS for n=2, FPVOS_COMB_RAW4_WORDS for n=4). */
FPVOS_COMB_FN void fpvos_comb_offset_n(const volatile int32_t *raw, uint32_t stride, uint32_t n, uint32_t deaf,
                                       const int32_t w[FPVOS_COMB_PARTS][FPVOS_COMB_MAX][2],
                                       int32_t less[FPVOS_COMB_PARTS][2]) {
    const uint32_t all = (1u << FPVOS_COMB_PARTS) - 1u;
    const uint32_t sum_off = 1u + n + n * (n - 1u);
    int32_t m[2u * FPVOS_COMB_MAX];
    int32_t cnt = 0;
    for (uint32_t i = 0u; i < 2u * n; i++) m[i] = 0;
    if ((deaf & all) == all) deaf = 0u;
    for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
        if (deaf >> k & 1u) continue;
        for (uint32_t i = 0u; i < 2u * n; i++) m[i] += raw[k * stride + sum_off + i];
        cnt++;
    }
    for (uint32_t i = 0u; i < 2u * n; i++) m[i] = m[i] * 8 / (cnt * (FPVOS_COMB_TAKEN / 128));
    for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
        int64_t re = 1 << 20, im = 1 << 20; /* rounded */
        for (uint32_t i = 0u; i < n; i++) {
            re += (int64_t)m[2u * i] * w[k][i][0] - (int64_t)m[2u * i + 1u] * w[k][i][1];
            im += (int64_t)m[2u * i] * w[k][i][1] + (int64_t)m[2u * i + 1u] * w[k][i][0];
        }
        less[k][0] = (int32_t)(re >> 21);
        less[k][1] = (int32_t)(im >> 21);
    }
}

/* sum of |v| across `n` antennas, a little too much at most */
FPVOS_COMB_FN int32_t fpvos_comb_size_n(const int32_t v[][2], uint32_t n) {
    int32_t s = 0;
    for (uint32_t i = 0u; i < n; i++) {
        const int32_t a = v[i][0] < 0 ? -v[i][0] : v[i][0], b = v[i][1] < 0 ? -v[i][1] : v[i][1];
        s += a > b ? a + b / 2 : b + a / 2;
    }
    return s;
}

static inline int32_t fpvos_comb_size(const int32_t v[2][2]) {
    return fpvos_comb_size_n(v, 2u);
}

/* t to v, so that the largest part has 14 bits. 0: nothing there */
FPVOS_COMB_FN int fpvos_comb_norm_n(int64_t t[FPVOS_COMB_MAX][2], int32_t v[FPVOS_COMB_MAX][2], uint32_t n) {
    int64_t all = 0;
    for (uint32_t i = 0u; i < 2u * n; i++) {
        const int64_t x = t[i >> 1][i & 1u];
        all |= x < 0 ? -x : x;
    }
    if (all == 0) return 0;
    /* one by one: the bridge has no 64-bit shift by a variable either */
    for (; all >= 1 << 14; all >>= 1) for (uint32_t i = 0u; i < 2u * n; i++) t[i >> 1][i & 1u] >>= 1;
    for (; all < 1 << 13; all *= 2) for (uint32_t i = 0u; i < 2u * n; i++) t[i >> 1][i & 1u] *= 2;
    for (uint32_t i = 0u; i < 2u * n; i++) v[i >> 1][i & 1u] = (int32_t)t[i >> 1][i & 1u];
    return 1;
}

/* t = S v (Hermitian n x n) */
FPVOS_COMB_FN void fpvos_comb_times_n(const fpvos_comb_cov *s, uint32_t n,
                                      const int32_t v[FPVOS_COMB_MAX][2], int64_t t[FPVOS_COMB_MAX][2]) {
    for (uint32_t i = 0u; i < n; i++) {
        t[i][0] = (int64_t)s->p[i] * v[i][0];
        t[i][1] = (int64_t)s->p[i] * v[i][1];
    }
    for (uint32_t i = 0u, k = 0u; i < n; i++) {
        for (uint32_t j = i + 1u; j < n; j++, k++) {
            const int32_t re = s->x[k][0], im = s->x[k][1];
            t[i][0] += (int64_t)re * v[j][0] - (int64_t)im * v[j][1];
            t[i][1] += (int64_t)re * v[j][1] + (int64_t)im * v[j][0];
            t[j][0] += (int64_t)re * v[i][0] + (int64_t)im * v[i][1];
            t[j][1] += (int64_t)re * v[i][1] - (int64_t)im * v[i][0];
        }
    }
}

/* Update per-antenna clipping exclusion mask with hysteresis (exclude >= 5% clipped when another
 * chain has >= 1/64 of the strongest power; re-admit < 2% clipped on full burst quarters only so
 * a partial burst-edge quarter never falsely re-admits a saturated antenna). */
FPVOS_COMB_FN uint32_t fpvos_comb_clip_mask(uint32_t prev, const fpvos_comb_cov *r, uint32_t n, int readmit) {
    uint32_t excl = prev & ((1u << n) - 1u);
    int32_t max_p = 0;
    for (uint32_t i = 0u; i < n; i++) {
        if (r->p[i] > max_p) max_p = r->p[i];
        if (r->clip[i] >= FPVOS_COMB_CLIP_HI) excl |= 1u << i;
        else if (readmit && r->clip[i] < FPVOS_COMB_CLIP_LO) excl &= ~(1u << i);
    }
    if (!excl) return 0u;
    /* Safety guard: keep at least one antenna with >= 1/1024 (-30 dB) of max_p */
    const int32_t min_p = max_p >> 10;
    uint32_t ok = 0u;
    for (uint32_t i = 0u; i < n; i++) {
        if (!(excl >> i & 1u) && r->p[i] >= min_p && r->p[i] > 0) ok = 1u;
    }
    if (!ok) {
        uint32_t best_i = 0u;
        uint32_t best_c = 0xffffffffu;
        for (uint32_t i = 0u; i < n; i++) {
            if (r->p[i] >= min_p && (uint32_t)r->clip[i] < best_c) best_c = r->clip[i], best_i = i;
        }
        excl &= ~(1u << best_i);
    }
    return excl;
}

/* New weights from a part of a burst; `flags`: bit 0 = first part of burst, bit 1 = allow clip re-admit */
FPVOS_COMB_FN void fpvos_comb_weigh(fpvos_comb *c, const fpvos_comb_cov *r, int flags) {
    int start = flags & 1;
    const uint32_t n = c->n;
    const uint32_t np = n * (n - 1u) / 2u;
    const fpvos_comb_cov *q = &c->quiet[c->least[1] < c->least[0]];
    if (c->least[0] == INT64_MAX && c->least[1] == INT64_MAX) return;
    const uint32_t prev_excl = c->excl;
    c->excl = fpvos_comb_clip_mask(prev_excl, r, n, (flags >> 1) & 1);
    fpvos_comb_cov s;
    int32_t g[FPVOS_COMB_MAX], v[FPVOS_COMB_MAX][2], u[FPVOS_COMB_MAX][2];
    int64_t t[FPVOS_COMB_MAX][2];
    int32_t low = INT32_MAX, best = 0;
    uint32_t top = 0u, all = 0u;
    for (uint32_t i = 0u; i < n; i++) {
        if (c->excl >> i & 1u) {
            s.p[i] = 0;
        } else {
            if (q->p[i] < low) low = q->p[i];
            s.p[i] = r->p[i] > q->p[i] ? (r->p[i] - q->p[i]) / 2 : 0;
            all |= (uint32_t)s.p[i];
        }
    }
    if (low == INT32_MAX || low < FPVOS_COMB_FLOOR) low = FPVOS_COMB_FLOOR;
    for (uint32_t i = 0u, k = 0u; i < n; i++) {
        for (uint32_t j = i + 1u; j < n; j++, k++) {
            if ((c->excl >> i & 1u) || (c->excl >> j & 1u)) {
                s.x[k][0] = s.x[k][1] = 0;
            } else {
                for (uint32_t p = 0u; p < 2u; p++) {
                    const int32_t d = r->x[k][p] / 2 - q->x[k][p] / 2;
                    s.x[k][p] = d;
                    all |= (uint32_t)(d < 0 ? -d : d);
                }
            }
        }
    }
    for (; all >= (1u << 17); all >>= 1) {
        for (uint32_t i = 0u; i < n; i++) s.p[i] >>= 1;
        for (uint32_t k = 0u; k < np; k++) s.x[k][0] >>= 1, s.x[k][1] >>= 1;
    }
    for (uint32_t i = 0u; i < n; i++) { /* less noise counts for more */
        if (c->excl >> i & 1u) { g[i] = 0; continue; }
        int32_t mine = q->p[i] > low ? q->p[i] : low, least = low;
        for (; mine >= 1 << 19; mine >>= 1) least >>= 1;
        g[i] = (least << 12) / mine;
        const int32_t snr = (int32_t)(((int64_t)s.p[i] * g[i]) >> 12);
        if (snr > best) best = snr, top = i;
    }
    if (best == 0) return;
    for (uint32_t i = 0u; i < n; i++) v[i][0] = (i == top) ? (1 << 13) : 0, v[i][1] = 0;
    for (int k = 0; k < 4; k++) { /* the first round: how the others go with the best one */
        fpvos_comb_times_n(&s, n, (const int32_t (*)[2])v, t);
        if (k == 3) break;
        for (uint32_t i = 0u; i < n; i++) t[i][0] *= g[i], t[i][1] *= g[i];
        if (!fpvos_comb_norm_n(t, v, n)) return;
    }
    if (!fpvos_comb_norm_n(t, u, n)) return; /* the channel, but for its phase */
    int32_t f[2] = { 1 << 14, 0 };
    if (!start) { /* f v* u = w u, the last weights */
        int64_t a = 0, b[2] = { 0, 0 };
        for (uint32_t i = 0u; i < n; i++) {
            a += (int64_t)v[i][0] * u[i][0] + (int64_t)v[i][1] * u[i][1];
            b[0] += (int64_t)c->w[i][0] * u[i][0] - (int64_t)c->w[i][1] * u[i][1];
            b[1] += (int64_t)c->w[i][0] * u[i][1] + (int64_t)c->w[i][1] * u[i][0];
        }
        const int32_t by = (int32_t)(a >> 16);
        if (by <= 0) return;
        const int32_t f0 = (int32_t)(b[0] >> 2) / by, f1 = (int32_t)(b[1] >> 2) / by;
        if (f0 != 0 || f1 != 0) f[0] = f0, f[1] = f1;
        else start = 1; /* e.g. previously sole antenna just clipped and was excluded */
    }
    for (uint32_t i = 0u; i < n; i++) {
        u[i][0] = (int32_t)(((int64_t)f[0] * v[i][0] + (int64_t)f[1] * v[i][1]) >> 14);
        u[i][1] = (int32_t)(((int64_t)f[1] * v[i][0] - (int64_t)f[0] * v[i][1]) >> 14);
    }
    int32_t size = fpvos_comb_size_n((const int32_t (*)[2])u, n);
    for (; size >= 1 << 16; size = fpvos_comb_size_n((const int32_t (*)[2])u, n))
        for (uint32_t i = 0u; i < 2u * n; i++) u[i >> 1][i & 1u] /= 2;
    const int32_t to = start ? FPVOS_COMB_FIRST : size > FPVOS_COMB_MOST ? FPVOS_COMB_MOST : size < 2048 ? 2048 : size;
    if (size == 0) return;
    for (uint32_t i = 0u; i < 2u * n; i++) {
        const int32_t w = u[i >> 1][i & 1u];
        c->w[i >> 1][i & 1u] = to == size ? w : w * to / size;
    }
}

FPVOS_COMB_FN void fpvos_comb_cov_copy(fpvos_comb_cov *dst, const fpvos_comb_cov *src) {
    uint32_t *d = (uint32_t *)(void *)dst;
    const uint32_t *s = (const uint32_t *)(const void *)src;
    for (uint32_t i = 0u; i < (uint32_t)(sizeof(*dst) / sizeof(uint32_t)); i++) {
        d[i] = s[i];
#if defined(__arm__) || defined(__thumb__)
        __asm__ volatile("" ::: "memory");
#endif
    }
}

/* A block's weights. The burst is in the samples from .. to (at 5.6 MS/s, from the block's first on); from > to: it is not
 * known where, and a part half as loud again as the quietest is taken for one. `deaf`: a bit for each part in which our reply
 * had the receivers off: what they give then is not the noise. */
FPVOS_COMB_FN void fpvos_comb_block(fpvos_comb *c, const fpvos_comb_cov r[FPVOS_COMB_PARTS], int32_t from, int32_t to,
                                    uint32_t deaf, int32_t w[FPVOS_COMB_PARTS][FPVOS_COMB_MAX][2]) {
    const uint32_t n = c->n;
    const uint32_t np = n * (n - 1u) / 2u;
    uint32_t in = 0u, few = 0u;
    if (++c->age >= FPVOS_COMB_AGE) {
        c->age = 0u;
        if (c->least[0] != INT64_MAX) c->least[1] = c->least[0], fpvos_comb_cov_copy(&c->quiet[1], &c->quiet[0]);
        c->least[0] = INT64_MAX;
    }
    for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
        int64_t all = 0;
        for (uint32_t i = 0u; i < n; i++) all += r[k].p[i];
        const int64_t least = c->least[0] < c->least[1] ? c->least[0] : c->least[1];
        if (all < c->least[0] && !(deaf >> k & 1u)) c->least[0] = all, fpvos_comb_cov_copy(&c->quiet[0], &r[k]);
        const int32_t a = (int32_t)k * FPVOS_COMB_PART, b = a + FPVOS_COMB_PART;
        const int32_t some = (to < b ? to : b) - (from > a ? from : a);
        if (from > to ? least != INT64_MAX && 2 * all > 3 * least : some > 0) in |= 1u << k;
        if (from <= to && some < FPVOS_COMB_LEAST) few |= 1u << k;
    }
    for (uint32_t k = 0u; k < FPVOS_COMB_PARTS; k++) {
        if (in >> k & 1u) {
            const uint32_t next = k + 1u < FPVOS_COMB_PARTS && (in >> (k + 1u) & 1u);
            if (!c->in_burst && next) { /* a burst's first part may have little of it */
                fpvos_comb_cov two;
                for (uint32_t i = 0u; i < n; i++) {
                    two.p[i] = r[k].p[i] / 2 + r[k + 1u].p[i] / 2;
                    two.clip[i] = r[k].clip[i] > r[k + 1u].clip[i] ? r[k].clip[i] : r[k + 1u].clip[i];
                }
                for (uint32_t m = 0u; m < np; m++) {
                    two.x[m][0] = r[k].x[m][0] / 2 + r[k + 1u].x[m][0] / 2;
                    two.x[m][1] = r[k].x[m][1] / 2 + r[k + 1u].x[m][1] / 2;
                }
                fpvos_comb_weigh(c, &two, 3);
            } else if (!(few >> k & 1u)) { /* too few: the last ones stay, and at a start their phase holds for the burst */
                fpvos_comb_weigh(c, &r[k], (!c->in_burst ? 1 : 0) | ((c->in_burst && next) ? 2 : 0));
            }
        }
        c->in_burst = in >> k & 1u;
        for (uint32_t i = 0u; i < 2u * n; i++) w[k][i >> 1][i & 1u] = c->w[i >> 1][i & 1u];
    }
}

/* ---- The DSP's part (host reference, never emitted into M7 bridge) ---- */
#define FPVOS_COMB_IN        2800u    /* of the ring's samples, a part; 16 of each 32 are measured */

/* 2-antenna 16-bit: `s` is a part in the ring, I and Q of antenna 0, then of 1 */
static inline void fpvos_comb_measure(const int16_t (*s)[4], int32_t raw[FPVOS_COMB_RAW_WORDS]) {
    uint32_t seen = 0u;
    int32_t up = 3;
    for (uint32_t k = 0u; k < FPVOS_COMB_IN; k++) for (uint32_t i = 0u; i < 4u && k % 32u < 16u; i++) {
        seen |= (uint32_t)(s[k][i] < 0 ? ~s[k][i] : s[k][i]);
    }
    while (up < 9 && seen < 1024u) up++, seen *= 2u; /* to 14 bits */
    for (uint32_t i = 0u; i < FPVOS_COMB_RAW_WORDS; i++) raw[i] = i ? 0 : up;
    for (uint32_t k = 0u; k < FPVOS_COMB_IN; k++) {
        if (k % 32u >= 16u) continue;
        int32_t x[4];
        for (uint32_t i = 0u; i < 4u; i++) x[i] = s[k][i] * (1 << up), raw[5u + i] += s[k][i];
        raw[1] += (x[0] * x[0] + x[1] * x[1]) >> 15;
        raw[2] += (x[2] * x[2] + x[3] * x[3]) >> 15;
        raw[3] += (x[0] * x[2] + x[1] * x[3]) >> 15;
        raw[4] += (x[1] * x[2] - x[0] * x[3]) >> 15;
    }
}

/* 4-antenna 8-bit packed: `s` is {I0, Q0, I1, Q1, I2, Q2, I3, Q3} (int8_t = int12 >> 4).
 * Unpacked to 12-bit (b8 * 16) so all covariance and DC units match 2-antenna mode and CEVA-XC OP_GATHER4 bit-for-bit. */
static inline void fpvos_comb_measure4(const int8_t (*s)[8], int32_t raw[FPVOS_COMB_RAW4_WORDS]) {
    uint32_t seen = 0u;
    int32_t up = 3;
    for (uint32_t k = 0u; k < FPVOS_COMB_IN; k++) {
        if (k % 32u >= 16u) continue;
        for (uint32_t i = 0u; i < 8u; i++) {
            const int32_t v = (int32_t)s[k][i] * 16;
            seen |= (uint32_t)(v < 0 ? ~v : v);
        }
    }
    while (up < 9 && seen < 1024u) up++, seen *= 2u; /* to 14 bits */
    for (uint32_t i = 0u; i < FPVOS_COMB_RAW4_WORDS; i++) raw[i] = i ? 0 : up;
    for (uint32_t k = 0u; k < FPVOS_COMB_IN; k++) {
        if (k % 32u >= 16u) continue;
        int32_t x[8];
        for (uint32_t i = 0u; i < 8u; i++) {
            const int32_t v = (int32_t)s[k][i] * 16;
            const uint32_t a = (uint32_t)(v < 0 ? ~v : v);
            x[i] = v * (1 << up);
            raw[17u + i] += v;
            if (a >= FPVOS_COMB_CLIP_THR) raw[25u + (i >> 1)]++;
        }
        for (uint32_t i = 0u; i < 4u; i++)
            raw[1u + i] += (x[2u * i] * x[2u * i] + x[2u * i + 1u] * x[2u * i + 1u]) >> 15;
        for (uint32_t i = 0u, m = 0u; i < 4u; i++) {
            for (uint32_t j = i + 1u; j < 4u; j++, m++) {
                raw[5u + 2u * m]      += (x[2u * i] * x[2u * j] + x[2u * i + 1u] * x[2u * j + 1u]) >> 15;
                raw[5u + 2u * m + 1u] += (x[2u * i + 1u] * x[2u * j] - x[2u * i] * x[2u * j + 1u]) >> 15;
            }
        }
    }
}

/* One of the block's 11,200 2-ant 16-bit samples, at eight times the counts for a weight of a half */
static inline void fpvos_comb_add(const int16_t s[4], const int32_t w[][2], const int32_t less[2], int16_t out[2]) {
    int32_t re = -less[0], im = -less[1];
    for (uint32_t i = 0u; i < 2u; i++) {
        const int32_t a = s[2u * i] * 16, b = s[2u * i + 1u] * 16;
        re += (int32_t)(((int64_t)a * w[i][0] - (int64_t)b * w[i][1]) >> 15);
        im += (int32_t)(((int64_t)a * w[i][1] + (int64_t)b * w[i][0]) >> 15);
    }
    out[0] = (int16_t)re;
    out[1] = (int16_t)im;
}

/* One of the block's 11,200 4x8-bit packed samples, matching CEVA-XC combine4 bit-for-bit */
static inline void fpvos_comb_add4(const int8_t s[8], const int32_t w[FPVOS_COMB_MAX][2], const int32_t less[2], int16_t out[2]) {
    int32_t re = -less[0], im = -less[1];
    for (uint32_t i = 0u; i < 4u; i++) {
        const int32_t a = (int32_t)s[2u * i] * 256, b = (int32_t)s[2u * i + 1u] * 256;
        re += (int32_t)(((int64_t)a * w[i][0] - (int64_t)b * w[i][1]) >> 15);
        im += (int32_t)(((int64_t)a * w[i][1] + (int64_t)b * w[i][0]) >> 15);
    }
    out[0] = (int16_t)re;
    out[1] = (int16_t)im;
}

#endif /* FPVOS_COMBINE_H */
