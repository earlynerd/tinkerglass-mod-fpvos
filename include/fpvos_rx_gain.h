/*
 * fpvos_rx_gain.h — receive gain control, for the AP bridge: how far to turn an antenna's gain down.
 *
 * The stock firmware picks a gain for its own signals and holds it while we receive; a near air unit then overdrives the
 * converter. This decides, from the radio's own power reading of each ms, how many of the gain table's 2 dB steps to go below
 * that. It never goes above it. It does not need to know the bursts: one takes 2.6 of 5.6 ms, so the loudest of 8 ms lies in
 * one. A ms that touches our own reply is given as 0: antennas 0 and 1 are off then (rx_mute), and switching them back on
 * reads 62 dB at any gain.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_RX_GAIN_H
#define FPVOS_RX_GAIN_H

#include <stdint.h>

/* Mean of I^2 + Q^2; full scale is 8.4 million (69.2 dB). Measured 2026-12-23: symbols equally clean from 48 to 62 dB, 2 dB
 * more noise at 39, code words failing now and then from 58 on. A wide window: the signal itself moves by 16 dB within
 * seconds, and following every fade (55, 48 and 4 looks) took ten times as many changes on the same recording. */
#define FPVOS_GAIN_CLIP            4000000u /* 66 dB: the true level is unknown */
#define FPVOS_GAIN_HIGH            794000u  /* 59 */
#define FPVOS_GAIN_TARGET          158000u  /* 52 */
#define FPVOS_GAIN_LOW             10000u   /* 40 */
#define FPVOS_GAIN_CLIP_STEPS      6u
#define FPVOS_GAIN_TABLE_STEPS     44u      /* Band 4 RFIC gain LUT entries (0x16..0x80) */
#define FPVOS_GAIN_MAX_DOWN        38u      /* full near-field attenuation headroom across 44-step table */
#define FPVOS_GAIN_LOOK            8u       /* ms */
#define FPVOS_GAIN_PATIENCE        8u       /* looks in a row that were too quiet */
#define FPVOS_GAIN_MAX_UP          2u       /* a step up too far costs more than a slow recovery */
#define FPVOS_GAIN_TRIM_MIN        (-12)
#define FPVOS_GAIN_TRIM_MAX        12

/* Optional packed control word in DUPLEX_OP_RXGAIN a0 (0 = legacy: keep current trims/FEM):
 *   bits [7:0]   : signed int8 gain-table trim for antenna 0 (-12..+12 steps)
 *   bits [15:8]  : signed int8 gain-table trim for antenna 1 (-12..+12 steps)
 *   bits [23:16] : external FEM Bank 2 LNA bypass mask (strictly masked to 0x14: pins 18 & 20)
 *   bit  31      : valid flag (1 = apply trims and FEM bypass mask) */
#define FPVOS_RXGAIN_CTL_VALID     0x80000000u
#define FPVOS_RXGAIN_FEM_BYP_MASK  0x14u

typedef struct {
    uint32_t down;              /* 2 dB steps below the stock gain */
    uint32_t n, loud, before;   /* ms of this look, the loudest so far; the look before's (0: none at this gain) */
    uint32_t quiet, wait;       /* looks too quiet; a change has not reached the radio yet */
} fpvos_rx_gain;

#ifndef FPVOS_RXGAIN_FN
#define FPVOS_RXGAIN_FN     static inline
#endif

static inline uint32_t fpvos_rxgain_ctl_pack(int8_t trim0, int8_t trim1, uint8_t fem_bypass_mask) {
    if (trim0 < FPVOS_GAIN_TRIM_MIN) trim0 = FPVOS_GAIN_TRIM_MIN;
    if (trim0 > FPVOS_GAIN_TRIM_MAX) trim0 = FPVOS_GAIN_TRIM_MAX;
    if (trim1 < FPVOS_GAIN_TRIM_MIN) trim1 = FPVOS_GAIN_TRIM_MIN;
    if (trim1 > FPVOS_GAIN_TRIM_MAX) trim1 = FPVOS_GAIN_TRIM_MAX;
    return FPVOS_RXGAIN_CTL_VALID
         | ((uint32_t)(uint8_t)trim0)
         | ((uint32_t)(uint8_t)trim1 << 8)
         | ((uint32_t)(fem_bypass_mask & FPVOS_RXGAIN_FEM_BYP_MASK) << 16);
}

static inline int8_t fpvos_rxgain_ctl_trim(uint32_t ctl, uint32_t ant) {
    if (!(ctl & FPVOS_RXGAIN_CTL_VALID) || ant > 1u) return 0;
    int8_t t = (int8_t)((ctl >> (ant * 8u)) & 0xffu);
    if (t < FPVOS_GAIN_TRIM_MIN) t = FPVOS_GAIN_TRIM_MIN;
    if (t > FPVOS_GAIN_TRIM_MAX) t = FPVOS_GAIN_TRIM_MAX;
    return t;
}

static inline uint8_t fpvos_rxgain_ctl_fem_bypass(uint32_t ctl) {
    if (!(ctl & FPVOS_RXGAIN_CTL_VALID)) return 0u;
    return (uint8_t)((ctl >> 16) & FPVOS_RXGAIN_FEM_BYP_MASK);
}

/* Clamped Band 4 RFIC gain table index [0 .. steps-1] from stock base, AGC down, and signed trim. */
static inline uint32_t fpvos_rx_gain_index(uint32_t base, uint32_t down, int32_t trim, uint32_t steps) {
    if (steps == 0u) return 0u;
    if (trim < FPVOS_GAIN_TRIM_MIN) trim = FPVOS_GAIN_TRIM_MIN;
    if (trim > FPVOS_GAIN_TRIM_MAX) trim = FPVOS_GAIN_TRIM_MAX;
    int32_t k = (int32_t)base + (int32_t)down + trim;
    if (k < 0) k = 0;
    if ((uint32_t)k >= steps) k = (int32_t)(steps - 1u);
    return (uint32_t)k;
}

/* True when AGC is pinned at max attenuation while power still clips -> external FEM LNA bypass needed. */
static inline int fpvos_rx_gain_needs_lna_bypass(uint32_t down, uint32_t power) {
    return down >= FPVOS_GAIN_MAX_DOWN && power > FPVOS_GAIN_CLIP;
}

/* The radio has the new gain: the ms under way was still received at the old one */
FPVOS_RXGAIN_FN void fpvos_rx_gain_written(fpvos_rx_gain *g) {
    if (!g->wait) return;
    g->wait = g->before = g->quiet = 0u;
    g->loud = 0u;
    g->n = 0u - 2u;
}

/* Another ms. Returns nonzero when `down` has changed. */
FPVOS_RXGAIN_FN int fpvos_rx_gain_ms(fpvos_rx_gain *g, uint32_t power) {
    if (g->wait) return 0;
    if ((int32_t)g->n >= 0 && power > g->loud) g->loud = power;
    if ((int32_t)++g->n < (int32_t)FPVOS_GAIN_LOOK) return 0;
    /* Loud twice in a row: a stranger's short burst is no reason */
    uint32_t p = g->loud < g->before ? g->loud : g->before, down = g->down;
    g->before = g->loud ? g->loud : 1u;
    g->n = g->loud = 0u;
    if (p == 0u) return 0;
    if (p > FPVOS_GAIN_HIGH) {
        g->quiet = 0u;
        if (p > FPVOS_GAIN_CLIP) down += FPVOS_GAIN_CLIP_STEPS;
        else for (; p > FPVOS_GAIN_TARGET; p = p / 8u * 5u) down++;
    } else if (g->before < FPVOS_GAIN_LOW) {
        if (++g->quiet < FPVOS_GAIN_PATIENCE) return 0;
        g->quiet = 0u;
        down -= down < FPVOS_GAIN_MAX_UP ? down : FPVOS_GAIN_MAX_UP;
    } else {
        g->quiet = 0u;
    }
    if (down > FPVOS_GAIN_MAX_DOWN) down = FPVOS_GAIN_MAX_DOWN;
    if (down == g->down) return 0;
    g->down = down;
    g->wait = 1u;
    return 1;
}

#endif /* FPVOS_RX_GAIN_H */
