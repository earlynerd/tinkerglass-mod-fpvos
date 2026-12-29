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
#define FPVOS_GAIN_LOW             25119u   /* 44 */
#define FPVOS_GAIN_CLIP_STEPS      6u
#define FPVOS_GAIN_TABLE_STEPS     44u      /* Band 4 RFIC gain LUT entries (0x16..0x80) */
#define FPVOS_GAIN_MAX_DOWN        38u      /* full near-field attenuation headroom across 44-step table */
#define FPVOS_GAIN_LOOK            8u       /* ms */
#define FPVOS_GAIN_PATIENCE        8u       /* looks in a row that were too quiet */
#define FPVOS_GAIN_MAX_UP          2u       /* a step up too far costs more than a slow recovery */

/* Bench, in DUPLEX_OP_RXGAIN a0: what a wide link has to get over (join: FPVOS_GAP) */
#define FPVOS_RXGAIN_BLIND         0x01000000u /* no burst is the air unit's; bits [7:0]: only so many, 0: until told otherwise */
#define FPVOS_RXGAIN_MUTE          0x02000000u /* no replies */
#define FPVOS_RXGAIN_SHIFT         0x04000000u /* once: the next burst is looked for 1 ms too late, as if the air unit had moved */
#define FPVOS_RXGAIN_NO_AGAIN      0x08000000u /* a reply also for a burst that could not be read (fpvos_again.h) */
#define FPVOS_RXGAIN_NO_SWAY       0x10000000u /* one carrier for the whole burst (fpvos_sway) */
#define FPVOS_RXGAIN_NO_BEND       0x00800000u /* the samples as they are (fpvos_bend.h) */
#define FPVOS_RXGAIN_NO_CP_MRC     0x00400000u /* bench: force wideband combining even when CP MRC/IRC is alive */
#define FPVOS_RXGAIN_NO_IRC        0x00200000u /* bench: disable 4x4 off-diag MMSE-IRC (diagonal inverse-noise MRC only) */
#define FPVOS_RXGAIN_HURT0         0x20000000u /* every FPVOS_RXGAIN_HURT_EVERY bursts the first half counts as unreadable, though it was read: */
#define FPVOS_RXGAIN_HURT1         0x40000000u /* the second; both. The bridge then counts whether its packet comes again (S2_FIQ_HURT_OFF) */
#define FPVOS_RXGAIN_HURT_EVERY    61u
#define FPVOS_RXGAIN_HURT_WAIT     10u         /* blocks */

typedef struct {
    uint32_t down;              /* 2 dB steps below the stock gain */
    uint32_t n, loud, before;   /* ms of this look, the loudest so far; the look before's (0: none at this gain) */
    uint32_t quiet, wait;       /* looks too quiet; a change has not reached the radio yet */
} fpvos_rx_gain;

#ifndef FPVOS_RXGAIN_FN
#define FPVOS_RXGAIN_FN     static inline
#endif

/* A power reading in whole dB, rounded down; 0 for none. For the logs: shifts and multiplications only, for the bridge. */
static inline uint32_t fpvos_rx_gain_db(uint32_t power) {
    const uint64_t p = (uint64_t)power << 16 | 0x0fffu;
    uint64_t t = 65536u;
    uint32_t db = 0u;
    while (db < 99u && ((t * 82505u) >> 16) <= p) t = (t * 82505u) >> 16, db++; /* 82505: 1 dB, in 1/65536 */
    return db;
}

/* Index into the Band 4 gain table: `down` steps below `base`, at most the last one */
static inline uint32_t fpvos_rx_gain_index(uint32_t base, uint32_t down, uint32_t steps) {
    return !steps ? 0u : base + down < steps ? base + down : steps - 1u;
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

/* A burst that stayed away, and the power where it should have been. If the signal has become so weak, waiting for a second is no use:
 * up at every other one, down to `least` steps. Returns nonzero when `down` has changed. */
#define FPVOS_GAIN_GONE_UP         8u       /* steps, 16 dB: if it comes back as loud as it was, it is only that much too loud */
static inline int fpvos_rx_gain_gone(fpvos_rx_gain *g, uint32_t power, uint32_t least) {
    if (g->wait) return 0;
    if (power >= FPVOS_GAIN_LOW || g->down <= least) {
        g->quiet = 0u;
        return 0;
    }
    if (++g->quiet < 2u) return 0;
    g->quiet = 0u;
    g->down -= g->down - least < FPVOS_GAIN_MAX_UP ? g->down - least : FPVOS_GAIN_MAX_UP;
    g->wait = 1u;
    return 1;
}

#endif /* FPVOS_RX_GAIN_H */
