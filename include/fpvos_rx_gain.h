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
#define FPVOS_GAIN_CLIP        4000000u /* 66 dB: the true level is unknown */
#define FPVOS_GAIN_HIGH        794000u  /* 59 */
#define FPVOS_GAIN_TARGET      158000u  /* 52 */
#define FPVOS_GAIN_LOW         10000u   /* 40 */
#define FPVOS_GAIN_CLIP_STEPS  6u
#define FPVOS_GAIN_MAX_DOWN    26u
#define FPVOS_GAIN_LOOK        8u       /* ms */
#define FPVOS_GAIN_PATIENCE    8u       /* looks in a row that were too quiet */
#define FPVOS_GAIN_MAX_UP      2u       /* a step up too far costs more than a slow recovery */

typedef struct {
    uint32_t down;              /* 2 dB steps below the stock gain */
    uint32_t n, loud, before;   /* ms of this look, the loudest so far; the look before's (0: none at this gain) */
    uint32_t quiet, wait;       /* looks too quiet; a change has not reached the radio yet */
} fpvos_rx_gain;

#ifndef FPVOS_RXGAIN_FN
#define FPVOS_RXGAIN_FN     static inline
#endif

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
