/* SPDX-License-Identifier: AGPL-3.0-or-later */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "fpvos_rx_gain.h"

static uint32_t g_ms, g_changes;

/* What the radio reads in a ms at a true level (dB at the stock gain): bursts of 2.62 ms every 5.634, noise between them */
static uint32_t seen(double db, uint32_t down, double spike) {
    const double t0 = fmod(g_ms, 5.634), in = fmin(t0 + 1.0, 2.62) - fmin(t0, 2.62) + fmax(0.0, t0 + 1.0 - 5.634);
    double p = in * pow(10.0, (db - 1.87 * down) / 10.0) + 300.0;
    if (spike > 0.0 && g_ms % 97u == 5u) p = pow(10.0, spike / 10.0);
    /* a ms within 0.15 ms of our reply (3.285..5.085 ms after a burst's start) is not judged */
    if (t0 + 1.0 > 3.135 && t0 < 5.235) return 0u;
    return p > 8.3e6 ? 8300000u : (uint32_t)p;
}

/* A change reaches the radio 5 ms later */
static void run(fpvos_rx_gain *g, double db, uint32_t ms, double spike) {
    static uint32_t radio, late;
    if (!g->n && !g->before) radio = g->down, late = 0u;
    for (uint32_t i = 0u; i < ms; i++, g_ms++) {
        if (fpvos_rx_gain_ms(g, seen(db, radio, spike))) late = 5u, g_changes++;
        if (g->wait && late && --late == 0u) {
            radio = g->down;
            fpvos_rx_gain_written(g);
        }
    }
}

int main(void) {
    /* From far too strong (including near-field 115 dB) to weak: in the window (or at stock gain) soon, and stable */
    for (double db = 20.0; db < 116.0; db += 0.7) {
        for (int spikes = 0; spikes < 2; spikes++) {
            fpvos_rx_gain g;
            memset(&g, 0, sizeof g);
            run(&g, db, 250u, spikes ? 68.0 : 0.0);
            const double p = db - 1.87 * g.down;
            assert(p < 59.3);
            assert(p > 39.0 || g.down == 0u);
            const uint32_t was = g_changes;
            run(&g, db, 3000u, spikes ? 68.0 : 0.0);
            assert(g_changes == was);
        }
    }
    /* The air unit flies off, or is lost: back to the stock gain within a second, never above it */
    fpvos_rx_gain g;
    memset(&g, 0, sizeof g);
    run(&g, 85.0, 200u, 0.0);
    assert(g.down >= 14u);
    run(&g, 20.0, 1000u, 0.0);
    assert(g.down == 0u);
    /* It comes back close by: usable within 80 ms */
    run(&g, 80.0, 80u, 0.0);
    assert(80.0 - 1.87 * g.down < 60.0);
    /* Nothing is judged while a change is on its way */
    memset(&g, 0, sizeof g);
    uint32_t n = 0u;
    while (!fpvos_rx_gain_ms(&g, 8000000u)) n++;
    assert(n == 2u * FPVOS_GAIN_LOOK - 1u && g.down == FPVOS_GAIN_CLIP_STEPS);
    for (int i = 0; i < 100; i++) assert(!fpvos_rx_gain_ms(&g, 8000000u));
    fpvos_rx_gain_written(&g);
    for (n = 0u; !fpvos_rx_gain_ms(&g, 8000000u); n++) { }
    assert(n >= 2u * FPVOS_GAIN_LOOK && g.down == 2u * FPVOS_GAIN_CLIP_STEPS);

    /* Per-antenna factory trim index computation & clamping */
    assert(fpvos_rx_gain_index(0u, 0u, -2, FPVOS_GAIN_TABLE_STEPS) == 0u);
    assert(fpvos_rx_gain_index(5u, 4u, -2, FPVOS_GAIN_TABLE_STEPS) == 7u);
    assert(fpvos_rx_gain_index(5u, 4u, 3, FPVOS_GAIN_TABLE_STEPS) == 12u);
    assert(fpvos_rx_gain_index(40u, 10u, 5, FPVOS_GAIN_TABLE_STEPS) == 43u);
    assert(fpvos_rx_gain_index(20u, 0u, -50, FPVOS_GAIN_TABLE_STEPS) == 8u); /* clamped to -12 */
    assert(fpvos_rx_gain_index(20u, 0u, 50, FPVOS_GAIN_TABLE_STEPS) == 32u); /* clamped to +12 */
    assert(fpvos_rx_gain_index(0u, 0u, 0, 0u) == 0u);

    /* Near-field LNA bypass diagnostic threshold */
    assert(fpvos_rx_gain_needs_lna_bypass(FPVOS_GAIN_MAX_DOWN, FPVOS_GAIN_CLIP + 1u) == 1);
    assert(fpvos_rx_gain_needs_lna_bypass(FPVOS_GAIN_MAX_DOWN, FPVOS_GAIN_CLIP) == 0);
    assert(fpvos_rx_gain_needs_lna_bypass(FPVOS_GAIN_MAX_DOWN - 1u, 8000000u) == 0);

    /* Packed DUPLEX_OP_RXGAIN a0 control word: roundtrip, clamping, strict 0x14 FEM mask, legacy 0 */
    assert(fpvos_rxgain_ctl_trim(0u, 0u) == 0 && fpvos_rxgain_ctl_trim(0u, 1u) == 0);
    assert(fpvos_rxgain_ctl_fem_bypass(0u) == 0u);
    uint32_t ctl = fpvos_rxgain_ctl_pack(-2, 5, 0xffu); /* only 0x14 bits allowed */
    assert((ctl & FPVOS_RXGAIN_CTL_VALID) != 0u);
    assert(fpvos_rxgain_ctl_trim(ctl, 0u) == -2);
    assert(fpvos_rxgain_ctl_trim(ctl, 1u) == 5);
    assert(fpvos_rxgain_ctl_trim(ctl, 2u) == 0);
    assert(fpvos_rxgain_ctl_fem_bypass(ctl) == 0x14u);
    uint32_t ctl2 = fpvos_rxgain_ctl_pack(-30, 30, 0x04u);
    assert(fpvos_rxgain_ctl_trim(ctl2, 0u) == -12 && fpvos_rxgain_ctl_trim(ctl2, 1u) == 12);
    assert(fpvos_rxgain_ctl_fem_bypass(ctl2) == 0x04u);

    printf("fpvos_rx_gain_test: OK\n");
    return 0;
}
