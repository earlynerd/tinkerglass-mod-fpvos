/*
 * ar8030_tx.c — Sparrow2 122.88 MHz TDD rhythm tracker & direct uplink TX synthesizer.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_tx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define PI_D 3.14159265358979323846

static int64_t unwrap_tick32(uint32_t tick32, uint32_t ref_tick32, int64_t ref_tick64) {
    int32_t delta = (int32_t)(tick32 - ref_tick32);
    return ref_tick64 + (int64_t)delta;
}

static void rhythm_reanchor(ar8030_rhythm_tracker *rt, int64_t tick64) {
    rt->initialized     = 1;
    rt->last_tick32     = (uint32_t)tick64;
    rt->last_tick64     = tick64;
    rt->t_anchor        = tick64;
    rt->last_k          = 0;
    rt->intercept       = 0.0;
    rt->cycle_ticks     = rt->nominal_cycle_ticks;
    rt->rms_us          = 0.0;
    rt->last_err_us     = 0.0;
    rt->locked          = 0;
    rt->outliers_consec = 0;
    rt->ring_count      = 1;
    rt->ring_head       = 1 % AR8030_RHYTHM_WINDOW;
    rt->ring[0].k_idx    = 0;
    rt->ring[0].tick_rel = 0.0;
    rt->accepted++;
}

static void rhythm_regress(ar8030_rhythm_tracker *rt) {
    int n = rt->ring_count;
    if (n < 2) {
        rt->intercept   = 0.0;
        rt->cycle_ticks = rt->nominal_cycle_ticks;
        rt->rms_us      = 0.0;
        rt->locked      = 0;
        return;
    }

    double sum_k = 0.0, sum_t = 0.0;
    for (int i = 0; i < n; i++) {
        sum_k += (double)rt->ring[i].k_idx;
        sum_t += rt->ring[i].tick_rel;
    }
    double mean_k = sum_k / (double)n;
    double mean_t = sum_t / (double)n;

    double sxx = 0.0, sxy = 0.0;
    for (int i = 0; i < n; i++) {
        double dk = (double)rt->ring[i].k_idx - mean_k;
        double dt = rt->ring[i].tick_rel - mean_t;
        sxx += dk * dk;
        sxy += dk * dt;
    }
    if (sxx <= 1e-9) return;

    double slope = sxy / sxx;
    double min_t = rt->nominal_cycle_ticks * 0.998;
    double max_t = rt->nominal_cycle_ticks * 1.002;
    if (slope < min_t) slope = min_t;
    if (slope > max_t) slope = max_t;

    double intercept = mean_t - slope * mean_k;
    double err2 = 0.0;
    for (int i = 0; i < n; i++) {
        double pred = intercept + slope * (double)rt->ring[i].k_idx;
        double e = rt->ring[i].tick_rel - pred;
        err2 += e * e;
    }

    rt->cycle_ticks = slope;
    rt->intercept   = intercept;
    rt->rms_us      = sqrt(err2 / (double)n) / AR8030_S2_TICKS_PER_US;
    rt->locked      = (n >= 4 && rt->rms_us < 2.0) ? 1 : 0;
}

void ar8030_rhythm_init(ar8030_rhythm_tracker *rt,
                        double nominal_cycle_us,
                        double ul_offset_us,
                        double ul_burst_us) {
    if (!rt) return;
    memset(rt, 0, sizeof *rt);
    if (nominal_cycle_us <= 0.0) nominal_cycle_us = AR8030_TDD_CYCLE_5M_US;
    if (ul_offset_us <= 0.0)     ul_offset_us     = AR8030_UL_OFFSET_5M_US;
    if (ul_burst_us <= 0.0)      ul_burst_us      = AR8030_UL_BURST_5M_US;
    if (ul_burst_us > AR8030_S2_MAX_TX_BURST_US && nominal_cycle_us <= 7000.0) {
        ul_burst_us = AR8030_S2_MAX_TX_BURST_US;
    }
    rt->nominal_cycle_ticks = nominal_cycle_us * AR8030_S2_TICKS_PER_US;
    rt->ul_offset_ticks     = ul_offset_us * AR8030_S2_TICKS_PER_US;
    rt->burst_dur_ticks     = ul_burst_us * AR8030_S2_TICKS_PER_US;
    rt->cycle_ticks         = rt->nominal_cycle_ticks;
}

int ar8030_rhythm_observe_u64(ar8030_rhythm_tracker *rt, int64_t tick64) {
    if (!rt || rt->nominal_cycle_ticks <= 0.0) return -1;

    if (!rt->initialized) {
        rhythm_reanchor(rt, tick64);
        return 1;
    }

    double rel = (double)(tick64 - rt->t_anchor);
    double pred_k_f = (rel - rt->intercept) / rt->cycle_ticks;
    int64_t k = (int64_t)llround(pred_k_f);
    if (k <= rt->last_k) {
        rt->rejected++;
        return 0;
    }

    double pred_rel = rt->intercept + rt->cycle_ticks * (double)k;
    double err_ticks = rel - pred_rel;
    double err_us = err_ticks / AR8030_S2_TICKS_PER_US;
    rt->last_err_us = err_us;

    /* Allow wider residual during acquisition and gentle crystal-drift scaling over missed cycles. */
    int64_t dk = k - rt->last_k;
    double base_gate_us = rt->locked ? 40.0 : 250.0;
    double drift_gate_us = (double)dk * 0.6; /* ~100 ppm over 5.63 ms = 0.56 us/cycle */
    double gate_us = base_gate_us + drift_gate_us;
    if (gate_us > 1200.0) gate_us = 1200.0;

    if (fabs(err_us) > gate_us) {
        rt->rejected++;
        rt->outliers_consec++;
        if (rt->outliers_consec >= 3) {
            rhythm_reanchor(rt, tick64);
            return 1;
        }
        return 0;
    }

    rt->outliers_consec = 0;
    rt->last_tick32     = (uint32_t)tick64;
    rt->last_tick64     = tick64;
    rt->last_k          = k;
    rt->ring[rt->ring_head].k_idx    = k;
    rt->ring[rt->ring_head].tick_rel = rel;
    rt->ring_head = (rt->ring_head + 1) % AR8030_RHYTHM_WINDOW;
    if (rt->ring_count < AR8030_RHYTHM_WINDOW) rt->ring_count++;
    rt->accepted++;

    rhythm_regress(rt);
    return 1;
}

int ar8030_rhythm_observe_u32(ar8030_rhythm_tracker *rt, uint32_t tick32) {
    if (!rt) return -1;
    int64_t tick64 = rt->initialized
                         ? unwrap_tick32(tick32, rt->last_tick32, rt->last_tick64)
                         : (int64_t)(uint64_t)tick32;
    return ar8030_rhythm_observe_u64(rt, tick64);
}

int ar8030_rhythm_next_ul(const ar8030_rhythm_tracker *rt,
                          int64_t now_tick64,
                          uint32_t min_lead_ticks,
                          ar8030_ul_slot *out) {
    if (!rt || !out || !rt->locked || rt->cycle_ticks <= 0.0) return -1;

    int64_t need_pre = now_tick64 + (int64_t)min_lead_ticks;
    double need_dl = (double)(need_pre + (int64_t)AR8030_S2_PRE_SLOT_ADVANCE) - rt->ul_offset_ticks;
    double kf = (need_dl - (double)rt->t_anchor - rt->intercept) / rt->cycle_ticks;
    int64_t k = (int64_t)ceil(kf);

    for (int guard = 0; guard < 8; guard++, k++) {
        int64_t dl = rt->t_anchor + (int64_t)llround(rt->intercept + rt->cycle_ticks * (double)k);
        int64_t ul = dl + (int64_t)llround(rt->ul_offset_ticks);
        int64_t pre = ul - (int64_t)AR8030_S2_PRE_SLOT_ADVANCE;
        if (pre < need_pre) continue;

        int64_t txdfe = ul - (int64_t)AR8030_S2_TXDFE_ADVANCE;
        int64_t txoff = ul + (int64_t)llround(rt->burst_dur_ticks);

        out->cycle_k         = k;
        out->dl_tick64       = dl;
        out->pre_slot_tick64 = pre;
        out->txdfe_tick64    = txdfe;
        out->ul_tick64       = ul;
        out->tx_off_tick64   = txoff;
        out->dl_tick32       = (uint32_t)dl;
        out->pre_slot_tick32 = (uint32_t)pre;
        out->txdfe_tick32    = (uint32_t)txdfe;
        out->ul_tick32       = (uint32_t)ul;
        out->tx_off_tick32   = (uint32_t)txoff;
        out->dl_bb28         = ar8030_ticks_to_bb28(dl);
        out->pre_slot_bb28   = ar8030_ticks_to_bb28(pre);
        out->txdfe_bb28      = ar8030_ticks_to_bb28(txdfe);
        out->ul_bb28         = ar8030_ticks_to_bb28(ul);
        out->tx_off_bb28     = ar8030_ticks_to_bb28(txoff);
        return 0;
    }
    return -2;
}

int ar8030_rhythm_next_ul_u32(const ar8030_rhythm_tracker *rt,
                              uint32_t now_tick32,
                              uint32_t min_lead_ticks,
                              ar8030_ul_slot *out) {
    if (!rt || !rt->initialized) return -1;
    int64_t now64 = unwrap_tick32(now_tick32, rt->last_tick32, rt->last_tick64);
    return ar8030_rhythm_next_ul(rt, now64, min_lead_ticks, out);
}

uint32_t ar8030_bb28_to_ticks(uint32_t bb28) {
    uint32_t sf = (bb28 >> 20) & (AR8030_BB28_SF_MOD - 1u);
    uint32_t tk = bb28 & 0xfffffu;
    if (tk >= AR8030_BB28_TICKS_PER_SF) tk %= AR8030_BB28_TICKS_PER_SF;
    return sf * AR8030_BB28_TICKS_PER_SF + tk;
}

uint32_t ar8030_ticks_to_bb28(int64_t ticks) {
    const int64_t period = (int64_t)AR8030_BB28_PERIOD_TICKS;
    int64_t m = ticks % period;
    if (m < 0) m += period;
    uint32_t sf = (uint32_t)(m / (int64_t)AR8030_BB28_TICKS_PER_SF);
    uint32_t tk = (uint32_t)(m % (int64_t)AR8030_BB28_TICKS_PER_SF);
    return ((sf & 0xfffu) << 20) | (tk & 0xfffffu);
}

int32_t ar8030_bb28_diff_ticks(uint32_t newer_bb28, uint32_t older_bb28) {
    const int64_t period = (int64_t)AR8030_BB28_PERIOD_TICKS;
    int64_t a = (int64_t)ar8030_bb28_to_ticks(newer_bb28);
    int64_t b = (int64_t)ar8030_bb28_to_ticks(older_bb28);
    int64_t d = a - b;
    if (d > period / 2)       d -= period;
    else if (d <= -period / 2) d += period;
    return (int32_t)d;
}

int64_t ar8030_unwrap_lin(uint32_t lin, int64_t ref_tick64, int64_t elapsed_ticks) {
    const int64_t period = (int64_t)AR8030_BB28_PERIOD_TICKS;
    int64_t est = ref_tick64 + elapsed_ticks;
    int64_t d = ((int64_t)lin - est) % period;
    if (d < 0) d += period;
    if (d >= period / 2) d -= period;
    return est + d;
}

static int64_t unwrap_bb28(uint32_t bb28, int64_t ref_tick64) {
    uint32_t ref_bb28 = ar8030_ticks_to_bb28(ref_tick64);
    int32_t delta = ar8030_bb28_diff_ticks(bb28, ref_bb28);
    return ref_tick64 + (int64_t)delta;
}

int ar8030_rhythm_observe_bb28(ar8030_rhythm_tracker *rt, uint32_t bb28) {
    if (!rt) return -1;
    int64_t tick64 = rt->initialized
                         ? unwrap_bb28(bb28, rt->last_tick64)
                         : (int64_t)ar8030_bb28_to_ticks(bb28);
    return ar8030_rhythm_observe_u64(rt, tick64);
}

int ar8030_rhythm_next_ul_bb28(const ar8030_rhythm_tracker *rt,
                               uint32_t now_bb28,
                               uint32_t min_lead_ticks,
                               ar8030_ul_slot *out) {
    if (!rt || !rt->initialized) return -1;
    int64_t now64 = unwrap_bb28(now_bb28, rt->last_tick64);
    return ar8030_rhythm_next_ul(rt, now64, min_lead_ticks, out);
}

/* ---- Clean-room Band-4 5.8 GHz RFIC TX / Unconditional RX-Restore Builders ---- */

static uint16_t rfic_word(uint8_t reg, uint8_t val) {
    return (uint16_t)(((uint16_t)reg << 8) | (uint16_t)val);
}

static uint32_t rfc_spi_cmd(uint8_t spi_port, uint16_t word_count, uint16_t fifo_off) {
    return 0x90000000u |
           (((uint32_t)spi_port & 0x3u) << 25) |
           (((uint32_t)(word_count - 2u) & 0x3fu) << 19) |
           ((uint32_t)fifo_off & 0xffffu);
}

static size_t build_tx_on_spi_ex(uint8_t chain_mask, uint8_t gain_code, const ar8030_s2_rfc_tx_fe_opts *fe,
                                 uint16_t *out_words, size_t max_words) {
    uint8_t cm = chain_mask & 0x3u;
    if (!out_words || cm == 0u || !ar8030_s2_tx_gain_is_safe(gain_code)) return 0u;
    size_t n = 0u;
    if (max_words < 12u) return 0u;

    out_words[n++] = 0x0780u;                  /* RFIC SPI bus framing header */
    out_words[n++] = rfic_word(0x7cu, 0x00u);  /* Bank 0: 5G TX chain blocks 0x10.. (ch0) / 0x38.. (ch1) */
    if (fe && fe->rx_off) {                    /* 5G RX chains of the transmitting RFIC off during TX */
        if ((cm & 1u) || fe->rx_off > 1u) out_words[n++] = rfic_word(0x20u, 0x00u);
        if ((cm & 2u) || fe->rx_off > 1u) out_words[n++] = rfic_word(0x28u, 0x00u);
    }
    if (cm & 1u) {
        out_words[n++] = rfic_word(0x17u, gain_code); /* 5G TX ch0 gain (stock L1C 0x12b28) */
        out_words[n++] = rfic_word(0x16u, 0x0fu);     /* stock L1C 0x13304 enable sequence */
        out_words[n++] = rfic_word(0x10u, 0x07u);     /* 5G TX ch0 on */
        out_words[n++] = rfic_word(0x16u, 0x6bu);
    }
    if (cm & 2u) {
        out_words[n++] = rfic_word(0x3fu, gain_code); /* 5G TX ch1 gain */
        out_words[n++] = rfic_word(0x3eu, 0x0fu);
        out_words[n++] = rfic_word(0x38u, 0x07u);     /* 5G TX ch1 on */
        out_words[n++] = rfic_word(0x3eu, 0x6bu);
    }
    return n;
}

int ar8030_s2_tx_gain_is_safe(uint8_t gain_code) {
    _Static_assert(AR8030_S2_TX_GAIN_SAFE_MIN == 0u, "check the lower limit here too");
    return gain_code <= AR8030_S2_TX_GAIN_SAFE_MAX ? 1 : 0;
}

size_t ar8030_s2_build_tx_on_spi(uint8_t chain_mask, uint8_t gain_code, uint8_t tx_lpf_code,
                                 uint16_t *out_words, size_t max_words) {
    (void)tx_lpf_code; /* the TX LPF (bank 2/3/8/9 reg 0x40) is left as stock configured it */
    uint16_t tmp[12];
    size_t n = build_tx_on_spi_ex(chain_mask, gain_code, NULL, tmp, 12u);
    if (n == 0u || n > max_words) return 0u;
    memcpy(out_words, tmp, n * sizeof(uint16_t));
    return n;
}

/* Unconditional: both 5G TX chains off, back to the RX-only idle state (0x16/0x3e = 0x0f). */
size_t ar8030_s2_build_tx_off_spi(uint16_t *out_words, size_t max_words) {
    if (!out_words || max_words < 6u) return 0u;
    size_t n = 0u;
    out_words[n++] = 0x0780u;                  /* RFIC SPI bus framing header */
    out_words[n++] = rfic_word(0x7cu, 0x00u);  /* Bank 0 */
    out_words[n++] = rfic_word(0x10u, 0x00u);  /* 5G TX ch0 off */
    out_words[n++] = rfic_word(0x16u, 0x0fu);
    out_words[n++] = rfic_word(0x38u, 0x00u);  /* 5G TX ch1 off */
    out_words[n++] = rfic_word(0x3eu, 0x0fu);
    return n;
}

/* Both 5G RX chains of one RFIC, as stock's L1C does at the end (BLLK 0x12dd2) and start (0x12ed0) of a receive window. */
static const uint16_t k_rx_mute_off[4] = { 0x0780u, 0x7c00u, 0x2000u, 0x2800u };
static const uint16_t k_rx_mute_on[8] = { 0x0780u, 0x7c00u, 0x2001u, 0x217du, 0x217cu, 0x2801u, 0x297du, 0x297cu };

int ar8030_s2_build_rfc_tx_prog_ex(uint8_t spi_port, uint8_t chain_mask,
                                   uint8_t gain_code, uint8_t tx_lpf_code,
                                   uint32_t burst_ticks,
                                   const ar8030_s2_rfc_tx_fe_opts *fe,
                                   ar8030_s2_rfc_tx_prog *out) {
    uint8_t cm = chain_mask & 0x3u;
    if (!out || spi_port > 1u || cm == 0u) return -1;
    if (!ar8030_s2_tx_gain_is_safe(gain_code)) return -2;
    if (burst_ticks == 0u || burst_ticks > AR8030_S2_MAX_TX_BURST_TICKS) return -3;
    const int mute = fe && fe->rx_mute;
    if (mute && spi_port == AR8030_S2_RX_5G_SPI_PORT) return -9; /* that RFIC transmits: rx_off is for it */

    memset(out, 0, sizeof *out);
    (void)tx_lpf_code;
    uint16_t spi_on[16], spi_rx[16];
    size_t n_on = build_tx_on_spi_ex(cm, gain_code, fe, spi_on, 16u);
    if (n_on < 2u) return -4;

    size_t n_rx = ar8030_s2_build_tx_off_spi(spi_rx, 16u);
    if (n_rx >= 4u && fe && fe->rx_off) {      /* stock RX restore (s2-docs 07 TX timeline) */
        if ((cm & 1u) || fe->rx_off > 1u) { spi_rx[n_rx++] = rfic_word(0x20u, 0x01u); spi_rx[n_rx++] = rfic_word(0x21u, 0x7du); spi_rx[n_rx++] = rfic_word(0x21u, 0x7cu); }
        if ((cm & 2u) || fe->rx_off > 1u) { spi_rx[n_rx++] = rfic_word(0x28u, 0x01u); spi_rx[n_rx++] = rfic_word(0x29u, 0x7du); spi_rx[n_rx++] = rfic_word(0x29u, 0x7cu); }
    }
    if (n_rx < 4u || n_on + n_rx > AR8030_S2_RFC_MAX_SPI_WORDS) return -5;

    size_t fifo_n = 0u;
    uint16_t off_spi_on = (uint16_t)fifo_n;
    for (size_t i = 0u; i < n_on; i++) out->spi_words[fifo_n++] = (uint32_t)spi_on[i];
    uint16_t off_spi_rx = (uint16_t)fifo_n;
    for (size_t i = 0u; i < n_rx; i++) out->spi_words[fifo_n++] = (uint32_t)spi_rx[i];

    uint16_t off_mute = 0u, off_unmute = 0u;
    if (mute) {
        if (fifo_n + 12u > AR8030_S2_RFC_MAX_SPI_WORDS) return -5;
        off_mute = (uint16_t)fifo_n;
        for (size_t i = 0u; i < 4u; i++) out->spi_words[fifo_n++] = k_rx_mute_off[i];
        off_unmute = (uint16_t)fifo_n;
        for (size_t i = 0u; i < 8u; i++) out->spi_words[fifo_n++] = k_rx_mute_on[i];
    }

    /* Hardware-bounded RFC slot microcode with stock cold-switching order:
     *   0. Four leading WAIT words (desc_words[2..5]) = delay from program start to pre-slot
     *   1. RFIC TX-on SPI burst (while FEM PA is still OFF/RX)
     *   2. Cold-switch: FEM#0 OFF -> +2.0 us SPDT switch (Bank 2) -> +4.1 us FEM PA ON (Bank 1)
     *   3. Synchronized TXDFE/2 start strobe + TX gate ON (+2,700 ticks = 22.0 us)
     *   4. Split 16-bit hardware wait = burst_ticks (<= 2.000 ms @ 122.88 MHz) + TXDFE/2 stop strobe
     *   5. Unconditional RFIC TX-off SPI burst (both 5G TX chains off BEFORE FEM leaves TX!)
     *   6. +4.5 us FEM PA OFF -> +2.0 us SPDT cold-switch back -> FEM RX LNA restore
     * With rx_mute: ant 0/1 off between 3 and 4, on again after 6.
     * With tx_off_first (the N3, which has bank 1 only): 5, its SPI settle wait, then the receive pins. */
    uint32_t tx_mask_sh = ((uint32_t)cm) << (18u + AR8030_S2_TXDFE_5G_LANE);
    uint16_t d = 0u;
    out->desc_words[d++] = 0x383c0028u;
    out->desc_words[d++] = 0x00000027u;
    /* desc_words[AR8030_S2_RFC_WAIT_IDX..+3]: leading pre-slot wait (minimum by default) */
    out->desc_words[d++] = 0x00000001u;
    out->desc_words[d++] = 0x00000001u;
    out->desc_words[d++] = 0x00000001u;
    out->desc_words[d++] = 0x00000001u;
    out->desc_words[d++] = rfc_spi_cmd(spi_port, (uint16_t)n_on, off_spi_on);
    int has_fem1 = (fe && fe->fem_bank1_en) ? 1 : 0;
    int has_fem2 = (fe && fe->fem_bank2_en) ? 1 : 0;
    uint8_t tx_fem_mask = (uint8_t)(((cm & 1u) ? 0x1cu : 0u) | ((cm & 2u) ? 0xe0u : 0u));
    uint8_t fem1_off = (uint8_t)(has_fem1 ? (fe->fem_bank1_rx & ~tx_fem_mask) : 0u);
    if (has_fem1 && has_fem2) {
        /* Cold-switch: drop FEM#0 LNA/PA -> wait 2.0 us -> switch SPDT -> wait 4.1 us -> PA ON. */
        out->desc_words[d++] = 0x29000001u | ((uint32_t)fem1_off << 16);
        out->desc_words[d++] = 0x2a0000fau | ((uint32_t)fe->fem_bank2_tx << 16);
        out->desc_words[d++] = 0x290001f8u | ((uint32_t)fe->fem_bank1_tx << 16);
    } else if (has_fem1) {
        out->desc_words[d++] = 0x29000001u | ((uint32_t)fe->fem_bank1_tx << 16);
    } else if (has_fem2) {
        out->desc_words[d++] = 0x2a000001u | ((uint32_t)fe->fem_bank2_tx << 16);
    }
    out->desc_words[d++] = 0x38800001u | tx_mask_sh;
    out->desc_words[d++] = 0x30010000u | tx_mask_sh | 0x0a8cu;
    if (mute) out->desc_words[d++] = rfc_spi_cmd(AR8030_S2_RX_5G_SPI_PORT, 4u, off_mute);
    uint32_t rem = burst_ticks;
    while (rem > 0xffffu) {
        if (d + 14u >= AR8030_S2_RFC_MAX_DESC_WORDS) return -6;
        out->desc_words[d++] = 0x0000ffffu; /* pure wait (stock FUN_7301bdde) */
        rem -= 0xffffu;
    }
    if (rem == 0u) rem = 1u;
    const int off_first = fe && fe->tx_off_first;
    uint16_t post_fem_words = (uint16_t)((has_fem1 && has_fem2) ? 3u : ((has_fem1 || has_fem2) ? 1u : 0u));
    if (d + 7u + post_fem_words + (mute ? 2u : 0u) + (off_first ? 1u : 0u) > AR8030_S2_RFC_MAX_DESC_WORDS) return -6;
    out->desc_words[d++] = 0x38800000u | tx_mask_sh | rem; /* remainder on the TX gate (stock FUN_7301bdde) */
    out->desc_words[d++] = 0x300001eau | tx_mask_sh;
    out->desc_words[d++] = rfc_spi_cmd(spi_port, (uint16_t)n_rx, off_spi_rx); /* RFIC TX off FIRST */
    if (off_first) { /* the pins move only once the chip has stopped transmitting */
        out->desc_words[d++] = AR8030_S2_RFC_SPI_WORD_TICKS * (uint32_t)n_rx;
        if (has_fem1) out->desc_words[d++] = 0x29000001u | ((uint32_t)fe->fem_bank1_rx << 16);
        if (has_fem2) out->desc_words[d++] = 0x2a000001u | ((uint32_t)fe->fem_bank2_rx << 16);
    } else if (has_fem1 && has_fem2) {
        /* +4.5 us after TX-off: drop PA -> +2.0 us cold-switch SPDT back -> restore FEM RX. */
        out->desc_words[d++] = 0x29000229u | ((uint32_t)fem1_off << 16);
        out->desc_words[d++] = 0x2a0000fau | ((uint32_t)fe->fem_bank2_rx << 16);
        out->desc_words[d++] = 0x29000001u | ((uint32_t)fe->fem_bank1_rx << 16);
    } else if (has_fem1) {
        out->desc_words[d++] = 0x29000229u | ((uint32_t)fe->fem_bank1_rx << 16);
    } else if (has_fem2) {
        out->desc_words[d++] = 0x2a0000fau | ((uint32_t)fe->fem_bank2_rx << 16);
    }
    if (mute) {
        if (!off_first) out->desc_words[d++] = AR8030_S2_RFC_SPI_WORD_TICKS * (uint32_t)n_rx;
        out->desc_words[d++] = rfc_spi_cmd(AR8030_S2_RX_5G_SPI_PORT, 8u, off_unmute);
    }
    out->desc_words[d++] = 0x0000000au;
    out->desc_words[d++] = 0x10000000u;
    out->desc_words[d++] = 0x00000001u;
    out->desc_words[d++] = 0x00000001u;

    out->spi_count   = (uint16_t)fifo_n;
    out->desc_count  = d;
    out->burst_ticks = burst_ticks;
    out->spi_port    = spi_port;
    out->chain_mask  = cm;
    out->gain_code   = gain_code;
    return 0;
}

int ar8030_s2_build_rfc_tx_prog(uint8_t spi_port, uint8_t chain_mask,
                                uint8_t gain_code, uint8_t tx_lpf_code,
                                uint32_t burst_ticks, ar8030_s2_rfc_tx_prog *out) {
    return ar8030_s2_build_rfc_tx_prog_ex(spi_port, chain_mask, gain_code, tx_lpf_code,
                                          burst_ticks, NULL, out);
}

int ar8030_s2_rfc_split_wait(uint32_t wait_ticks, uint32_t out_words[AR8030_S2_RFC_WAIT_WORDS]) {
    if (!out_words || wait_ticks < AR8030_S2_RFC_WAIT_MIN || wait_ticks > AR8030_S2_RFC_WAIT_MAX) return -1;
    uint32_t rem = wait_ticks;
    for (unsigned i = 0u; i < AR8030_S2_RFC_WAIT_WORDS; i++) {
        uint32_t left = AR8030_S2_RFC_WAIT_WORDS - 1u - i;
        uint32_t take = (rem > 0xffffu + left) ? 0xffffu : (rem - left);
        out_words[i] = take;
        rem -= take;
    }
    return 0;
}

int ar8030_s2_rfc_set_wait(ar8030_s2_rfc_tx_prog *prog, uint32_t wait_ticks) {
    uint32_t w[AR8030_S2_RFC_WAIT_WORDS];
    if (!prog || prog->desc_count < AR8030_S2_RFC_WAIT_IDX + AR8030_S2_RFC_WAIT_WORDS) return -1;
    if (ar8030_s2_rfc_split_wait(wait_ticks, w) != 0) return -1;
    for (unsigned i = 0u; i < AR8030_S2_RFC_WAIT_WORDS; i++) {
        prog->desc_words[AR8030_S2_RFC_WAIT_IDX + i] = w[i];
    }
    return 0;
}

static int64_t mod_period(int64_t t) {
    int64_t p = (int64_t)AR8030_BB28_PERIOD_TICKS;
    t %= p;
    return t < 0 ? t + p : t;
}

/* Linear tick at which the RFC program must start its leading wait (= pre-slot - wait). */
static int64_t rfc_wait_origin_ticks(uint32_t ul_bb28, int32_t latency_ticks) {
    return (int64_t)ar8030_bb28_to_ticks(ul_bb28) - (int64_t)AR8030_S2_PRE_SLOT_ADVANCE - (int64_t)latency_ticks;
}

int ar8030_s2_rfc_timing_for_ul(uint32_t ul_bb28, int32_t latency_ticks, ar8030_s2_rfc_timing *out) {
    if (!out || (ul_bb28 & 0xfffffu) >= AR8030_BB28_TICKS_PER_SF) return -1;
    /* wait = origin - sf * 122880 must land in [WAIT_MIN, WAIT_MIN + 122879] */
    int64_t origin = rfc_wait_origin_ticks(ul_bb28, latency_ticks);
    int64_t sf_lin = mod_period(origin - (int64_t)AR8030_S2_RFC_WAIT_MIN);
    uint32_t sf = (uint32_t)(sf_lin / (int64_t)AR8030_BB28_TICKS_PER_SF);
    int64_t wait = mod_period(origin - (int64_t)sf * (int64_t)AR8030_BB28_TICKS_PER_SF);
    if (wait < (int64_t)AR8030_S2_RFC_WAIT_MIN || wait > (int64_t)AR8030_S2_RFC_WAIT_MAX) return -1;

    int64_t sf_start = (int64_t)sf * (int64_t)AR8030_BB28_TICKS_PER_SF;
    out->splice_sf       = sf;
    out->target_sf       = 0x80000000u | sf;
    out->wait_ticks      = (uint32_t)wait;
    out->prog_start_bb28 = ar8030_ticks_to_bb28(mod_period(sf_start + latency_ticks));
    out->pre_slot_bb28   = ar8030_ticks_to_bb28(mod_period(sf_start + latency_ticks + wait));
    out->ul_bb28         = ul_bb28;
    return 0;
}

int ar8030_s2_rfc_wait_in_sf(uint32_t ul_bb28, uint32_t fire_sf, int32_t latency_ticks,
                             uint32_t *wait_ticks) {
    if (!wait_ticks || fire_sf >= AR8030_BB28_SF_MOD || (ul_bb28 & 0xfffffu) >= AR8030_BB28_TICKS_PER_SF) {
        return -1;
    }
    int64_t origin = rfc_wait_origin_ticks(ul_bb28, latency_ticks);
    int64_t wait = mod_period(origin - (int64_t)fire_sf * (int64_t)AR8030_BB28_TICKS_PER_SF);
    if (wait > (int64_t)AR8030_BB28_PERIOD_TICKS / 2) wait -= (int64_t)AR8030_BB28_PERIOD_TICKS; /* already past */
    if (wait < (int64_t)AR8030_S2_RFC_WAIT_MIN || wait > (int64_t)AR8030_S2_RFC_WAIT_MAX) return -1;
    *wait_ticks = (uint32_t)wait;
    return 0;
}

uint32_t ar8030_s2_txdfe_burst_ticks(uint32_t n_samples) {
    if (n_samples == 0u || n_samples > AR8030_S2_TXDFE_MAX_SAMPLES) return 0u;
    uint32_t n_syms = (n_samples + 1023u) / 1024u;
    /* Padded d0 symbols + 1-symbol d1 end-of-burst flush descriptor + 1-symbol filter/ramp drain tail */
    return ((n_syms + 1u) * 1024u) * AR8030_S2_TICKS_PER_15M36 + AR8030_S2_TXDFE_TAIL_TICKS;
}

#define TXDFE_DAC_HZ 247.0e6

int ar8030_s2_txdfe_rate(uint32_t desc[AR8030_S2_TXDFE_DESC_WORDS], double rate_hz) {
    if (!desc || !(rate_hz >= TXDFE_DAC_HZ / 64.0) || rate_hz > TXDFE_DAC_HZ / 16.0) return -1;
    desc[12] = (uint32_t)(16.0 * rate_hz / TXDFE_DAC_HZ * 536870912.0 + 0.5); /* 2^29: four doublings end at the DAC's rate */
    return 0;
}

uint32_t ar8030_s2_txdfe_burst_ticks_at(uint32_t n_samples, double rate_hz) {
    if (n_samples == 0u || n_samples > AR8030_S2_TXDFE_MAX_SAMPLES || !(rate_hz >= 1.0e6)) return 0u;
    const double chunks = (double)((n_samples + 1023u) / 1024u + 1u); /* and the flush */
    return (uint32_t)(chunks * 1024.0 / rate_hz * 122.88e6 + 1.0) + AR8030_S2_TXDFE_TAIL_TICKS;
}

int ar8030_s2_build_txdfe_desc(uint32_t shareram_addr, uint32_t n_samples,
                               uint8_t seq_tag, uint32_t desc_out[AR8030_S2_TXDFE_DESC_WORDS]) {
    if (!desc_out || n_samples == 0u || n_samples > AR8030_S2_TXDFE_MAX_SAMPLES) return -1;
    if ((shareram_addr & 7u) != 0u) return -2;
    uint32_t n_syms = (n_samples + 1023u) / 1024u;
    if (n_syms == 0u) n_syms = 1u;
    if (n_syms > AR8030_S2_TXDFE_MAX_SYMS) return -1;
    uint32_t padded_s = n_syms * 1024u;
    uint32_t byte_len = padded_s * 4u;
    if (shareram_addr < AR8030_S2_TXDFE_DMA_BASE ||
        shareram_addr + byte_len > AR8030_S2_TXDFE_DMA_MAX_END) {
        return -3;
    }

    memset(desc_out, 0, AR8030_S2_TXDFE_DESC_WORDS * sizeof(uint32_t));
    uint32_t dma_qword = (shareram_addr - AR8030_S2_TXDFE_DMA_BASE) >> 3;

    /* Clean-room 15.36 MS/s (16x HB interp to 245.76 MHz DAC: code=6=1024-sample syms,
     * shift=4=popcount(~0x0f), hb_byp_mask=0x0f, dig_gain=0x80=0 dB unity for 12-bit signed IQ)
     * TXDFE SHARERAM DMA descriptor:
     *   - d0[7] burst_start=1, burst_end=1 + tail=0x16 (d1 has burst_en=0 as post-burst 1-sym flush)
     *   - d0[28] report_en=0 (bit 28 = 0) so the 8-slot DTCM status ring never overflows */
    desc_out[0]  = (1u << 31) | (1u << 30); /* seg0 active/present, CP=0 */
    desc_out[1]  = (6u << 28) | (4u << 24) | ((n_syms & 0x3ffu) << 14); /* code 6 = 1024-sample symbols, 4 HB stages */
    desc_out[2]  = 0u; /* seg1 disabled */
    desc_out[4]  = 0u; /* seg2 disabled */
    desc_out[6]  = (1u << 12); /* seg0 valid flag */
    desc_out[7]  = (1u << 24) | (1u << 23) | (8u << 16); /* start+end of burst, interp delay=8 */
    desc_out[9]  = (1u << 31) | (1u << 15) | (6u << 6) | 0x15u; /* burst_en=1, SHARERAM DMA=1, subch=0 (TXDFE/2), rate2=6, mode=0x15 */
    desc_out[10] = 0x05a3u | (0x05a3u << 16);
    desc_out[11] = 0x056au | (0x16u << 12) | (7u << 24); /* end-of-burst tail=0x16, (rate2 + 1) & 0x1f */
    desc_out[12] = 0x20000000u;           /* Q29 fractional resampler ratio 1.0 */
    /* Bypass DPD/CFR/IQMC/DCOC stages, 0x0f (4x 2x-HB = 16x interp), 0x80 unity digital scale */
    desc_out[16] = 0x0080u | (0x0fu << 16) |
                   (1u << 9) | (1u << 11) | (1u << 12) | (1u << 13) | (1u << 14) |
                   (1u << 27) | (1u << 28) | (1u << 29) | (1u << 31);
    /* Stock DPD/CFR-bypass defaults + neutral 1-tap IQMC/DC fields (patched in L1C txdfe2_submit_ring). */
    desc_out[17] = 0x98000000u;
    desc_out[19] = 0x1fba0000u;
    desc_out[20] = 0x10100101u;
    desc_out[21] = 0x202029ffu;
    desc_out[22] = 0x8007fc00u;
    desc_out[24] = 0x028ffc00u;
    desc_out[25] = 0x0007fc00u; /* I-path center tap 0x1ff @ bits[19:10] */
    desc_out[26] = 0x0800u | (3u << 28); /* neutral Q-path amplitude 0x800, mode=3 (bypass) */
    desc_out[28] = (1u << 24) | (1u << 25) | (1u << 29) | 0x00800800u; /* report_en=0 (FUN_000181a4) */
    desc_out[29] = 0x0030u;
    desc_out[30] = 0x000cu;
    desc_out[31] = 0x0018u;
    desc_out[32] = 0x0010u;
    desc_out[33] = dma_qword & 0x3ffffu;
    desc_out[34] = dma_qword & 0x3ffffu;
    desc_out[35] = ((uint32_t)seq_tag << 24) | (padded_s & 0x3ffffu);
    return 0;
}

int64_t ar8030_iq_dot_block_energy(const uint32_t dot_z[16]) {
    if (!dot_z) return 0;
    int64_t sum = 0;
    for (int i = 0; i < 16; i++) {
        sum += (int16_t)(dot_z[i] & 0xffffu);
    }
    return sum;
}

static int cmp_i64(const void *a, const void *b) {
    int64_t x = *(const int64_t *)a;
    int64_t y = *(const int64_t *)b;
    return (x > y) - (x < y);
}

int ar8030_detect_burst_onset_ticks(int64_t cap_arm_tick64,
                                    const int64_t *block_energies,
                                    size_t n_blocks,
                                    size_t samples_per_block,
                                    double sample_rate_hz,
                                    int64_t *out_onset_tick64,
                                    double *out_onset_sample) {
    if (!block_energies || n_blocks < 8u || samples_per_block == 0u || sample_rate_hz <= 0.0) {
        return -1;
    }

    int64_t *sorted = malloc(n_blocks * sizeof(int64_t));
    if (!sorted) return -2;
    memcpy(sorted, block_energies, n_blocks * sizeof(int64_t));
    qsort(sorted, n_blocks, sizeof(int64_t), cmp_i64);

    double noise = (double)sorted[n_blocks / 5u];
    double peak  = (double)sorted[n_blocks - 1u];
    free(sorted);

    if (noise < 1.0) noise = 1.0;
    if (peak < noise * 6.0) return -3;

    double thr = noise + 0.15 * (peak - noise);
    size_t edge = 0;
    int found = 0;
    for (size_t i = 1; i + 4u <= n_blocks; i++) {
        if ((double)block_energies[i - 1u] < thr && (double)block_energies[i] >= thr) {
            int sustained = 1;
            for (size_t k = 1; k < 4u; k++) {
                if ((double)block_energies[i + k] < thr) { sustained = 0; break; }
            }
            if (sustained) {
                edge = i;
                found = 1;
                break;
            }
        }
    }
    if (!found) return -4;

    double e0 = (double)block_energies[edge - 1u];
    double e1 = (double)block_energies[edge];
    double frac = (e1 > e0) ? ((thr - e0) / (e1 - e0)) : 0.0;
    if (frac < 0.0) frac = 0.0;
    if (frac > 1.0) frac = 1.0;

    /* Block center of block i is (i + 0.5) * samples_per_block; rising edge sits between edge-1 and edge. */
    double onset_blk = (double)(edge - 1u) + frac + 0.5;
    double onset_samp = onset_blk * (double)samples_per_block;
    double ticks_per_samp = AR8030_S2_TICK_HZ / sample_rate_hz;

    if (out_onset_sample) *out_onset_sample = onset_samp;
    if (out_onset_tick64) *out_onset_tick64 = cap_arm_tick64 + (int64_t)llround(onset_samp * ticks_per_samp);
    return 0;
}

int64_t ar8030_burst_tick_from_sym0(int64_t cap_arm_tick64, double sym0_offset, ar8030_ul_mode mode) {
    double fs = (mode == AR8030_UL_MODE_2M5) ? 2800000.0 : 5600000.0;
    return cap_arm_tick64 + (int64_t)llround(sym0_offset * (AR8030_S2_TICK_HZ / fs));
}

void ar8030_ul_default_tones(int16_t tone_bins[AR8030_UL_TONES]) {
    if (!tone_bins) return;
    for (int j = 0; j < (int)AR8030_UL_TONES; j++) {
        tone_bins[j] = (int16_t)((j < 108) ? (j - 108) : (j - 107));
    }
}

void ar8030_ul_gen_nco_q15(ar8030_ci16 *nco_conj_out, size_t len, double freq_hz, double fs_hz) {
    if (!nco_conj_out || len == 0u || fs_hz <= 0.0) return;
    const double step = -2.0 * PI_D * freq_hz / fs_hz; /* pre-conjugated for VA.vmpyxp{8op,conj} */
    for (size_t n = 0; n < len; n++) {
        double phi = step * (double)n;
        long ci = lround(32767.0 * cos(phi));
        long cq = lround(32767.0 * sin(phi));
        if (ci > 32767) ci = 32767;
        if (ci < -32768) ci = -32768;
        if (cq > 32767) cq = 32767;
        if (cq < -32768) cq = -32768;
        nco_conj_out[n].i = (int16_t)ci;
        nco_conj_out[n].q = (int16_t)cq;
    }
}

size_t ar8030_ul_synth_to_15m36(const int16_t tone_bins[AR8030_UL_TONES],
                                const ar8030_cf symbols[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES],
                                ar8030_ul_mode mode,
                                float target_peak,
                                int apply_nco,
                                ar8030_ci16 *out,
                                size_t out_cap,
                                int16_t *out_peak) {
    if (!tone_bins || !symbols || !out || out_cap == 0u) return 0;
    if (target_peak <= 0.0f) target_peak = 12000.0f;
    if (target_peak > 30000.0f) target_peak = 30000.0f;

    const size_t td_len = AR8030_UL_DATA_SYMBOLS * AR8030_SYM_5M;
    ar8030_cf *td = calloc(td_len, sizeof(ar8030_cf));
    if (!td) return 0;

    ar8030_synth_uplink_symbols(tone_bins, symbols, td);

    float max_abs = 1e-12f;
    for (size_t i = 0; i < td_len; i++) {
        float ar = fabsf(td[i].re);
        float ai = fabsf(td[i].im);
        if (ar > max_abs) max_abs = ar;
        if (ai > max_abs) max_abs = ai;
    }
    float gain = target_peak / max_abs;

    int up = (mode == AR8030_UL_MODE_2M5) ? 192 : 96;
    int down = 35;
    ar8030_resampler rs;
    if (ar8030_resampler_init(&rs, up, down, 16) != 0) {
        free(td);
        return 0;
    }
    size_t got = ar8030_resample_cf_to_ci16(&rs, td, td_len, out, out_cap, gain);
    ar8030_resampler_free(&rs);
    free(td);

    if (apply_nco && got > 0u) {
        double nco_hz = (mode == AR8030_UL_MODE_2M5) ? AR8030_TX_NCO_2M5_HZ : AR8030_TX_NCO_5M_HZ;
        ar8030_nco_shift_ci16(out, got, nco_hz, 15.36e6);
    }

    if (out_peak) {
        int32_t pk = 0;
        for (size_t i = 0; i < got; i++) {
            int32_t ai = out[i].i < 0 ? -(int32_t)out[i].i : (int32_t)out[i].i;
            int32_t aq = out[i].q < 0 ? -(int32_t)out[i].q : (int32_t)out[i].q;
            if (ai > pk) pk = ai;
            if (aq > pk) pk = aq;
        }
        *out_peak = (pk > 32767) ? 32767 : (int16_t)pk;
    }
    return got;
}

static float ul_pilot_sign(int idx) {
    /* Deterministic clean-room BPSK pilot sign sequence (x^7 + x^6 + 1 LFSR). */
    uint8_t s = 0x5au;
    for (int i = 0; i < idx; i++) {
        uint8_t b = (uint8_t)(((s >> 6) ^ (s >> 5)) & 1u);
        s = (uint8_t)(((s << 1) | b) & 0x7fu);
    }
    return (s & 1u) ? 1.0f : -1.0f;
}

int ar8030_ul_build_dev_frame(uint8_t seq,
                              const open8030_dev_report *report,
                              uint8_t payload_port,
                              const uint8_t *payload,
                              size_t payload_len,
                              ar8030_cf symbols_out[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES]) {
    if (!report || !symbols_out) return -1;

    uint8_t mac_buf[AR8030_LDPC_K / 8];
    memset(mac_buf, 0, sizeof mac_buf);
    int wire_len = open8030_encode_dev_packet(seq, report, payload_port, payload, payload_len,
                                              mac_buf, sizeof mac_buf);
    if (wire_len <= 0) return -2;

    uint8_t info[AR8030_LDPC_K];
    uint8_t cw[AR8030_LDPC_N];
    for (int i = 0; i < AR8030_LDPC_K; i++) {
        info[i] = (uint8_t)((mac_buf[i >> 3] >> (7 - (i & 7))) & 1u);
    }
    ar8030_ldpc_encode_word(info, cw);

    /* Symbol 0: 216 known BPSK reference pilot tones. */
    for (int j = 0; j < (int)AR8030_UL_TONES; j++) {
        symbols_out[j].re = ul_pilot_sign(j);
        symbols_out[j].im = 0.0f;
    }

    /* Symbols 1..13 (13 * 216 = 2808 tones): 2304 LDPC bits + 504 known tail pilot tones. */
    const int data_total = (int)(AR8030_UL_DATA_SYMBOLS - 1u) * (int)AR8030_UL_TONES;
    for (int k = 0; k < data_total; k++) {
        ar8030_cf *dst = &symbols_out[(int)AR8030_UL_TONES + k];
        if (k < AR8030_LDPC_N) {
            /* Match WiMAX LDPC LLR convention: bit 0 -> +1.0, bit 1 -> -1.0 */
            dst->re = cw[k] ? -1.0f : 1.0f;
            dst->im = 0.0f;
        } else {
            dst->re = ul_pilot_sign((int)AR8030_UL_TONES + k);
            dst->im = 0.0f;
        }
    }
    return wire_len;
}

int ar8030_ul_demod_dev_frame(const ar8030_cf symbols_in[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES],
                              uint8_t raw_mac_out[AR8030_LDPC_K / 8],
                              open8030_mac_packet *pkt_out,
                              int *ldpc_flips_out) {
    if (!symbols_in || !raw_mac_out || !pkt_out) return -1;

    /* Estimate common channel phase & gain from symbol 0 BPSK reference pilots. */
    double hr = 0.0, hi = 0.0;
    for (int j = 0; j < (int)AR8030_UL_TONES; j++) {
        double p = (double)ul_pilot_sign(j);
        hr += (double)symbols_in[j].re * p;
        hi += (double)symbols_in[j].im * p;
    }
    double hmag2 = hr * hr + hi * hi;
    if (hmag2 < 1e-12) return -2;

    double inv_h = (double)AR8030_UL_TONES / hmag2;
    double wr = hr * inv_h;
    double wi = -hi * inv_h;

    int16_t llr[AR8030_LDPC_N];
    for (int k = 0; k < AR8030_LDPC_N; k++) {
        ar8030_cf v = symbols_in[(int)AR8030_UL_TONES + k];
        double eq_re = (double)v.re * wr - (double)v.im * wi;
        long q = lround(eq_re * 32.0);
        if (q > 127) q = 127;
        if (q < -127) q = -127;
        llr[k] = (int16_t)q;
    }

    uint8_t dec[AR8030_LDPC_N];
    int flips = 0;
    int rem = ar8030_ldpc_decode_word(llr, NULL, 0, dec, &flips);
    if (ldpc_flips_out) *ldpc_flips_out = flips;
    if (rem != 0) return -3;

    memset(raw_mac_out, 0, AR8030_LDPC_K / 8);
    for (int i = 0; i < AR8030_LDPC_K; i++) {
        if (dec[i]) raw_mac_out[i >> 3] |= (uint8_t)(0x80u >> (i & 7));
    }

    if (open8030_mac_parse(raw_mac_out, AR8030_LDPC_K / 8, pkt_out) != 0) return -4;
    return 0;
}
