/*
 * fpvos_rxdfe.h — Sparrow2 RXDFE descriptor helpers, HW DCOC/IQMC guards, and read-only
 * factory Band 4 calibration parsers (amt.bin flatness trims & rf_nvram.bin RX offsets).
 *
 * Freestanding header (zero libc dependencies beyond stddef.h/stdint.h) shared by the
 * Cortex-M7 L1C bridge, fpvos_view join (--rxdfe-report), and host unit tests.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_RXDFE_H
#define FPVOS_RXDFE_H

#include <stddef.h>
#include <stdint.h>

#define FPVOS_RXDFE_DESC_WORDS     40u    /* 0xa0 bytes */
#define FPVOS_RXDFE_DESC_RING      32u    /* descriptors per path */
#define FPVOS_RXDFE_PATH_STRIDE    (FPVOS_RXDFE_DESC_RING * FPVOS_RXDFE_DESC_WORDS * 4u)
#define FPVOS_RXDFE_CAL_BANDS      3u     /* 2.4, 5.2, 5.8 GHz */
#define FPVOS_RXDFE_CAL_BAND_5G8   2u     /* Band 2 = 5.8 GHz */
#define FPVOS_RXDFE_CAL_WORDS      (FPVOS_RXDFE_CAL_BANDS * 0x120u / 4u + 0x24u) /* the last entry ends 0x90 bytes further on */

/* RXDFE descriptor word 6 (+0x18) & word 13 (+0x34) hardware DCOC / IQMC bits */
#define FPVOS_RXDFE_W6_DC_BYPASS   (1u << 22) /* 0x00400000: 0 = HW digital DCOC on, 1 = bypassed */
#define FPVOS_RXDFE_W6_IQ_BYPASS   (3u << 20) /* 0x00300000: 0 = HW IQMC on, 3 = bypassed */
#define FPVOS_RXDFE_W10_IDENTITY   0x01ff0000u /* 4-tap fractional delay FIR unity pass-through */
#define FPVOS_RXDFE_W13_IQ_EN      0x80000000u
#define FPVOS_RXDFE_IQ_G0_UNITY    2048u
#define FPVOS_RXDFE_IQ_G0_MIN      1024u  /* 0.5x unity: reject zero/corrupt boot calibration */
#define FPVOS_RXDFE_IQ_G0_MAX      3072u  /* 1.5x unity */

/* Runtime control flags in fpvos_l1c_shm.rxdfe_ctl (0 = default: HW DCOC + safe boot-cal IQMC on) */
#define FPVOS_RXDFE_CTL_DCOC_OFF   (1u << 0) /* bench A/B: force HW DCOC bypass */
#define FPVOS_RXDFE_CTL_IQMC_OFF   (1u << 1) /* bench A/B: force HW IQMC bypass */

/* Read-only factory /cali/sdr/nvram/amt.bin Band 4 gain flatness layout:
 *   0x50-byte "SDRH" header + AMT payload (also staged headerless at 0x73005000 by LK):
 *     +0x7c..+0x7f: Band 4 frequency step_mhz per antenna (20 MHz default)
 *     +0x608 + ant*30: 15 pairs of int8 { lna_on_trim, lna_bypass_trim } from 5725 MHz. */
#define FPVOS_AMT_HDR_BYTES        0x50u
#define FPVOS_AMT_B4_STEP_OFF      0x7cu
#define FPVOS_AMT_B4_TRIM_OFF      0x608u
#define FPVOS_AMT_B4_ANT_STRIDE    30u
#define FPVOS_AMT_B4_BINS          15u
#define FPVOS_AMT_B4_BASE_MHZ      5725
#define FPVOS_AMT_B4_PAY_MIN       (FPVOS_AMT_B4_TRIM_OFF + 4u * FPVOS_AMT_B4_ANT_STRIDE)
#define FPVOS_AMT_B4_MIN_BYTES     (FPVOS_AMT_HDR_BYTES + FPVOS_AMT_B4_PAY_MIN)
#define FPVOS_AMT_TRIM_MIN         (-12)
#define FPVOS_AMT_TRIM_MAX         12

/* External 5.8 GHz FEM Bank 2 GPIO (0x5200c818) LNA bypass pins (pins 18 & 20 only) */
#define FPVOS_FEM_LNA_BYPASS_MASK  0x14u

typedef struct {
    uint8_t  dc_bypass;     /* w[6] bit 22 */
    uint8_t  iq_bypass;     /* w[6] bits 20 and 21; 3 = no correction */
    uint8_t  iq_mode;       /* w[12][2:0] */
    uint8_t  out_mode;      /* w[7][31:29]: 6 = raw time-domain IQ banks, 7 = stock O4 */
    uint8_t  sh0, sh1, sh2, sh3; /* w[7] pipeline stage right-shifts */
    uint16_t c10, c11, c00, c01, coeff;
    int16_t  g1;            /* w[13][27:16], signed: I into Q, 2048 = 1 */
    uint16_t g0;            /* w[13][13:0]: gain of Q, 2048 = 1 */
    int16_t  dc_i, dc_q;    /* w[9]: start values */
} fpvos_rxdfe_info;

typedef struct {
    uint8_t  valid, mode;
    int16_t  g1;
    uint16_t g0;
} fpvos_rxdfe_cal;

typedef struct {
    uint8_t  valid;
    uint8_t  step_mhz[4];
    uint8_t  bin_idx[4];
    int8_t   lna_on[4];     /* Band 4 2 dB gain-table index trim steps (clamped -12..+12) */
    int8_t   lna_bypass[4]; /* Band 4 2 dB gain-table index trim steps with FEM LNA bypass */
} fpvos_amt_b4_trims;

static inline int16_t fpvos_rxdfe_s12(uint32_t v) { return (int16_t)((int32_t)((v & 0xfffu) ^ 0x800u) - 0x800); }

/* Offset of the descriptor a path was given last; next_idx is where the L1C will write the next one. */
static inline uint32_t fpvos_rxdfe_last_off(uint32_t path, uint32_t next_idx) {
    return path * FPVOS_RXDFE_PATH_STRIDE +
           ((next_idx + FPVOS_RXDFE_DESC_RING - 1u) % FPVOS_RXDFE_DESC_RING) * FPVOS_RXDFE_DESC_WORDS * 4u;
}

static inline void fpvos_rxdfe_decode(const uint32_t d[FPVOS_RXDFE_DESC_WORDS], fpvos_rxdfe_info *o) {
    o->dc_bypass = (uint8_t)((d[6] >> 22) & 1u);
    o->iq_bypass = (uint8_t)((d[6] >> 20) & 3u);
    o->iq_mode   = (uint8_t)(d[12] & 7u);
    o->out_mode  = (uint8_t)((d[7] >> 29) & 7u);
    o->sh0 = (uint8_t)((d[7] >> 12) & 0xfu);
    o->sh1 = (uint8_t)((d[7] >> 16) & 0xfu);
    o->sh2 = (uint8_t)((d[7] >> 20) & 0xfu);
    o->sh3 = (uint8_t)((d[7] >> 24) & 0xfu);
    o->c00 = (uint16_t)(d[10] & 0x3ffu); o->c01 = (uint16_t)((d[10] >> 16) & 0x3ffu);
    o->c10 = (uint16_t)(d[11] & 0x3ffu); o->c11 = (uint16_t)((d[11] >> 16) & 0x3ffu);
    o->coeff = (uint16_t)((d[12] >> 16) & 0x3fffu);
    o->g1 = fpvos_rxdfe_s12(d[13] >> 16);
    o->g0 = (uint16_t)(d[13] & 0x3fffu);
    o->dc_i = fpvos_rxdfe_s12(d[9]);
    o->dc_q = fpvos_rxdfe_s12(d[9] >> 16);
}

/* One entry of the boot calibration; t starts at TG_S2DSP_L1C_IQ_CAL_SHM. */
static inline void fpvos_rxdfe_cal_entry(const uint32_t t[FPVOS_RXDFE_CAL_WORDS], uint32_t band, uint32_t ant,
                                         fpvos_rxdfe_cal *o) {
    const uint32_t *e = t + (band * 0x120u + ant * 0x24u + 0x90u) / 4u;
    o->mode  = (uint8_t)(e[0] & 0xffu);
    o->g1    = fpvos_rxdfe_s12(e[5]);
    o->g0    = (uint16_t)(e[6] & 0x3fffu);
    o->valid = (e[8] & 0xffffu) != 0u;
}

static inline int fpvos_rxdfe_g0_sane(uint32_t g0) {
    return g0 >= FPVOS_RXDFE_IQ_G0_MIN && g0 <= FPVOS_RXDFE_IQ_G0_MAX;
}

static inline int fpvos_rxdfe_cal_valid(const fpvos_rxdfe_cal *cal) {
    return cal != NULL && cal->valid != 0u && fpvos_rxdfe_g0_sane(cal->g0);
}

/* Enforce HW RXDFE digital DCOC and boot-calibrated IQMC invariants on a live descriptor:
 *   - DCOC (d[6] bit 22): enabled by default; bypassed only if FPVOS_RXDFE_CTL_DCOC_OFF is set.
 *   - IQMC (d[6] bits 21:20, d[10..13]):
 *       * if stock L1C already enabled IQMC with sane g0, preserve stock's full d[10..13]
 *         (including its 4-tap fractional delay FIR);
 *       * if bypassed (or g0 is invalid/zero), populate d[10..13] from valid boot cal and enable;
 *       * if no valid boot cal exists, force IQMC bypass so hardware never multiplies Q by 0. */
static inline void fpvos_rxdfe_apply_hw_cal(volatile uint32_t *d, const fpvos_rxdfe_cal *cal, uint32_t ctl) {
    uint32_t w6 = d[6];
    if (ctl & FPVOS_RXDFE_CTL_DCOC_OFF) w6 |= FPVOS_RXDFE_W6_DC_BYPASS;
    else                                w6 &= ~FPVOS_RXDFE_W6_DC_BYPASS;

    if (ctl & FPVOS_RXDFE_CTL_IQMC_OFF) {
        w6 |= FPVOS_RXDFE_W6_IQ_BYPASS;
    } else if ((w6 & FPVOS_RXDFE_W6_IQ_BYPASS) == 0u && fpvos_rxdfe_g0_sane(d[13] & 0x3fffu)) {
        /* Stock L1C already populated valid IQMC + 4-tap fractional delay FIR: keep untouched. */
    } else if (fpvos_rxdfe_cal_valid(cal)) {
        d[10] = FPVOS_RXDFE_W10_IDENTITY;
        d[11] = 0u;
        d[12] = (d[12] & ~7u) | ((uint32_t)cal->mode & 7u);
        d[13] = FPVOS_RXDFE_W13_IQ_EN
              | (((uint32_t)(uint16_t)cal->g1 & 0xfffu) << 16)
              | ((uint32_t)cal->g0 & 0x3fffu);
        w6 &= ~FPVOS_RXDFE_W6_IQ_BYPASS;
    } else {
        w6 |= FPVOS_RXDFE_W6_IQ_BYPASS;
    }
    d[6] = w6;
}

static inline int8_t fpvos_amt_clamp_trim(int32_t v) {
    if (v < FPVOS_AMT_TRIM_MIN) return (int8_t)FPVOS_AMT_TRIM_MIN;
    if (v > FPVOS_AMT_TRIM_MAX) return (int8_t)FPVOS_AMT_TRIM_MAX;
    return (int8_t)v;
}

/* Parse Band 4 per-antenna gain flatness trims from headerless AMT payload (e.g. SHARERAM 0x73005000). */
static inline int fpvos_amt_parse_b4_payload(const uint8_t *payload, size_t payload_len,
                                             int freq_mhz, fpvos_amt_b4_trims *out) {
    if (!out) return 0;
    out->valid = 0u;
    for (uint32_t a = 0u; a < 4u; a++) {
        out->step_mhz[a] = 0u;
        out->bin_idx[a] = 0u;
        out->lna_on[a] = 0;
        out->lna_bypass[a] = 0;
    }
    if (!payload || payload_len < FPVOS_AMT_B4_PAY_MIN) return 0;

    int df = freq_mhz - FPVOS_AMT_B4_BASE_MHZ;
    if (df < 0) df = 0;
    for (uint32_t a = 0u; a < 4u; a++) {
        uint8_t step = payload[FPVOS_AMT_B4_STEP_OFF + a];
        if (step < 10u) step = 20u;
        int idx = (step == 10u) ? (df / 10) : ((df / (int)step) * ((int)step / 10) + 1);
        if (idx < 0) idx = 0;
        if (idx >= (int)FPVOS_AMT_B4_BINS) idx = (int)FPVOS_AMT_B4_BINS - 1;
        const size_t off = FPVOS_AMT_B4_TRIM_OFF + (size_t)a * FPVOS_AMT_B4_ANT_STRIDE + (size_t)idx * 2u;
        out->step_mhz[a]   = step;
        out->bin_idx[a]    = (uint8_t)idx;
        out->lna_on[a]     = fpvos_amt_clamp_trim((int8_t)payload[off + 0u]);
        out->lna_bypass[a] = fpvos_amt_clamp_trim((int8_t)payload[off + 1u]);
    }
    out->valid = 1u;
    return 1;
}

/* Parse Band 4 per-antenna gain flatness trims from a raw /cali/sdr/nvram/amt.bin buffer ("SDRH" + payload). */
static inline int fpvos_amt_parse_b4_file_buf(const uint8_t *buf, size_t len,
                                              int freq_mhz, fpvos_amt_b4_trims *out) {
    if (!out) return 0;
    if (!buf || len < FPVOS_AMT_B4_MIN_BYTES ||
        buf[0] != (uint8_t)'S' || buf[1] != (uint8_t)'D' ||
        buf[2] != (uint8_t)'R' || buf[3] != (uint8_t)'H') {
        (void)fpvos_amt_parse_b4_payload(NULL, 0u, freq_mhz, out);
        return 0;
    }
    return fpvos_amt_parse_b4_payload(buf + FPVOS_AMT_HDR_BYTES, len - FPVOS_AMT_HDR_BYTES, freq_mhz, out);
}

/* Compute per-antenna gain-table index trims for antennas 0..1 to send to the AP bridge:
 *   - Stock L1C already applies amt.bin lna_on[] when computing RXGAIN_WORD(0..1).
 *   - When external FEM LNA bypass is enabled without apply_full, emit the exact delta
 *     (lna_bypass[a] - lna_on[a]) that stock L1C does not know about.
 *   - When apply_full is nonzero (--amt-trim / FPVOS_AMT_TRIM=1), emit the full factory trim. */
static inline void fpvos_amt_residual_trim(const fpvos_amt_b4_trims *trims, int lna_bypass,
                                           int apply_full, int8_t out_trim[2]) {
    out_trim[0] = 0;
    out_trim[1] = 0;
    if (!trims || !trims->valid) return;
    for (uint32_t a = 0u; a < 2u; a++) {
        int32_t t = 0;
        if (apply_full)      t = lna_bypass ? trims->lna_bypass[a] : trims->lna_on[a];
        else if (lna_bypass) t = (int32_t)trims->lna_bypass[a] - (int32_t)trims->lna_on[a];
        out_trim[a] = fpvos_amt_clamp_trim(t);
    }
}

/* Decode the 4 signed int8 Band 4 per-antenna RX offsets at rf_nvram.bin + 0x2c (0x7300282c). */
static inline void fpvos_rfnvram_b4_rx_off(uint32_t word, int8_t out[4]) {
    for (uint32_t a = 0u; a < 4u; a++) out[a] = (int8_t)((word >> (a * 8u)) & 0xffu);
}

/* Extract the external 5.8 GHz FEM LNA bypass bits (pins 18 & 20 = 0x14) from RF GPIO Bank 2. */
static inline uint8_t fpvos_fem_lna_bypass_bits(uint32_t bank2) {
    return (uint8_t)(bank2 & FPVOS_FEM_LNA_BYPASS_MASK);
}

#endif
