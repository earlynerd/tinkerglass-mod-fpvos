/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * fpvos_tx_pwr.h — Stock-faithful Sparrow2 Band 3/4/5 TX power-limit, unit-calibration,
 *                  live SCP thermal protection, Band 4 TX resonator/LPF, TXDFE IQMC/DC
 *                  calibration, and sliding-window duty-cycle helpers.
 *
 * Pure freestanding C (no libc, no floating-point, no 64-bit division) shared between
 * dsp/m7/l1c/, dsp/m7/ap_fpvos.c, service/, and host unit tests (test/fpvos_tx_pwr_test.c).
 *
 * All stock calibration tables are staged read-only from the goggles' own partitions into
 * volatile SHARERAM at boot (pwr.bin @ 0x73000000, rf_nvram.bin @ 0x73002800,
 * amt.bin @ 0x73005000); zero flash or NVRAM writes.
 */
#ifndef FPVOS_TX_PWR_H
#define FPVOS_TX_PWR_H

#include <stddef.h>
#include <stdint.h>

#if defined(__has_include)
#if __has_include("tg_fpvos_contract.h")
#include "tg_fpvos_contract.h"
#endif
#endif

#ifdef TG_S2DSP_PWR_TABLE_SHM_BASE
#define FPVOS_TX_PWR_TABLE_ADDR   ((uint32_t)TG_S2DSP_PWR_TABLE_SHM_BASE)
#else
#define FPVOS_TX_PWR_TABLE_ADDR   0x73000000u
#endif
#ifdef TG_S2DSP_RF_NVRAM_BASE
#define FPVOS_TX_RF_NVRAM_ADDR    ((uint32_t)TG_S2DSP_RF_NVRAM_BASE)
#else
#define FPVOS_TX_RF_NVRAM_ADDR    0x73002800u
#endif
#ifdef TG_S2DSP_AMT_SHM_BASE
#define FPVOS_TX_AMT_TABLE_ADDR   ((uint32_t)TG_S2DSP_AMT_SHM_BASE)
#else
#define FPVOS_TX_AMT_TABLE_ADDR   0x73005000u
#endif
#ifdef TG_S2DSP_SCP_TEMP_PA0_ADDR
#define FPVOS_TX_SCP_TEMP_PA0     ((uint32_t)TG_S2DSP_SCP_TEMP_PA0_ADDR)
#define FPVOS_TX_SCP_TEMP_PA1     ((uint32_t)TG_S2DSP_SCP_TEMP_PA1_ADDR)
#define FPVOS_TX_SCP_TEMP_DIE     ((uint32_t)TG_S2DSP_SCP_TEMP_DIE_ADDR)
#else
#define FPVOS_TX_SCP_TEMP_PA0     0x61000540u
#define FPVOS_TX_SCP_TEMP_PA1     0x61000544u
#define FPVOS_TX_SCP_TEMP_DIE     0x61000714u
#endif

#ifdef TG_S2DSP_TXDFE_5G_LANE
#define FPVOS_TX_LANE_BASE        ((uint8_t)TG_S2DSP_TXDFE_5G_LANE)
#else
#define FPVOS_TX_LANE_BASE        2u
#endif
#if (defined(TG_S2DSP_BOARD_N3) && TG_S2DSP_BOARD_N3) || defined(S2_BOARD_N3)
#define FPVOS_TX_BOARD_N3         1u
#else
#define FPVOS_TX_BOARD_N3         0u
#endif
#define FPVOS_TX_ANT_MAX          (FPVOS_TX_BOARD_N3 ? 1u : 3u)

#define FPVOS_TX_PWR_HDR_OFF      0x0160u /* SDRH + table header bytes in pwr.bin before block 0 */
#define FPVOS_TX_PWR_BLOCK_BYTES  8192u   /* 1 active regulatory region block */
#define FPVOS_TX_RFNV_BYTES       10240u  /* rf_nvram.bin payload size */
#define FPVOS_TX_AMT_BYTES        24576u  /* amt.bin prefix covering TX/RX cal tables */
#define FPVOS_TX_REGION_FCC       0u
#define FPVOS_TX_REGION_CE        1u      /* conservative +12.5 dBm worldwide fallback */
#define FPVOS_TX_REGION_MAX       14u

/* Volatile SHARERAM offsets inside staged stock blobs */
#define FPVOS_TX_PWR_B3_OFF       0x0b0eu /* 5470..5724 MHz, 255 ch / mode */
#define FPVOS_TX_PWR_B4_OFF       0x1504u /* 5725..5874 MHz, 150 ch / mode */
#define FPVOS_TX_PWR_B5_OFF       0x1ae0u /* 5875..5924 MHz,  50 ch / mode */
#define FPVOS_TX_PWR_FORBIDDEN    (-100)  /* 0x9c = -50.0 dBm channel lockout sentinel */

#define FPVOS_TX_RFNV_ANT_OFF     0x000cu /* + band*8 + ant (int8, 0.25 dB units) */
#define FPVOS_TX_RFNV_GAIN_TBL    0x0914u /* + band*0x13c + idx*4 (79 x uint32) */
#define FPVOS_TX_RFNV_TEMP_EN     0x12f4u /* + band (uint8) */
#define FPVOS_TX_RFNV_TEMP_CURVE  0x12fcu /* + band*46 + i*2 (23 x {int8 C, int8 hdb}) */

#define FPVOS_TX_AMT_FLAGS_OFF    0x0008u /* bit 7 = factory calibrated */
#define FPVOS_TX_AMT_STEP_BASE    0x001cu /* + band*8 + ant (uint8, MHz step) */
#define FPVOS_TX_AMT_TEMP_BASE    0x009cu /* + band*16 + ant*2 ({int8 C, uint8 en}) */
#define FPVOS_TX_AMT_B3_CAL_BASE  0x0d28u /* + ant*130 (int8, 0.5 dB) */
#define FPVOS_TX_AMT_B4_CAL_BASE  0x1138u /* + ant*75  (int8, 0.5 dB) */
#define FPVOS_TX_AMT_B5_CAL_BASE  0x1390u /* + ant*25  (int8, 0.5 dB) */

/* Safety rejection reason flags (solution.reject_mask) */
#define FPVOS_TX_REJ_BLOBS_INVALID (1u << 0) /* pwr/rf_nvram/amt not staged or failed checks */
#define FPVOS_TX_REJ_BAD_ANT       (1u << 1) /* antenna not in 5.8 GHz TX set {0..3} */
#define FPVOS_TX_REJ_BAD_FREQ      (1u << 2) /* freq outside Band 3/4/5 (5470..5924 MHz) */
#define FPVOS_TX_REJ_FORBIDDEN_CH  (1u << 3) /* pwr.bin sentinel 0x9c (-50 dBm) lockout */
#define FPVOS_TX_REJ_AMT_UNCAL     (1u << 4) /* amt.bin bit 7 factory-cal flag missing */
#define FPVOS_TX_REJ_THERMAL_TRIP  (1u << 5) /* SCP PA/die temp invalid or >= cutoff */
#define FPVOS_TX_REJ_DUTY_LIMIT    (1u << 6) /* sliding-window TX duty-cycle guard active */
#define FPVOS_TX_REJ_NOT_SOLVED    (1u << 7) /* TX power solver not yet run for channel */

/* Hard thermal limits (PA in deg C, SoC die in 0.1 deg C) */
#define FPVOS_TX_TEMP_PA_THROTTLE_C  80
#define FPVOS_TX_TEMP_PA_CUTOFF_C    85
#define FPVOS_TX_TEMP_DIE_THROTTLE_D 900 /* 90.0 C */
#define FPVOS_TX_TEMP_DIE_CUTOFF_D   950 /* 95.0 C */

/* Default conservative cap (+12.5 dBm = 25 half-dB) and absolute hardware cap (+31.0 dBm = 62) */
#define FPVOS_TX_DEFAULT_CAP_HDB  25
#define FPVOS_TX_MIN_PWR_HDB      (-8)   /* -4.0 dBm (idx 78) */
#define FPVOS_TX_MAX_CAP_HDB      62     /* +31.0 dBm */
#define FPVOS_TX_GAIN_IDX_MAX     78u

/* Stock RC-calibrated RFIC TX analog LPF multipliers (tx_cap = 3 + ((mult * (rc1 + 38)) >> 15)) */
#define FPVOS_TX_LPF_MULT_5M      0x1e780u /* narrow (~6-7 MHz) */
#define FPVOS_TX_LPF_MULT_10M     0x0f3c0u /* ~10-13 MHz (generous for 5 MHz reply + NCO) */
#define FPVOS_TX_LPF_MULT_20M     0x0a488u /* ~20 MHz */
#define FPVOS_TX_LPF_MULT_33M     0x079e0u /* ~33 MHz */
#define FPVOS_TX_LPF_MULT_40M     0x06180u /* ~40 MHz */

/* Sliding-window TX duty-cycle guard (100 x 1 ms buckets, max 50 ms = 50% @ 122.88 MHz;
 * accommodates 40 MHz TDD 4.234 ms cycle with 1.895 ms UL replies = 44.7% duty). */
#define FPVOS_TX_DUTY_WIN_MS      100u
#define FPVOS_TX_DUTY_MAX_TICKS   (50u * 122880u) /* 6,144,000 ticks */

/* TXDFE volatile 1-tap IQMC + TX DC/LO-leakage calibration flags */
#define FPVOS_TX_CAL_IQMC_EN      (1u << 0)
#define FPVOS_TX_CAL_DC_EN        (1u << 1)

struct fpvos_tx_temps {
    int16_t pa_ch0_c;    /* 0x61000540: RFIC1/FEM ch0 thermistor (deg C) */
    int16_t pa_ch1_c;    /* 0x61000544: RFIC1/FEM ch1 thermistor (deg C) */
    int16_t soc_die_d10; /* 0x61000714: Sparrow2 SoC TSEN (0.1 deg C) */
    uint8_t valid;       /* 1 if all 3 sensors are in plausible physical range */
    uint8_t throttle;    /* 1 if approaching thermal limit (-6.0 dB auto-backoff) */
    uint8_t cutoff;      /* 1 if over-temperature or invalid sensor hard lockout */
};

struct fpvos_tx_pwr_query {
    uint32_t freq_khz;         /* 5470000..5924000 kHz */
    uint8_t  ant_idx;          /* 0..3 (ANT0/2 -> RFIC1 Ch0/Lane 2, ANT1/3 -> Ch1/Lane 3) */
    uint8_t  pwr_mode;         /* pwr.bin mode slice (2=conservative, 5=20M, 8=40M) */
    uint8_t  mimo_2tx;         /* 1 = 2-chain MIMO (-3.0 dB stock backoff) */
    uint8_t  papr_backoff_hdb; /* extra waveform PAPR backoff in 0.5 dB steps */
    int8_t   req_pwr_hdb;      /* requested output power in 0.5 dB units (e.g. 20 = +10.0 dBm) */
};

struct fpvos_tx_pwr_solution {
    uint32_t reject_mask;      /* 0 = SAFE & ALLOWED; nonzero = FPVOS_TX_REJ_* */
    uint8_t  band;             /* 3 (5.47-5.72G), 4 (5.725-5.874G), 5 (5.875-5.924G) */
    uint8_t  tx_lane;          /* 2 (RFIC1 Ch0) or 3 (RFIC1 Ch1) */
    uint8_t  spdt_b2;          /* 0x5200c818 Bank 2 SPDT routing (0x02=ANT0/1, 0x01=ANT2/3) */
    uint8_t  fem_tx_b1;        /* 0x5200c814 Bank 1 PA-ON bits (0x14=FEM#0, 0xa0=FEM#1) */
    int8_t   pwr_bin_cap_hdb;  /* raw pwr.bin regulatory ceiling (0.5 dB; -100 = forbidden) */
    int8_t   eff_target_hdb;   /* clamped target power after all limits (0.5 dB) */
    int8_t   rfnv_ant_off_q2;  /* rf_nvram.bin antenna path offset (0.25 dB units) */
    int8_t   amt_trim_hdb;     /* amt.bin interpolated factory TX trim (0.5 dB) */
    int8_t   temp_comp_hdb;    /* rf_nvram.bin 23-pt thermal delta (0.5 dB) */
    int8_t   cal_temp_c;       /* amt.bin factory calibration temperature (deg C) */
    int16_t  live_temp_c;      /* live SCP PA/FEM thermistor (deg C) */
    uint8_t  gain_idx;         /* clamped RFIC gain table index [0..78] */
    uint8_t  rfic_tx_gain;     /* RFIC1 reg 0x17 (Ch0) / 0x3f (Ch1) value */
    uint8_t  dig_shift;        /* 0, 1, or 2 */
    uint8_t  txdfe_dig_gain;   /* 0x80 >> dig_shift (0x80 / 0x40 / 0x20) */
    uint8_t  res_reg45;        /* RFIC1 Bank 3/8 reg 0x45 (TX resonator cap) */
    uint8_t  res_reg41;        /* RFIC1 Bank 3/8 reg 0x41 (TX resonator band) */
    uint8_t  res_b9b2_45;      /* RFIC1 Bank 9/2 reg 0x45 low 5b */
};

struct fpvos_tx_cal {
    uint8_t  flags;            /* FPVOS_TX_CAL_* */
    uint8_t  rsv;
    int16_t  c_phase;          /* signed 12-bit TX IQMC phase cross-term [-2048..+2047] */
    uint16_t g_q;              /* 14-bit TX IQMC Q-path amplitude (0 or 0x0800 = neutral) */
    int16_t  dc_i;             /* signed 12-bit TX DC / LO-leakage I [-2048..+2047] */
    int16_t  dc_q;             /* signed 12-bit TX DC / LO-leakage Q [-2048..+2047] */
};

struct fpvos_tx_duty {
    uint32_t ticks[FPVOS_TX_DUTY_WIN_MS];
    uint32_t sum_ticks;
    uint32_t head;
};

static inline uint32_t fpvos_tx_rd32(const volatile uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static inline uint32_t fpvos_tx_fnv1a(uint32_t h, const volatile uint8_t *p, uint32_t n) {
    for (uint32_t i = 0u; i < n; i++) {
        h ^= (uint32_t)p[i];
        h *= 16777619u;
    }
    return h;
}

static inline int16_t fpvos_tx_clamp_s12(int32_t v) {
    if (v > 2047) return 2047;
    if (v < -2048) return -2048;
    return (int16_t)v;
}

/* Evaluate live SCP shared-SRAM thermistors (PA0/PA1 in deg C, SoC die in 0.1 deg C). */
static inline void fpvos_tx_temps_eval(int16_t pa0_c, int16_t pa1_c, int16_t die_d10,
                                       struct fpvos_tx_temps *out) {
    if (!out) return;
    out->pa_ch0_c    = pa0_c;
    out->pa_ch1_c    = pa1_c;
    out->soc_die_d10 = die_d10;
    int ok0 = (pa0_c > -40 && pa0_c < 140 && pa0_c != 0);
    int ok1 = (pa1_c > -40 && pa1_c < 140 && pa1_c != 0);
    int okd = (die_d10 > -400 && die_d10 < 1400 && die_d10 != 0);
    out->valid    = (uint8_t)((ok0 && ok1 && okd) ? 1u : 0u);
    out->throttle = (uint8_t)((pa0_c >= FPVOS_TX_TEMP_PA_THROTTLE_C ||
                               pa1_c >= FPVOS_TX_TEMP_PA_THROTTLE_C ||
                               die_d10 >= FPVOS_TX_TEMP_DIE_THROTTLE_D) ? 1u : 0u);
    out->cutoff   = (uint8_t)((!out->valid ||
                               pa0_c >= FPVOS_TX_TEMP_PA_CUTOFF_C ||
                               pa1_c >= FPVOS_TX_TEMP_PA_CUTOFF_C ||
                               die_d10 >= FPVOS_TX_TEMP_DIE_CUTOFF_D) ? 1u : 0u);
}

/* A cutoff for heat stays until every sensor is below its throttle threshold again, so TX does not flap at the limit. A sensor
 * that cannot be read stops TX too, but only while that lasts. `hot`: what this returned last time (0 at first). */
static inline uint8_t fpvos_tx_temps_hold(struct fpvos_tx_temps *t, uint8_t hot) {
    if (t->valid) hot = (uint8_t)((t->cutoff || (hot && t->throttle)) ? 1u : 0u);
    if (hot) t->cutoff = 1u;
    return hot;
}

/* Exact Band 3/4/5 48-point TX resonator lookup (Banks 9/2/3/8). */
static inline void fpvos_tx_resonator_lookup(uint32_t freq_khz, uint8_t *reg45_out,
                                             uint8_t *reg41_out, uint8_t *b9b2_45_out) {
    static const uint16_t k_nf[48] = {
           0u,    0u,    0u,    0u,    0u,    0u,    0u, 1913u,
        1937u, 1961u, 1986u, 2010u, 2034u, 2058u, 2082u, 2107u,
        2131u, 2155u, 2179u, 2203u, 2228u, 2252u, 2276u, 2284u,
        2284u, 2284u, 2284u, 2284u, 2301u, 2325u, 2349u, 2374u,
        2398u, 2422u, 2446u, 2470u, 2494u, 2519u, 2543u, 2567u,
        2584u, 2618u, 2640u, 2664u, 2688u, 2712u, 2737u, 2761u,
    };
    static const uint8_t k_tbl0[48] = {
        28u, 27u, 27u, 26u, 26u, 25u, 25u, 24u,
        24u, 23u, 23u, 22u, 22u, 21u, 21u, 20u,
        20u, 19u, 18u, 18u, 17u, 17u, 16u, 16u,
        15u, 15u, 14u, 14u, 13u, 13u, 12u, 12u,
        11u, 11u, 10u,  9u,  9u,  8u,  8u,  7u,
         7u,  6u,  6u,  5u,  5u,  4u,  4u,  3u,
    };
    static const uint8_t k_tbl1[48] = {
        20u, 19u, 19u, 18u, 18u, 17u, 17u, 16u,
        15u, 15u, 14u, 14u, 13u, 13u, 12u, 12u,
        11u, 10u, 10u,  9u,  9u,  8u,  8u,  7u,
         7u,  6u,  6u,  5u,  4u,  4u,  3u,  3u,
         2u,  2u,  1u,  1u,  0u,  0u,  0u,  0u,
         0u,  0u,  0u,  0u,  0u,  0u,  0u,  0u,
    };
    static const uint8_t k_tbl2[48] = {
         2u,  2u,  2u,  2u,  2u,  2u,  2u,  2u,
         1u,  1u,  1u,  1u,  1u,  1u,  1u,  1u,
         1u,  1u,  1u,  1u,  1u,  1u,  1u,  1u,
         1u,  1u,  1u,  1u,  1u,  1u,  1u,  1u,
         1u,  1u,  1u,  1u,  1u,  1u,  1u,  1u,
         1u,  0u,  0u,  0u,  0u,  0u,  0u,  0u,
    };
    uint32_t f_mhz = (freq_khz + 500u) / 1000u;
    uint32_t nf = (f_mhz >= 3186u) ? (f_mhz - 3186u) : 2284u;
    uint32_t idx = 0u;
    while (idx < 48u && (uint32_t)k_nf[idx] < nf) idx++;
    if (idx > 0u) idx--;
    if (idx >= 48u) idx = 47u;
    if (reg45_out)   *reg45_out   = (uint8_t)(k_tbl1[idx] & 0x1fu);
    if (reg41_out)   *reg41_out   = k_tbl2[idx];
    if (b9b2_45_out) *b9b2_45_out = (uint8_t)(k_tbl0[idx] & 0x1fu);
}

/* Compute RFIC TX analog LPF capacitor code from RFIC1 RC cal code. */
static inline uint8_t fpvos_tx_lpf_cap(uint32_t rc_code, uint32_t mult_tx) {
    uint32_t c = 3u + ((mult_tx * (rc_code + 38u)) >> 15);
    if (c > 255u) c = 255u;
    return (uint8_t)c;
}

/* Validate staged pwr.bin (8 KiB), rf_nvram.bin (10 KiB), and amt.bin (24 KiB).
 * Returns bitmask: bit0=pwr, bit1=rf_nvram, bit2=amt (0x07 = all valid). */
static inline uint32_t fpvos_tx_pwr_validate_blobs(const volatile uint8_t *pwr,
                                                   const volatile uint8_t *rfnv,
                                                   const volatile uint8_t *amt,
                                                   uint32_t *crc_out) {
    uint32_t vmask = 0u;
    if (pwr) {
        int ok = 1;
        uint32_t allowed = 0u;
        for (uint32_t ch = 0u; ch < 150u; ch++) {
            int8_t v = (int8_t)pwr[FPVOS_TX_PWR_B4_OFF + 2u * 150u + ch];
            if (v == FPVOS_TX_PWR_FORBIDDEN) continue;
            if (v < -20 || v > 64) { ok = 0; break; }
            if (v > 0) allowed++;
        }
        if (ok && allowed >= 20u) vmask |= 1u;
    }
    if (rfnv) {
        int ok = 1;
        const volatile uint8_t *gtbl4 = rfnv + FPVOS_TX_RFNV_GAIN_TBL + 4u * 0x13cu;
        uint32_t e0  = fpvos_tx_rd32(gtbl4);
        uint32_t e78 = fpvos_tx_rd32(gtbl4 + 78u * 4u);
        if ((e0 & 0xffu) < 0x80u || (e0 & 0xffu) > 0xf8u || (e0 >> 28) != 0u) ok = 0;
        if ((e78 & 0xffu) == 0u  || (e78 & 0xffu) > 0x30u || (e78 >> 28) > 2u) ok = 0;
        for (uint32_t i = 0u; i < 79u && ok; i++) {
            if ((fpvos_tx_rd32(gtbl4 + i * 4u) >> 28) > 2u) ok = 0;
        }
        int8_t prev_t = -128;
        for (uint32_t i = 0u; i < 23u && ok; i++) {
            int8_t tc = (int8_t)rfnv[FPVOS_TX_RFNV_TEMP_CURVE + 4u * 46u + i * 2u];
            int8_t dh = (int8_t)rfnv[FPVOS_TX_RFNV_TEMP_CURVE + 4u * 46u + i * 2u + 1u];
            if (tc <= prev_t || tc < -60 || tc > 100 || dh < -20 || dh > 20) ok = 0;
            prev_t = tc;
        }
        if (ok) vmask |= 2u;
    }
    if (amt) {
        int ok = ((amt[FPVOS_TX_AMT_FLAGS_OFF] & 0x80u) != 0u) ? 1 : 0;
        for (uint32_t a = 0u; a < 4u && ok; a++) {
            int8_t  ct = (int8_t)amt[FPVOS_TX_AMT_TEMP_BASE + 4u * 16u + a * 2u];
            uint8_t en = amt[FPVOS_TX_AMT_TEMP_BASE + 4u * 16u + a * 2u + 1u];
            if (en > 1u || ct < -30 || ct > 100) ok = 0;
        }
        if (ok) vmask |= 4u;
    }
    if (crc_out) {
        uint32_t h = 2166136261u;
        if (vmask & 1u) h = fpvos_tx_fnv1a(h, pwr,  FPVOS_TX_PWR_BLOCK_BYTES);
        if (vmask & 2u) h = fpvos_tx_fnv1a(h, rfnv, FPVOS_TX_RFNV_BYTES);
        if (vmask & 4u) h = fpvos_tx_fnv1a(h, amt,  0x2000u);
        *crc_out = h;
    }
    return vmask;
}

static inline int8_t fpvos_tx_lookup_temp_comp(const volatile uint8_t *rfnv, uint8_t band,
                                               int8_t cal_temp_c, int16_t live_temp_c,
                                               uint8_t amt_temp_en) {
    if (!rfnv || rfnv[FPVOS_TX_RFNV_TEMP_EN + band] == 0u || amt_temp_en != 1u) return 0;
    if (live_temp_c >= 150 || live_temp_c <= -150) return 0;
    int32_t dt = (int32_t)live_temp_c - (int32_t)cal_temp_c;
    const volatile uint8_t *curve = rfnv + FPVOS_TX_RFNV_TEMP_CURVE + (uint32_t)band * 46u;
    uint32_t i = 0u;
    while (i < 23u) {
        int8_t tc = (int8_t)curve[i * 2u];
        if ((int32_t)tc >= dt) break;
        i++;
    }
    if (i >= 23u) i = 22u;
    return (int8_t)curve[i * 2u + 1u];
}

/* Complete stock-faithful Band 3/4/5 TX power solver & safety clamp chain. */
static inline void fpvos_tx_pwr_solve(const struct fpvos_tx_pwr_query *q,
                                      const volatile uint8_t *pwr,
                                      const volatile uint8_t *rfnv,
                                      const volatile uint8_t *amt,
                                      uint32_t blob_valid_mask,
                                      int32_t user_cap_hdb,
                                      const struct fpvos_tx_temps *temps,
                                      struct fpvos_tx_pwr_solution *out) {
    if (!out) return;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(*out); i++) ((uint8_t *)out)[i] = 0u;
    if (!q) {
        out->reject_mask = FPVOS_TX_REJ_BAD_ANT | FPVOS_TX_REJ_BAD_FREQ;
        return;
    }

    uint32_t rej = 0u;
    if (blob_valid_mask != 0x07u || !pwr || !rfnv || !amt) rej |= FPVOS_TX_REJ_BLOBS_INVALID;

    /* 1. Antenna mapping: 5.8 GHz TX ONLY on ANT0..3 (G3: RFIC1 Ch0/Ch1, Lanes 2/3)
     *    or ANT0..1 (N3: RFIC on SPI1 Ch0/Ch1, Lanes 0/1; no Bank 2 SPDT). */
    if (q->ant_idx > FPVOS_TX_ANT_MAX) {
        out->reject_mask = rej | FPVOS_TX_REJ_BAD_ANT;
        return;
    }
    uint8_t ch = (uint8_t)(q->ant_idx & 1u);
    out->tx_lane   = (uint8_t)(FPVOS_TX_LANE_BASE + ch);
    out->fem_tx_b1 = (ch == 0u) ? 0x14u : 0xa0u;
    out->spdt_b2   = FPVOS_TX_BOARD_N3 ? 0u : ((q->ant_idx < 2u) ? 0x02u : 0x01u);

    /* 2. Frequency -> Band 3/4/5 (5470..5924 MHz). */
    uint32_t f_mhz = (q->freq_khz + 500u) / 1000u;
    uint8_t  band = 0u;
    uint32_t ch_idx = 0u, nf_base = 0u, band_nch = 0u, pwr_off = 0u, amt_off = 0u, amt_pts = 0u;
    if (f_mhz >= 5470u && f_mhz <= 5724u) {
        band = 3u; nf_base = 2284u; band_nch = 255u; ch_idx = f_mhz - 5470u;
        pwr_off = FPVOS_TX_PWR_B3_OFF; amt_off = FPVOS_TX_AMT_B3_CAL_BASE; amt_pts = 130u;
    } else if (f_mhz >= 5725u && f_mhz <= 5874u) {
        band = 4u; nf_base = 2539u; band_nch = 150u; ch_idx = f_mhz - 5725u;
        pwr_off = FPVOS_TX_PWR_B4_OFF; amt_off = FPVOS_TX_AMT_B4_CAL_BASE; amt_pts = 75u;
    } else if (f_mhz >= 5875u && f_mhz <= 5924u) {
        band = 5u; nf_base = 2689u; band_nch = 50u; ch_idx = f_mhz - 5875u;
        pwr_off = FPVOS_TX_PWR_B5_OFF; amt_off = FPVOS_TX_AMT_B5_CAL_BASE; amt_pts = 25u;
    } else {
        out->reject_mask = rej | FPVOS_TX_REJ_BAD_FREQ;
        return;
    }
    out->band = band;
    fpvos_tx_resonator_lookup(q->freq_khz, &out->res_reg45, &out->res_reg41, &out->res_b9b2_45);

    /* 3. Live SCP thermal sensors & hard cutoff. */
    if (!temps || temps->cutoff) {
        rej |= FPVOS_TX_REJ_THERMAL_TRIP;
    }
    if (temps) {
        out->live_temp_c = (ch == 0u) ? temps->pa_ch0_c : temps->pa_ch1_c;
    }
    if (rej & FPVOS_TX_REJ_BLOBS_INVALID) {
        out->reject_mask = rej;
        return;
    }

    /* 4. pwr.bin regulatory ceiling & 0x9c forbidden-channel lockout. */
    uint32_t mode = (q->pwr_mode <= 9u) ? (uint32_t)q->pwr_mode : 2u;
    int8_t reg_cap = (int8_t)pwr[pwr_off + mode * band_nch + ch_idx];
    out->pwr_bin_cap_hdb = reg_cap;
    if (reg_cap == FPVOS_TX_PWR_FORBIDDEN || reg_cap < -20) {
        rej |= FPVOS_TX_REJ_FORBIDDEN_CH;
    }

    /* 5. MIMO (-3.0 dB), thermal throttle (-6.0 dB), and user/config cap. */
    int32_t cap = (int32_t)reg_cap;
    if (q->mimo_2tx) cap -= 6;
    if (temps && temps->throttle) cap -= 12;
    int32_t ucap = user_cap_hdb; /* 0 is 0 dBm */
    if (ucap < FPVOS_TX_MIN_PWR_HDB) ucap = FPVOS_TX_MIN_PWR_HDB;
    if (ucap > FPVOS_TX_MAX_CAP_HDB) ucap = FPVOS_TX_MAX_CAP_HDB;
    if (cap > ucap) cap = ucap;

    int32_t target = (int32_t)q->req_pwr_hdb;
    if (target > cap) target = cap;
    if (target < FPVOS_TX_MIN_PWR_HDB) target = FPVOS_TX_MIN_PWR_HDB;
    out->eff_target_hdb = (int8_t)target;

    /* 6. rf_nvram.bin antenna path offset (0.25 dB -> signed / 2). */
    int8_t ant_off_q2 = (int8_t)rfnv[FPVOS_TX_RFNV_ANT_OFF + (uint32_t)band * 8u + q->ant_idx];
    out->rfnv_ant_off_q2 = ant_off_q2;
    int32_t r7 = target - ((int32_t)ant_off_q2 / 2);

    /* 7. Waveform PAPR backoff. */
    r7 -= (int32_t)q->papr_backoff_hdb;

    /* 8. Convert target power to base RFIC table index (idx = 70 - r7). */
    int32_t idx = 70 - r7;

    /* 9. amt.bin factory calibration linear interpolation + 23-pt temperature compensation. */
    if ((amt[FPVOS_TX_AMT_FLAGS_OFF] & 0x80u) == 0u) {
        rej |= FPVOS_TX_REJ_AMT_UNCAL;
    } else {
        uint32_t step = amt[FPVOS_TX_AMT_STEP_BASE + (uint32_t)band * 8u + q->ant_idx];
        if (step == 0u) step = 2u;
        uint32_t rel = (nf_base + ch_idx) - nf_base;
        uint32_t q_div = rel / step;
        uint32_t rem   = rel - q_div * step;
        uint32_t half_step = step >> 1;
        if (half_step == 0u) half_step = 1u;

        uint32_t i0 = q_div * half_step;
        uint32_t i1 = i0 + half_step;
        if (i0 >= amt_pts) i0 = amt_pts - 1u;
        if (i1 >= amt_pts) i1 = amt_pts - 1u;

        const volatile int8_t *cal_arr =
            (const volatile int8_t *)(amt + amt_off + (uint32_t)q->ant_idx * amt_pts);
        int32_t c0 = (int32_t)cal_arr[i0];
        int32_t c1 = (int32_t)cal_arr[i1];
        int32_t amt_trim = c0 + (((c1 - c0) * (int32_t)rem) / (int32_t)step);
        out->amt_trim_hdb = (int8_t)amt_trim;
        idx += amt_trim;

        int8_t  cal_t  = (int8_t)amt[FPVOS_TX_AMT_TEMP_BASE + (uint32_t)band * 16u + (uint32_t)q->ant_idx * 2u];
        uint8_t cal_en = amt[FPVOS_TX_AMT_TEMP_BASE + (uint32_t)band * 16u + (uint32_t)q->ant_idx * 2u + 1u];
        out->cal_temp_c = cal_t;
        int8_t tcomp = fpvos_tx_lookup_temp_comp(rfnv, band, cal_t, out->live_temp_c, cal_en);
        out->temp_comp_hdb = tcomp;
        idx -= (int32_t)tcomp;
    }

    /* 10. Hard RFIC gain index clamp [0..78]. */
    if (idx < 0) idx = 0;
    if (idx > (int32_t)FPVOS_TX_GAIN_IDX_MAX) idx = (int32_t)FPVOS_TX_GAIN_IDX_MAX;
    out->gain_idx = (uint8_t)idx;

    uint32_t entry = fpvos_tx_rd32(rfnv + FPVOS_TX_RFNV_GAIN_TBL + (uint32_t)band * 0x13cu + (uint32_t)idx * 4u);
    out->rfic_tx_gain   = (uint8_t)(entry & 0xffu);
    out->dig_shift      = (uint8_t)((entry >> 28) & 0x03u);
    out->txdfe_dig_gain = (uint8_t)(0x80u >> out->dig_shift);
    out->reject_mask    = rej;
}

/* Map 2-letter ISO country code (e.g. from live cp_nvram.bin +0x51 or system props) to pwr.bin block.
 * Only explicit FCC jurisdictions select block 0; everything else safely defaults to CE block 1 (+12.5 dBm). */
static inline uint32_t fpvos_tx_region_from_cc(const char *cc) {
    if (!cc || !cc[0] || !cc[1]) return FPVOS_TX_REGION_CE;
    char c0 = (cc[0] >= 'a' && cc[0] <= 'z') ? (char)(cc[0] - 32) : cc[0];
    char c1 = (cc[1] >= 'a' && cc[1] <= 'z') ? (char)(cc[1] - 32) : cc[1];
    if ((c0 == 'U' && c1 == 'S') ||
        (c0 == 'C' && c1 == 'A') ||
        (c0 == 'P' && c1 == 'R')) {
        return FPVOS_TX_REGION_FCC;
    }
    return FPVOS_TX_REGION_CE;
}

/* Sliding-window 100 ms duty-cycle guard (called on 1 kHz tick & before live TX fire). */
static inline void fpvos_tx_duty_reset(struct fpvos_tx_duty *d) {
    if (!d) return;
    for (uint32_t i = 0u; i < FPVOS_TX_DUTY_WIN_MS; i++) d->ticks[i] = 0u;
    d->sum_ticks = 0u;
    d->head = 0u;
}

static inline void fpvos_tx_duty_tick(struct fpvos_tx_duty *d) {
    if (!d) return;
    d->head = (d->head + 1u) % FPVOS_TX_DUTY_WIN_MS;
    uint32_t old = d->ticks[d->head];
    d->ticks[d->head] = 0u;
    d->sum_ticks = (d->sum_ticks >= old) ? (d->sum_ticks - old) : 0u;
}

static inline int fpvos_tx_duty_allow(const struct fpvos_tx_duty *d, uint32_t burst_ticks, uint32_t max_ticks) {
    if (!d) return 0;
    return (d->sum_ticks + burst_ticks <= max_ticks) ? 1 : 0;
}

static inline void fpvos_tx_duty_record(struct fpvos_tx_duty *d, uint32_t burst_ticks) {
    if (!d) return;
    d->ticks[d->head] += burst_ticks;
    d->sum_ticks      += burst_ticks;
}

/* Apply solved TXDFE digital gain (0x80/0x40/0x20) and optional 1-tap TX IQMC + TX DC/LO cal
 * directly into a 36-word TXDFE CFG descriptor (preserving all other descriptor fields). */
static inline void fpvos_tx_desc_apply_cal(volatile uint32_t d[36], uint8_t dig_gain,
                                           const struct fpvos_tx_cal *cal) {
    uint32_t dg = (dig_gain == 0u) ? 0x80u : ((uint32_t)dig_gain & 0x1ffu);
    uint32_t w16 = (d[16] & ~0x1ffu) | dg;
    if (cal && (cal->flags & (FPVOS_TX_CAL_IQMC_EN | FPVOS_TX_CAL_DC_EN))) {
        uint32_t iq_en = (cal->flags & FPVOS_TX_CAL_IQMC_EN) ? 1u : 0u;
        uint32_t dc_en = (cal->flags & FPVOS_TX_CAL_DC_EN) ? 1u : 0u;
        if (iq_en) w16 &= ~(1u << 12); else w16 |= (1u << 12);
        if (dc_en) w16 &= ~(1u << 9);  else w16 |= (1u << 9);
        w16 |= (1u << 11); /* keep 5-tap wideband IQMC FIR bypassed for 1-tap mode */
        uint32_t c_ph = iq_en ? ((uint32_t)(uint16_t)fpvos_tx_clamp_s12(cal->c_phase) & 0x0fffu) : 0u;
        uint32_t g_q  = (iq_en && cal->g_q) ? ((uint32_t)cal->g_q & 0x3fffu) : 0x0800u;
        uint32_t dc_i = dc_en ? ((uint32_t)(uint16_t)fpvos_tx_clamp_s12(cal->dc_i) & 0x0fffu) : 0u;
        uint32_t dc_q = dc_en ? ((uint32_t)(uint16_t)fpvos_tx_clamp_s12(cal->dc_q) & 0x0fffu) : 0u;
        d[17] = 0x98000000u;
        d[19] = 0x1fba0000u | c_ph;
        d[20] = 0x10100101u;
        d[21] = 0x202029ffu;
        d[22] = 0x8007fc00u;
        d[24] = 0x028ffc00u;
        d[25] = 0x0007fc00u;
        d[26] = ((iq_en ? 4u : 3u) << 28) | g_q;
        d[27] = dc_i | (dc_q << 16);
    }
    d[16] = w16;
}

#endif /* FPVOS_TX_PWR_H */
