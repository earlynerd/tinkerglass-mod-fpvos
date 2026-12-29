/* SPDX-License-Identifier: MIT */
/*
 * fpvos_l1c_lite.h — Standalone Sparrow2 L1C firmware mailbox ABI & pure freestanding
 * Band 4 RF/PLL/RXDFE/TXDFE/RFC helpers (shared between dsp/m7/l1c_fpvos.c,
 * dsp/m7/ap_fpvos.c, service/s2_loader.c, and host unit tests).
 *
 * No libc, no floating-point, no 64-bit division.
 */
#ifndef FPVOS_L1C_LITE_H
#define FPVOS_L1C_LITE_H

#include <stddef.h>
#include <stdint.h>

#include "fpvos_tx_pwr.h"
#include "fpvos_tx_sched.h"

/* Mailbox at L1C DTCM 0x20000000 (AP global bus address 0x71200000). */
#define FPVOS_L1C_MAGIC             0x4c314650u /* 'PF1L' */
#define FPVOS_L1C_VERSION           1u
#define FPVOS_L1C_MBOX_LOCAL        0x20000000u
#define FPVOS_L1C_MBOX_GLOBAL       0x71200000u
#define FPVOS_L1C_TX_TLM_MAGIC      0x31505854u /* 'TXP1' */
#define FPVOS_L1C_TX_TLM_LOCAL      0x20000100u
#define FPVOS_L1C_TX_TLM_GLOBAL     0x71200100u
#define FPVOS_L1C_HOP_GLOBAL        0x71200180u
#define FPVOS_L1C_TEMP_MAGIC        0x31504d54u /* 'TMP1' */
#define FPVOS_L1C_TEMP_LOCAL        0x200001c0u
#define FPVOS_L1C_TEMP_GLOBAL       0x712001c0u

/* Band 4 (5.8 GHz) LO bounds (5470..5970 MHz, covering all Band-4 fpvOS channels). */
#define FPVOS_L1C_BAND4_NF_MIN      0x08ecu     /* 5470.5 MHz (nf = freq_mhz - 3186) */
#define FPVOS_L1C_BAND4_NF_MAX      0x0adfu     /* 5969.5 MHz */
#define FPVOS_L1C_BAND4_LO_MIN_KHZ  5469500u
#define FPVOS_L1C_BAND4_LO_MAX_KHZ  5970500u
#define FPVOS_L1C_ADC_CLK_HZ        247000000u
#define FPVOS_L1C_PLL_FRAC_ONE      (1u << 21)
#define FPVOS_L1C_PLL_INT_MAX       0x3ffu
#define FPVOS_L1C_LPF_MULT_33M      0x00014000u
#define FPVOS_L1C_LPF_MULT_20M      0x0002127fu
#define FPVOS_L1C_LPF_MULT_40M      0x000107f1u /* stock's 40 MHz setting, about +-20 MHz */
#define FPVOS_L1C_LPF_ADC_OPEN      0x80000000u /* with a mult: bypass the ADC's own filter, as stock does from 20 MHz up */
#define FPVOS_L1C_GAIN_STEPS        44u
#define FPVOS_L1C_GAIN_DB_MAX       45
#define FPVOS_L1C_GAIN_DB_MIN       (-41)
#define FPVOS_L1C_MAX_BURST_TICKS   245760u     /* 2.000 ms @ 122.88 MHz hard bench cap */

/* Configurable RXDFE sample rates on 247 MHz ADC clock. */
enum fpvos_l1c_rate {
    FPVOS_L1C_RATE_15M36 = 0, /* 15.36 MS/s (/16 path: 14 syms, 122,880 B/ms, 6 blks) */
    FPVOS_L1C_RATE_11M2  = 1, /* 11.20 MS/s (/16 path: 10 syms,  89,600 B/ms, 8 blks, 5 MHz fpvOS) */
    FPVOS_L1C_RATE_22M4  = 2, /* 22.40 MS/s (/8  path: 10 syms, 179,200 B/ms, 4 blks, 10 MHz fpvOS) */
    FPVOS_L1C_RATE_27M0  = 3, /* 27.00 MS/s (/8  path: wideband capture) */
    FPVOS_L1C_RATE_17M0  = 4, /* 17.00 MS/s (/8  path: narrowband capture) */
    FPVOS_L1C_RATE_44M8  = 5, /* 44.80 MS/s (/4  path: 20 syms, 358,400 B/ms, 2 blks, 40 MHz fpvOS) */
};

/* Verified Q29 RXDFE fractional resampler steps (247 MHz ADC clock). */
#define FPVOS_L1C_RESAMP_15M36      0x20295555u /* 247/16 / 15.36 * 2^29 */
#define FPVOS_L1C_RESAMP_11M2       0x2c1b6db6u /* 247/16 / 11.20 * 2^29 */
#define FPVOS_L1C_RESAMP_22M4       0x2c1b6db6u /* 247/8  / 22.40 * 2^29 */
#define FPVOS_L1C_RESAMP_44M8       0x2c1b6db6u /* 247/4  / 44.80 * 2^29 */
#define FPVOS_L1C_RESAMP_27M0       0x2497b425u /* 247/8  / 27.00 * 2^29 */
#define FPVOS_L1C_RESAMP_17M0       0x3a1e1e1eu /* 247/8  / 17.00 * 2^29 */

enum fpvos_l1c_cmd {
    FPVOS_L1C_CMD_QUERY          = 1, /* args: 0, 0, 0 */
    FPVOS_L1C_CMD_MEASURE_RC     = 2, /* a0: port (0, 1, or 2=both), a1: ref_trim, a2: 0 */
    FPVOS_L1C_CMD_SET_TRIM       = 3, /* a0: packed 4x int8 RX gain trims, a1: ref_trim, a2: 0 */
    FPVOS_L1C_CMD_TUNE           = 4, /* a0: center_khz OR Band-4 nf (<0x10000), a1: ant_mask|(rate<<8)|flags, a2: gain_db */
    FPVOS_L1C_CMD_SET_RATE       = 5, /* a0: rate_mode, a1: ant_mask|flags (0=keep), a2: custom_resamp_step (0=default) */
    FPVOS_L1C_CMD_SET_GAIN_DB    = 6, /* a0: ant_mask, a1: lo16=a0_db|hi16=a1_db, a2: lo16=a2_db|hi16=a3_db */
    FPVOS_L1C_CMD_SET_GAIN_STEPS = 7, /* a0: ant_mask, a1: packed 4x uint8 LUT step (0..43), a2: 0 */
    FPVOS_L1C_CMD_SET_NCO        = 8, /* a0: Q0.32 nco_step, a1: 0, a2: 0 */
    FPVOS_L1C_CMD_CAL_DCOC       = 9, /* a0: ant_mask (0=active), a1: mode (0=cal, 1=reset), a2: 0 */
    FPVOS_L1C_CMD_STOP           = 10,/* args: 0, 0, 0 */
    FPVOS_L1C_CMD_SET_LPF        = 11,/* bench: a0: RX LPF mult (FPVOS_L1C_LPF_MULT_*), until the next change of rate */
    FPVOS_L1C_CMD_TX_PWR_INIT    = 12,/* a0: region_id (0=FCC,1=CE), a1: user_cap_hdb (0 = 0 dBm), a2: 0 */
    FPVOS_L1C_CMD_TX_PWR_SET     = 13,/* a0: freq_khz (0=cur), a1: packed query, a2: 0=apply | 1=dry-run solve */
    FPVOS_L1C_CMD_TX_CAL_SET     = 14,/* a0: lane|(flags<<8)|(rx_dcoc_byp<<16), a1: c_phase|(g_q<<16), a2: dc_i|(dc_q<<16) */
    FPVOS_L1C_CMD_TX_LOOPBACK    = 15,/* zero-emission PA-OFF internal RFIC1 TX->RX loopback burst (0x5200c814==0) */
};

enum fpvos_l1c_state {
    FPVOS_L1C_STATE_IDLE    = 0,
    FPVOS_L1C_STATE_RUNNING = 1,
    FPVOS_L1C_STATE_FAULT   = 2,
};

enum fpvos_l1c_status {
    FPVOS_L1C_OK             = 0,
    FPVOS_L1C_BAD_CMD        = 1,
    FPVOS_L1C_BAD_ARG        = 2,
    FPVOS_L1C_NOT_RUNNING    = 3,
    FPVOS_L1C_TIMEOUT        = 4,
    FPVOS_L1C_CLK_UNLOCKED   = 5,
    FPVOS_L1C_TX_REJECTED    = 6,
};

/* Sentinel for CMD_TUNE a2: keep existing gain (or default +45 dB if first tune). */
#define FPVOS_L1C_GAIN_KEEP  0x7fffffff
/* The same, and whoever sets the gain goes on doing so: for a link that changes its channel. */
#define FPVOS_L1C_GAIN_STAY  0x7ffffffe
/* Optional bit in CMD_TUNE / CMD_SET_RATE a1: request Door 2 planar 16-bit 4-ant DMA. */
#define FPVOS_L1C_FLAG_DOOR2 (1u << 16)

struct fpvos_l1c_mbox {
    uint32_t magic;            /* +0x00: FPVOS_L1C_MAGIC ('PF1L') */
    uint32_t version;          /* +0x04: FPVOS_L1C_VERSION (1) */
    uint32_t heartbeat;        /* +0x08: incremented continuously by L1C main loop */
    uint32_t state;            /* +0x0c: enum fpvos_l1c_state */
    uint32_t req_seq;          /* +0x10: AP writes nonzero after req_op/req_args */
    uint32_t req_op;           /* +0x14: enum fpvos_l1c_cmd */
    uint32_t req_args[3];      /* +0x18..+0x23 */
    uint32_t rsp_seq;          /* +0x24: L1C publishes last after rsp_status */
    uint32_t rsp_status;       /* +0x28: enum fpvos_l1c_status */
    uint32_t afe_locked;       /* +0x2c: 1 if 247 MHz AFE PLL locked */
    uint32_t cur_nf;           /* +0x30: Band-4 nf (freq_mhz - 3186) | (bw << 16) */
    uint32_t center_khz;       /* +0x34: tuned LO frequency in kHz */
    uint32_t ant_mask;         /* +0x38: active RX antenna mask (bits 0..3) */
    uint32_t rate_mode;        /* +0x3c: enum fpvos_l1c_rate */
    uint32_t resampler_step;   /* +0x40: active RXDFE d[32] Q29 step */
    uint32_t nco_step;         /* +0x44: active RXDFE d[29] Q0.32 step */
    uint32_t rc_port[2];       /* +0x48..+0x4f: per-port RC cal (port0=RFIC0, port1=RFIC1) */
    uint32_t rc_valid_mask;    /* +0x50: bit0=RFIC0, bit1=RFIC1 */
    int32_t  ref_trim;         /* +0x54: PLL crystal reference trim */
    int8_t   rx_trim[4];       /* +0x58: per-antenna Band-4 amt.bin LUT step trims */
    uint8_t  gain_idx[4];      /* +0x5c: per-antenna active LUT step (0..43) */
    uint8_t  gain_byte[4];     /* +0x60: per-antenna active RFIC gain reg byte */
    uint32_t rf_reg_check[2];  /* +0x64..+0x6b: PLL readback {r02,r07,r06,r05} per port */
    uint32_t txdfe2_id;        /* +0x6c: TXDFE2 (0x52087000) ID register readback */
    uint32_t dma_cursor;       /* +0x70: latest DUMP_DMA +0x5c write cursor */
    uint32_t rxdfe_done[4];    /* +0x74..+0x83: completed RXDFE descriptor counts */
    uint32_t tx_fires;         /* +0x84: standalone timed TX bursts executed */
    uint32_t tx_done;          /* +0x88: TX bursts cleanly completed & AFE_TX2 powered down */
    uint32_t tx_wd_trips;      /* +0x8c: 200 ms heartbeat watchdog shutdowns */
    uint32_t tx_rejects;       /* +0x90: TX requests rejected by safety gate */
    uint32_t fault_cfsr;       /* +0x94: Cortex-M7 CFSR on HardFault */
    uint32_t fault_hfsr;       /* +0x98: Cortex-M7 HFSR on HardFault */
    uint32_t dcoc_valid_mask;  /* +0x9c: bit a = antenna a analog DCOC calibrated */
    uint32_t dcoc_before_rms;  /* +0xa0: pre-cal packed 4x uint8 |DC_I|+|DC_Q| */
    uint32_t dcoc_after_rms;   /* +0xa4: post-cal packed 4x uint8 |DC_I|+|DC_Q| */
    uint32_t ring_base;        /* +0xa8: active IQ_RING_BASE (default 0x732f0000) */
    uint32_t ring_len;         /* +0xac: active IQ ring bytes */
    uint32_t rx_power[4];      /* +0xb0..+0xbf: mean 12-bit I^2+Q^2 from IQ_RING (0 during TX ms) */
    uint32_t door2_en;         /* +0xc0: 1 when Door 2 (0x52110000) 4-ant planar 16-bit DMA is active */
    uint32_t door2_lane_stride;/* +0xc4: planar byte stride between adjacent antenna rings (179200 B) */
    uint32_t door2_ring_words; /* +0xc8: planar 32-bit complex samples per antenna ring (44800) */
    uint32_t hw_power[4];      /* +0xcc..+0xdb: live 24-bit RXDFE_LANE+0x40 MMIO power readbacks */
    uint32_t hw_clip[4];       /* +0xdc..+0xeb: latest RXDFE stat[11] clip flag[31] + sat count[15:0] */
    uint32_t door2_wr0;        /* +0xec: DOOR2_WR_CNT baseline latched at arm (0x521100e4 is free-running) */
    uint32_t lpf_check[2];     /* +0xf0..+0xf7: per port, RX LPF code written | read back from banks 5, 6 << 8, 16 | the ADC's filter bypassed << 24 */
    uint32_t fem_lna_mask;     /* +0xf8: bits[3:0] external FEM LNA ON mask (0=bypassed), bits[15:8] live Bank 1 RX byte */
};

_Static_assert(offsetof(struct fpvos_l1c_mbox, req_seq)  == 0x10u, "req_seq offset");
_Static_assert(offsetof(struct fpvos_l1c_mbox, rsp_seq)  == 0x24u, "rsp_seq offset");
_Static_assert(offsetof(struct fpvos_l1c_mbox, cur_nf)   == 0x30u, "cur_nf offset");
_Static_assert(offsetof(struct fpvos_l1c_mbox, rx_power) == 0xb0u, "rx_power offset");
_Static_assert(offsetof(struct fpvos_l1c_mbox, door2_en) == 0xc0u, "door2_en offset");
_Static_assert(sizeof(struct fpvos_l1c_mbox) <= 0x100u, "mailbox fits 256 B DTCM header");

/* Extended TX power solver, live SCP thermal, calibration, and duty-cycle telemetry
 * published at L1C DTCM 0x20000100 (AP global 0x71200100). */
struct fpvos_l1c_tx_tlm {
    uint32_t magic;         /* +0x00: FPVOS_L1C_TX_TLM_MAGIC ('TXP1') */
    uint32_t valid_mask;    /* +0x04: bit0=pwr.bin, bit1=rf_nvram.bin, bit2=amt.bin (0x7=all valid) */
    uint32_t blob_crc;      /* +0x08: FNV-1a over validated calibration blobs */
    uint32_t region_id;     /* +0x0c: active pwr.bin region block (0=FCC, 1=CE, ...) */
    int32_t  user_cap_hdb;  /* +0x10: configured power cap in 0.5 dB steps */
    uint32_t reject_mask;   /* +0x14: latest fpvos_tx_pwr_solution.reject_mask (0=SAFE) */
    uint32_t solved_word0;  /* +0x18: idx | (rfic_gain<<8) | (dig_gain<<16) | (res45<<24) | (res41<<29) */
    uint32_t solved_word1;  /* +0x1c: reg_cap | (eff_tgt<<8) | (amt_trim<<16) | (tcomp<<24) */
    uint32_t solved_word2;  /* +0x20: ant_off_q2 | (cal_temp<<8) | (spdt_b2<<16) | (fem_tx_b1<<24) */
    uint32_t temps_word;    /* +0x24: pa0_c[7:0] | (pa1_c[7:0]<<8) | (die_d10[15:0]<<16) */
    uint32_t temp_flags;    /* +0x28: valid | (throttle<<1) | (cutoff<<2) | (duty_rejects<<8) */
    uint32_t cal_flags;     /* +0x2c: FPVOS_TX_CAL_* active on TX lane */
    uint32_t cal_iqmc;      /* +0x30: (c_phase & 0xffff) | ((g_q & 0xffff) << 16) */
    uint32_t cal_dc;        /* +0x34: (dc_i & 0xffff) | ((dc_q & 0xffff) << 16) */
    uint32_t duty_ticks;    /* +0x38: current 100 ms sliding-window TX ticks */
    uint32_t tx_lpf_cap;    /* +0x3c: RFIC1 TX analog LPF cap written | (lb_fem_b1 << 16) */
};

_Static_assert(sizeof(struct fpvos_l1c_tx_tlm) == 64u, "tx_tlm size");

/* Another channel at a given time, on a running link: the AP says so up to 16 bursts ahead, while the mailbox above goes on being used.
 * The L1C sends no reply that would still be on the air then. `at`: linear ticks (fpvos_tx_sched.h), one that has passed: now. The AP
 * writes `seq` last, and can correct a hop that is still to come with another one. */
struct fpvos_l1c_hop {
    uint32_t seq;           /* +0x00 */
    uint32_t nf;            /* +0x04: MHz - 3186 */
    uint32_t at;            /* +0x08 */
    uint32_t done;          /* +0x0c: the L1C: the last seq that was carried out, */
    uint32_t status;        /* +0x10: enum fpvos_l1c_status, */
    uint32_t took;          /* +0x14: ticks it took, */
    uint32_t late;          /* +0x18: and how long after `at` it began */
    uint32_t skipped;       /* +0x1c: replies left out for it */
};
/* AP -> L1C lock-free live thermal mailbox at L1C DTCM 0x200001c0 (AP global 0x712001c0).
 * AP polls Sparrow2 SARADC at 20 Hz, updates each sensor's conversion counter ONLY when a
 * hardware conversion completes, executes DSB, and publishes magic. L1C verifies magic,
 * per-sensor advancing counters (1 s freshness watchdog), and plausible bounds. */
struct fpvos_l1c_temp {
    uint32_t magic;         /* +0x00: FPVOS_L1C_TEMP_MAGIC ('TMP1') */
    uint32_t pa0_seq;       /* +0x04: PA0 conversion counter (bumped only on HW EOC) */
    uint32_t pa1_seq;       /* +0x08: PA1 conversion counter (bumped only on HW EOC) */
    uint32_t die_seq;       /* +0x0c: SoC TSEN conversion counter */
    int32_t  pa_ch0_c;      /* +0x10: PA0 thermistor (deg C, or fault sentinel) */
    int32_t  pa_ch1_c;      /* +0x14: PA1 thermistor (deg C, or fault sentinel) */
    int32_t  soc_die_d10;   /* +0x18: averaged 5x SoC TSEN (0.1 deg C) */
    uint32_t saradc_stat;   /* +0x1c: +0x50[15:0] | (+0x44[11:0]<<16) | (way<<28) */
    uint16_t adc_raw[12];   /* +0x20..+0x37: live raw 10-bit external SARADC ch 0..11 */
    uint16_t tsen_raw[4];   /* +0x38..+0x3f: live raw 10-bit TSEN ch 12..15 */
};
_Static_assert(sizeof(struct fpvos_l1c_temp) == 64u, "l1c_temp size");

/* Whether a reply that is `burst` ticks long would still be on the air at `at` */
static inline int fpvos_l1c_hop_cuts(uint32_t at, uint32_t tx, uint32_t burst) {
    return fpvos_sched_sub(at, (tx + burst) % FPVOS_SCHED_WRAP) >= FPVOS_SCHED_WRAP / 2u;
}

/* ---- Pure freestanding Band 4 PLL, RF table, gain, RXDFE, and TX safety helpers ---- */

/* Convert Band-4 LO frequency (kHz) + reference trim into RFIC divider, 21-bit fraction,
 * and the 4 bank-0 PLL SPI words (regs 0x07..0x04). Returns 0 on success, -1 on range error. */
static inline int fpvos_l1c_band4_pll(uint32_t lo_khz, int32_t ref_trim,
                                      uint32_t *out_div, uint32_t *out_frac,
                                      uint32_t out_words[4]) {
    if (lo_khz < FPVOS_L1C_BAND4_LO_MIN_KHZ || lo_khz > FPVOS_L1C_BAND4_LO_MAX_KHZ ||
        ref_trim < -10000000 || ref_trim > 10000000) {
        return -1;
    }
    uint64_t lo_scaled = (uint64_t)(lo_khz - 10000u) * 0x0142a386u;
    uint32_t divider = (uint32_t)(lo_scaled >> 40) - 64u;
    uint32_t ref = (uint32_t)(10000000 + (int64_t)ref_trim);
    uint32_t frac = (uint32_t)((lo_scaled & ((UINT64_C(1) << 40) - 1u)) >> 19)
                  + (uint32_t)(((uint64_t)ref * 0x5298u) >> 19);
    uint32_t carry = (frac == 0u) ? 0u : ((frac - 1u) >> 21);
    divider += carry;
    frac = (frac - carry * FPVOS_L1C_PLL_FRAC_ONE) | 1u;
    if (divider > FPVOS_L1C_PLL_INT_MAX) return -1;
    if (out_div)  *out_div  = divider;
    if (out_frac) *out_frac = frac;
    if (out_words) {
        out_words[0] = 0x0700u | (divider & 0xffu);
        out_words[1] = 0x0600u | ((divider >> 8) & 3u) | (((frac >> 16) & 0x3fu) << 2);
        out_words[2] = 0x0500u | ((frac >> 8) & 0xffu);
        out_words[3] = 0x0400u | (frac & 0xffu);
    }
    return 0;
}

/* Band-4 VCO coarse-cap register Bank 1 reg 0x46 across 5.47..5.97 GHz. */
static inline uint8_t fpvos_l1c_band4_b1_46(uint32_t nf) {
    uint8_t v = 0x00u;
    if      (nf < 0x07c0u) v = 0x13u;
    else if (nf < 0x07f2u) v = 0x12u;
    else if (nf < 0x0856u) v = 0x11u;
    else if (nf < 0x0888u) v = 0x10u;
    else if (nf < 0x08bau) v = 0x0fu;
    else if (nf < 0x08ecu) v = 0x0eu;
    else if (nf < 0x091eu) v = 0x0bu;
    else if (nf < 0x0950u) v = 0x0au;
    else if (nf < 0x0982u) v = 0x09u;
    else if (nf < 0x09b4u) v = 0x08u;
    else if (nf < 0x09e6u) v = 0x06u;
    else if (nf < 0x0a4au) v = 0x05u;
    else if (nf < 0x0a7cu) v = 0x04u;
    else if (nf < 0x0ab3u) v = 0x02u;
    return (uint8_t)(0x80u | v);
}

struct fpvos_band4_rf_cal {
    uint16_t nf;
    uint8_t  b1_40;
    uint8_t  rxfe_t0;
    uint8_t  rxfe_t12;
    uint8_t  lna_5g;
};

static inline struct fpvos_band4_rf_cal fpvos_l1c_band4_rf_lookup(uint32_t nf) {
    static const struct fpvos_band4_rf_cal k_tbl[26] = {
        { 0x08e4u, 0x0eu, 8u, 0x73u, 0x10u },
        { 0x08ecu, 0x0eu, 8u, 0x62u, 0x10u },
        { 0x08ecu, 0x0du, 7u, 0x62u, 0x0fu },
        { 0x08ecu, 0x0du, 7u, 0x61u, 0x0fu },
        { 0x08ecu, 0x0du, 6u, 0x51u, 0x0eu },
        { 0x08ecu, 0x0cu, 6u, 0x50u, 0x0eu },
        { 0x08fdu, 0x0cu, 5u, 0x40u, 0x0du },
        { 0x0915u, 0x0bu, 5u, 0x40u, 0x0du },
        { 0x092du, 0x0bu, 4u, 0x40u, 0x0cu },
        { 0x0946u, 0x0au, 4u, 0x30u, 0x0cu },
        { 0x095eu, 0x0au, 3u, 0x30u, 0x0bu },
        { 0x0976u, 0x0au, 3u, 0x30u, 0x0bu },
        { 0x098eu, 0x09u, 2u, 0x20u, 0x0au },
        { 0x09a6u, 0x09u, 2u, 0x20u, 0x09u },
        { 0x09beu, 0x08u, 1u, 0x10u, 0x09u },
        { 0x09d7u, 0x08u, 1u, 0x10u, 0x08u },
        { 0x09efu, 0x08u, 0u, 0x10u, 0x08u },
        { 0x0a07u, 0x07u, 0u, 0x00u, 0x07u },
        { 0x0a18u, 0x07u, 0u, 0x00u, 0x07u },
        { 0x0a3au, 0x06u, 0u, 0x00u, 0x06u },
        { 0x0a50u, 0x06u, 0u, 0x00u, 0x06u },
        { 0x0a68u, 0x06u, 0u, 0x00u, 0x05u },
        { 0x0a80u, 0x05u, 0u, 0x00u, 0x05u },
        { 0x0a98u, 0x05u, 0u, 0x00u, 0x04u },
        { 0x0ab1u, 0x04u, 0u, 0x00u, 0x04u },
        { 0x0ac9u, 0x04u, 0u, 0x00u, 0x03u },
    };
    size_t i = 0u;
    while (i < 26u && (uint32_t)k_tbl[i].nf < nf) i++;
    if (i > 0u) i--;
    return k_tbl[i];
}

/* Silicon-verified 44-entry 2.0 dB/step Band 4 RFIC RX gain LUT (step 0 = +45 dB .. 43 = -41 dB). */
static inline uint8_t fpvos_l1c_gain_lut_byte(uint32_t step) {
    static const uint8_t k_lut[FPVOS_L1C_GAIN_STEPS] = {
        0x16u, 0x15u, 0x14u, 0x13u, 0x12u, 0x11u, 0x10u, 0x0fu,
        0x0eu, 0x0du, 0x0cu, 0x0bu, 0x0au, 0x09u, 0x08u, 0x07u, 0x06u,
        0x28u, 0x27u, 0x26u,
        0x48u, 0x47u, 0x46u, 0x45u, 0x44u, 0x43u,
        0x6bu, 0x6au, 0x69u, 0x68u, 0x67u, 0x66u,
        0x8bu, 0x8au, 0x89u, 0x88u, 0x87u, 0x86u,
        0x85u, 0x84u, 0x83u, 0x82u, 0x81u, 0x80u,
    };
    if (step >= FPVOS_L1C_GAIN_STEPS) step = FPVOS_L1C_GAIN_STEPS - 1u;
    return k_lut[step];
}

/* Stock Goggles 3 Band 4 external 5.8 GHz FEM LNA bypass thresholds & Bank 1 RX GPIO map
 * (stock l1c_bllk.bin / l1c_l1c2.bin @ 0x730359a4..0x73035a7c):
 *   - Bypass external LNA at virtual step >= 23 (<= -1 dB total gain), re-enable at step <= 18
 *     (>= +9 dB total gain, 10 dB hysteresis), compensating RFIC LUT by -9 steps (+18 dB).
 *   - Bank 1 (0x5200c814) RX LNA ON:     ANT0=0x01, ANT1=0x02, ANT2=0x08, ANT3=0x40 (all ON = 0x4b)
 *   - Bank 1 (0x5200c814) RX LNA BYPASS: ANT0=0x00, ANT1=0x00, ANT2=0x18, ANT3=0xc0 (all BYP = 0xd8) */
#define FPVOS_L1C_FEM_BYP_ENTER_STEP 23u /* <= -1 dB -> bypass external FEM LNA */
#define FPVOS_L1C_FEM_BYP_EXIT_STEP  18u /* >= +9 dB -> re-enable external FEM LNA */
#define FPVOS_L1C_FEM_BYP_COMP_STEPS 9   /* +18 dB RFIC LUT compensation when LNA bypassed */

static inline uint8_t fpvos_l1c_fem_lna_step(uint8_t cur_lna_on, uint32_t vstep) {
    if (cur_lna_on) return (vstep >= FPVOS_L1C_FEM_BYP_ENTER_STEP) ? 0u : 1u;
    return (vstep <= FPVOS_L1C_FEM_BYP_EXIT_STEP) ? 1u : 0u;
}

static inline uint8_t fpvos_l1c_fem_b1_rx(uint32_t ant_mask, uint32_t lna_on_mask) {
    uint8_t b1 = 0u;
    if (ant_mask & 1u) b1 |= (lna_on_mask & 1u) ? 0x01u : 0x00u;
    if (ant_mask & 2u) b1 |= (lna_on_mask & 2u) ? 0x02u : 0x00u;
    if (ant_mask & 4u) b1 |= (lna_on_mask & 4u) ? 0x08u : 0x18u;
    if (ant_mask & 8u) b1 |= (lna_on_mask & 8u) ? 0x40u : 0xc0u;
    return b1;
}

/* Map virtual gain step [0..43] + per-antenna amt.bin flatness trim + FEM LNA state -> RFIC LUT idx [0..43]. */
static inline uint8_t fpvos_l1c_vstep_to_lut(uint32_t vstep, int32_t trim_steps, uint8_t lna_on) {
    if (vstep >= FPVOS_L1C_GAIN_STEPS) vstep = FPVOS_L1C_GAIN_STEPS - 1u;
    int32_t idx = (int32_t)vstep + trim_steps - (lna_on ? 0 : FPVOS_L1C_FEM_BYP_COMP_STEPS);
    if (idx < 0) idx = 0;
    if (idx >= (int32_t)FPVOS_L1C_GAIN_STEPS) idx = (int32_t)FPVOS_L1C_GAIN_STEPS - 1;
    return (uint8_t)idx;
}

/* Patch non-PA Bank 1 (opcode 0x29) words in a cold-switching RFC TX descriptor copy so every TX burst
 * drops/restores into the live per-antenna FEM LNA bypass state (`fem_b1_rx`) instead of static 0x4b.
 * Leaves any FEM PA-ON word (f0==5 or f1==5) untouched. */
static inline void fpvos_l1c_rfc_patch_fem_rx(uint32_t *desc, uint32_t n, uint8_t fem_b1_rx) {
    if (!desc || !fem_b1_rx) return;
    uint8_t fem1_off = (uint8_t)(fem_b1_rx & ~0x1cu);
    for (uint32_t i = 0u; i < n; i++) {
        uint32_t w = desc[i];
        if ((w >> 24) != 0x29u) continue;
        uint32_t val = (w >> 16) & 0xffu;
        uint32_t f0 = (val >> 2) & 0x07u;
        uint32_t f1 = (val >> 5) & 0x07u;
        if (f0 == 5u || f1 == 5u) {
            /* Keep FEM#0 TX (0x14) and ANT0/1/3 live bypass bits while PA is on */
            uint8_t tx_v = (f0 == 5u) ? (uint8_t)((fem_b1_rx & ~0x1cu) | 0x14u)
                                      : (uint8_t)((fem_b1_rx & ~0xe0u) | 0xa0u);
            desc[i] = (w & 0xff00ffffu) | ((uint32_t)tx_v << 16);
        } else if (f0 == 0u && (val & 0xe3u) != 0u) {
            /* Cold-switch intermediate word (FEM#0 off, other chains stay in live RX/bypass state) */
            desc[i] = (w & 0xff00ffffu) | ((uint32_t)fem1_off << 16);
        } else if (val != 0u) {
            /* Post-TX RX restore word */
            desc[i] = (w & 0xff00ffffu) | ((uint32_t)fem_b1_rx << 16);
        }
    }
}

static inline uint8_t fpvos_l1c_gain_db_to_step(int32_t gain_db, int32_t trim_steps) {
    if (gain_db < FPVOS_L1C_GAIN_DB_MIN) gain_db = FPVOS_L1C_GAIN_DB_MIN;
    if (gain_db > FPVOS_L1C_GAIN_DB_MAX) gain_db = FPVOS_L1C_GAIN_DB_MAX;
    int32_t idx = (FPVOS_L1C_GAIN_DB_MAX - gain_db) / 2 + trim_steps;
    if (idx < 0) idx = 0;
    if (idx >= (int32_t)FPVOS_L1C_GAIN_STEPS) idx = (int32_t)FPVOS_L1C_GAIN_STEPS - 1;
    return (uint8_t)idx;
}

/* Compute RFIC analog RX LPF capacitor code from RC cal code (clamped safely to [48..255]). */
static inline uint32_t fpvos_l1c_lpf_cap(uint32_t rc_code, uint32_t mult) {
    mult &= ~FPVOS_L1C_LPF_ADC_OPEN;
    int32_t c = (int32_t)((mult * (rc_code + 34u)) >> 15) - 9;
    if (c < 48)  c = 48;
    if (c > 255) c = 255;
    return (uint32_t)c;
}

/* Parse factory Band-4 per-antenna flatness trims from stripped amt.bin payload (loaded at 0x73005000).
 * Each bin holds a pair of bytes: LNA on, then LNA bypassed (used by N3).
 * Returns 1 if payload looks valid, 0 if blank/unloaded (trims set to 0). */
static inline int fpvos_l1c_parse_amt_trims_lna(const volatile uint8_t *amt_payload, uint32_t freq_mhz,
                                                int bypassed, int8_t trim_out[4]) {
    for (unsigned a = 0u; a < 4u; a++) trim_out[a] = 0;
    if (!amt_payload) return 0;
    uint32_t nonzero = 0u;
    for (unsigned i = 0u; i < 4u; i++) nonzero |= amt_payload[0x7cu + i];
    if (nonzero == 0u) return 0;
    int32_t df = (int32_t)freq_mhz - 5725;
    if (df < 0) df = 0;
    const uint32_t off = bypassed ? 1u : 0u;
    for (unsigned a = 0u; a < 4u; a++) {
        uint8_t step = amt_payload[0x7cu + a];
        if (step == 0u) step = 20u;
        int32_t idx = (step == 10u) ? (df / 10) : ((df / (int32_t)step) * ((int32_t)step / 10) + 1);
        if (idx < 0)  idx = 0;
        if (idx > 14) idx = 14;
        int8_t t = (int8_t)amt_payload[0x608u + a * 30u + (uint32_t)idx * 2u + off];
        if (t < -12) t = -12;
        if (t >  12) t =  12;
        trim_out[a] = t;
    }
    return 1;
}

static inline int fpvos_l1c_parse_amt_trims(const volatile uint8_t *amt_payload, uint32_t freq_mhz,
                                            int8_t trim_out[4]) {
    return fpvos_l1c_parse_amt_trims_lna(amt_payload, freq_mhz, 0, trim_out);
}

struct fpvos_l1c_rxdfe_cfg {
    uint32_t d0;
    uint32_t d1;
    uint32_t d6;
    uint32_t d7;
    uint32_t d32;
    uint32_t d35;
    uint32_t block_bytes; /* bytes per 1 ms subframe in 8 B/sample IQ_RING */
    uint32_t ring_blocks; /* blocks fitting in IQ_RING_BASE (<= 737,280 B) */
    uint32_t lpf_mult;    /* RFIC analog RX LPF mult (20 MHz vs 33 MHz wideband) */
};

/* Compute RXDFE descriptor words for a supported rate mode. Returns 0 on success, -1 if invalid.
 * Hardware RXDFE DCOC stays ON (d6 bit 22 = 0) and ChFIR is bypassed (d6 bit 3 = 1) across all modes.
 * d6[12:6] selects HBF decimation: 0x1f00 = /16 (15.4375 MHz), 0x1f80 = /8 (30.875 MHz), 0x1fc0 = /4 (61.75 MHz). */
static inline int fpvos_l1c_rate_params(uint32_t rate_mode, struct fpvos_l1c_rxdfe_cfg *out) {
    if (!out) return -1;
    switch (rate_mode) {
    case FPVOS_L1C_RATE_15M36:
        out->d0          = (80u << 17) | (6u << 13) | 72u; /* 0x00a0c048: 14 syms of 1024+72/80 = 15,360 */
        out->d1          = 0x100e0000u;
        out->d6          = 0x2ab79f09u; /* /16 HBF (0x1f00), ChFIR bypass, IQMC bypass, HW DCOC ON */
        out->d7          = 0xc146900cu; /* bits[31:29] = 6 (1024-sample /16 raw IQ mode) */
        out->d32         = FPVOS_L1C_RESAMP_15M36;
        out->d35         = 0x00000007u; /* 64 * 15.36 / 122.88 - 1 */
        out->block_bytes = 122880u;
        out->ring_blocks = 6u;
        out->lpf_mult    = FPVOS_L1C_LPF_MULT_20M;
        return 0;
    case FPVOS_L1C_RATE_11M2:
        out->d0          = (96u << 17) | (6u << 13) | 96u; /* 0x00c0c060: 10 syms of 1024+96 = 11,200 */
        out->d1          = 0x100a0000u;
        out->d6          = 0x2ab79f09u; /* /16 HBF (0x1f00), ChFIR bypass, IQMC bypass, HW DCOC ON */
        out->d7          = 0xc146900cu; /* bits[31:29] = 6 (1024-sample /16 raw IQ mode) */
        out->d32         = FPVOS_L1C_RESAMP_11M2;
        out->d35         = 0x00000007u;
        out->block_bytes = 89600u;
        out->ring_blocks = 8u;
        out->lpf_mult    = FPVOS_L1C_LPF_MULT_20M;
        return 0;
    case FPVOS_L1C_RATE_22M4:
        out->d0          = (192u << 17) | (7u << 13) | 192u; /* 0x0180e0c0: 10 syms of 2048+192 = 22,400 */
        out->d1          = 0x100a0000u;
        out->d6          = 0x2ab79f89u; /* /8 HBF (0x1f80), ChFIR bypass, IQMC bypass, HW DCOC ON */
        out->d7          = 0xe146900cu; /* bits[31:29] = 7 (2048-sample /8 wideband raw IQ) */
        out->d32         = FPVOS_L1C_RESAMP_22M4;
        out->d35         = 0x0000000fu; /* 64 * 30.72 / 122.88 - 1 */
        out->block_bytes = 179200u;
        out->ring_blocks = 4u;
        out->lpf_mult    = FPVOS_L1C_LPF_MULT_33M | FPVOS_L1C_LPF_ADC_OPEN;
        return 0;
    case FPVOS_L1C_RATE_44M8:
        out->d0          = (192u << 17) | (7u << 13) | 192u; /* 0x0180e0c0: 20 syms of 2048+192 = 44,800 */
        out->d1          = 0x10140000u;
        out->d6          = 0x2ab79fc9u; /* /4 HBF (0x1fc0), ChFIR bypass, IQMC bypass, HW DCOC ON */
        out->d7          = 0xe146900cu;
        out->d32         = FPVOS_L1C_RESAMP_44M8;
        out->d35         = 0x0000001fu; /* 64 * 61.44 / 122.88 - 1 */
        out->block_bytes = 358400u;
        out->ring_blocks = 2u;
        out->lpf_mult    = FPVOS_L1C_LPF_MULT_40M | FPVOS_L1C_LPF_ADC_OPEN;
        return 0;
    case FPVOS_L1C_RATE_27M0:
        out->d0          = 0x0140e090u;
        out->d1          = 0x100e0000u;
        out->d6          = 0x2ab79f89u;
        out->d7          = 0xe146900cu;
        out->d32         = FPVOS_L1C_RESAMP_27M0;
        out->d35         = 0x0000000fu;
        out->block_bytes = 131072u;
        out->ring_blocks = 4u;
        out->lpf_mult    = FPVOS_L1C_LPF_MULT_33M;
        return 0;
    case FPVOS_L1C_RATE_17M0:
        out->d0          = 0x0140e090u;
        out->d1          = 0x100e0000u;
        out->d6          = 0x2ab79f89u;
        out->d7          = 0xe146900cu;
        out->d32         = FPVOS_L1C_RESAMP_17M0;
        out->d35         = 0x0000000fu;
        out->block_bytes = 131072u;
        out->ring_blocks = 4u;
        out->lpf_mult    = FPVOS_L1C_LPF_MULT_33M;
        return 0;
    default:
        return -1;
    }
}

/* RXDFE d[34] per-lane +6 dB/step saturating digital left-shifter:
 *   bits[31]    = 1 (256-entry window size default)
 *   bits[19:16] = left-shift s in 0..15 (+6*s dB before DUMP_DMA / Door 2)
 *   bits[13:10] = 1 (0x400; required by RXDFE silicon, zeroing rails pipeline)
 * At s=2 (+12 dB):
 *   - Door 2 planar 16-bit: sat_16((x_14 >> 2) << 2) = x_14 (exact 1:1 14-bit scale)
 *   - DUMP_DMA 4x8-bit:     sat_8((x_14 << 2) >> 6)  = sat_8(x_14 >> 4) (bits[11:4], +12 dB floor) */
#define FPVOS_L1C_RXDFE_D34_BASE       0x80000400u
#define FPVOS_L1C_RXDFE_D34_SHIFT_4ANT 2u

static inline uint32_t fpvos_l1c_rxdfe_d34(uint32_t shift_6db) {
    return FPVOS_L1C_RXDFE_D34_BASE | ((shift_6db & 0x0fu) << 16);
}

/* Door 2 (0x52110000) production 4-antenna planar 16-bit Raw Time-Domain DMA helpers:
 *   d[0] = (8 << 13):                        N_fft=4096, cp=0, cp0=0 (zero CP stripping)
 *   d[1] = (15 << 28)|(3 << 26)|(1023 << 16): 15*1023*4096 = 62,853,120 samples/desc (~5.61 s @ 11.2 MS/s)
 *   d[5] = 0x4000:                            bit 14=1 continuous chaining, bit 13=0 (clear stop/tail)
 *   d[28] bit 29 = 1:                         NCO phase continuity across descriptor boundaries
 *   +0x24 = (burst << 16) | (mask << 4) | 0 (bit 0 = 0: Raw Time-Domain mode)
 *   +0x28 + 8*l = (ring_base + l * lane_stride) >> 2 (32-bit word address) */
#define FPVOS_L1C_DOOR2_D0             (8u << 13)
#define FPVOS_L1C_DOOR2_D1             ((15u << 28) | (3u << 26) | (1023u << 16))
#define FPVOS_L1C_DOOR2_D5             0x00004000u
#define FPVOS_L1C_DOOR2_D28_NCO_CONT   (1u << 29)
#define FPVOS_L1C_DOOR2_BURST_5M       0x0100u
#define FPVOS_L1C_DOOR2_BURST_20M      0x0400u
#define FPVOS_L1C_DOOR2_LANE_STRIDE    179200u /* 4 x 11,200 x 4 B = 0x2bc00 B per antenna */
#define FPVOS_L1C_DOOR2_RING_WORDS     44800u  /* 4 x 11,200 32-bit complex samples per antenna */

/* The rates it runs at. An antenna's ring holds 4 ms at 11.2 MS/s, 2 at 22.4 and 1 at 44.8; the latter two are for the bench's
 * recorder only so far (S2_WIDE_QUAD), and were not run before 2026-12-25. */
static inline int fpvos_l1c_door2_rate(uint32_t rate_mode) {
    return rate_mode == FPVOS_L1C_RATE_11M2 || rate_mode == FPVOS_L1C_RATE_22M4 || rate_mode == FPVOS_L1C_RATE_44M8;
}

static inline uint32_t fpvos_l1c_door2_ctl(uint32_t ant_mask, uint32_t burst_code) {
    return ((burst_code & 0xffffu) << 16) | ((ant_mask & 0x0fu) << 4);
}

static inline uint32_t fpvos_l1c_door2_lane_addr_word(uint32_t ring_base, uint32_t lane,
                                                      uint32_t lane_stride) {
    return (ring_base + lane * lane_stride) >> 2;
}

/* RXDFE_LANE+0x40 live 24-bit unsigned hardware power/energy readback. */
static inline uint32_t fpvos_l1c_rxdfe_hw_power(uint32_t reg_40) {
    return reg_40 & 0x00ffffffu;
}

/* RXDFE dump tag (d[39] low byte):
 *   1- or 2-antenna mode (e.g. 0x03/0x0c): 16-bit I/Q post-ChFIR (0x31 + slot*8)
 *   3- or 4-antenna mode (e.g. 0x0f):       8-bit I/Q packed (0x30 + lane*4) */
static inline uint32_t fpvos_l1c_lane_dump_tag(uint32_t lane, uint32_t ant_mask) {
    uint32_t n_active = 0u, slot = 0u;
    for (uint32_t i = 0u; i < 4u; i++) {
        if (ant_mask & (1u << i)) {
            if (i == lane) slot = n_active;
            n_active++;
        }
    }
    if (n_active <= 2u) return 0x78000031u + (slot * 8u);
    return 0x78000030u + (lane * 4u);
}

/* Build the TXDFE2 end-of-burst 1-symbol flush descriptor d1 from payload descriptor d0
 * (matches stock FUN_00017fb4). */
static inline void fpvos_l1c_txdfe_build_flush(const volatile uint32_t d0[36],
                                               volatile uint32_t d1[36]) {
    for (uint32_t i = 0u; i < 36u; i++) d1[i] = d0[i];
    d1[1]  = (d0[1] & 0xff000000u) | (1u << 14);
    d1[6]  = (1u << 12);
    d1[7] |= (1u << 24) | (1u << 23);
    d1[9] &= ~((1u << 31) | (1u << 15) | (1u << 5));
    d1[11] = (d0[11] & ~(0xfffu << 12)) | (0x16u << 12);
    d1[16] |= (1u << 15) | (1u << 14) | (1u << 13) | (1u << 12) |
              (1u << 11) | (1u << 9) | (1u << 27) | (1u << 28);
    d1[28] = (1u << 24) | (1u << 25) | (1u << 29) | 0x00800800u;
    d1[35] = (d0[35] & 0xff000000u) | (0x2au << 18) | 1024u;
}

/* Prepare an RFC TX descriptor list for standalone L1C execution on MDM_SEQ0:
 * replaces stock's leading RXDFE slot strobe (0x383c0028) with a tick-identical 40-tick
 * pure WAIT (0x00000028) so continuous standalone RXDFE streaming is never disturbed. */
static inline void fpvos_l1c_rfc_prepare_standalone(const volatile uint32_t *in_desc,
                                                    uint32_t dc,
                                                    volatile uint32_t *out_desc) {
    for (uint32_t i = 0u; i < dc; i++) {
        uint32_t w = in_desc[i];
        if (i == 0u && w == 0x383c0028u) w = 0x00000028u;
        out_desc[i] = w;
    }
}

/* Map host lat_total into standalone immediate-trigger pipeline lead:
 * stock L1C has a 1-subframe (122,880 tick) software commit queue delay folded into
 * lat_total (~131,020); standalone L1C triggers MDM_SEQ0 directly from BB_TIMER_0 so
 * subtract 1 subframe when lat_total >= 122,880. */
static inline uint32_t fpvos_l1c_sched_pipe_lead(uint32_t lat_total) {
    if (lat_total >= FPVOS_SCHED_TICKS_SF) return lat_total - FPVOS_SCHED_TICKS_SF;
    return lat_total;
}

/* 12-bit full-scale mean I^2+Q^2 ceiling (2047^2 + 2047^2 = 8,380,418 = 69.2 dB) matching
 * fpvos_rx_gain.h. Pure freestanding helpers (128-sample >> 7 shift, no 64-bit division). */
#define FPVOS_L1C_RX_POWER_MAX 0x007fe002u

static inline uint32_t fpvos_l1c_iq16_pwr_sample(int16_t i, int16_t q) {
    int32_t ii = (int32_t)i, qq = (int32_t)q;
    return (uint32_t)(ii * ii + qq * qq);
}

static inline uint32_t fpvos_l1c_iq8_pwr_sample(int8_t i, int8_t q) {
    int32_t ii = (int32_t)i, qq = (int32_t)q;
    return (uint32_t)(ii * ii + qq * qq);
}

static inline uint32_t fpvos_l1c_mean_power_iq16(uint64_t sum128) {
    uint64_t mean = sum128 >> 7;
    return (mean >= FPVOS_L1C_RX_POWER_MAX) ? FPVOS_L1C_RX_POWER_MAX : (uint32_t)mean;
}

static inline uint32_t fpvos_l1c_mean_power_iq8(uint64_t sum128) {
    /* 8-bit IQ is 12-bit >> 4, so power scales by << 8; (sum128 << 8) >> 7 == sum128 << 1. */
    uint64_t mean = sum128 << 1;
    return (mean >= FPVOS_L1C_RX_POWER_MAX) ? FPVOS_L1C_RX_POWER_MAX : (uint32_t)mean;
}

/* Convert one fpvos_comb_cov quarter power (sum of 1408 DC-removed samples' I^2+Q^2 / 16)
 * into 12-bit mean I^2+Q^2 (1408 / 16 = 88; saturated at FPVOS_L1C_RX_POWER_MAX). */
static inline uint32_t fpvos_l1c_comb_cov_power(int32_t p_quarter) {
    if (p_quarter <= 0) return 0u;
    uint32_t pwr = (uint32_t)p_quarter / 88u;
    return (pwr >= FPVOS_L1C_RX_POWER_MAX) ? FPVOS_L1C_RX_POWER_MAX : pwr;
}

/* 64-tap raised-cosine TX burst ramp taper (11-bit unsigned, 0x7ff down to 0x000) for
 * TXDFE2's hardware ramp RAM (0x52089f00): round(2047 * 0.5 * (1 + cos(pi * i / 63))). */
static inline uint32_t fpvos_l1c_tx_ramp_tap(uint32_t i) {
    static const uint16_t k_half[32] = {
        2047u, 2046u, 2042u, 2036u, 2027u, 2015u, 2001u, 1985u,
        1966u, 1945u, 1921u, 1895u, 1867u, 1837u, 1805u, 1770u,
        1734u, 1696u, 1656u, 1615u, 1572u, 1528u, 1482u, 1435u,
        1387u, 1339u, 1289u, 1239u, 1189u, 1138u, 1087u, 1036u,
    };
    if (i >= 64u) return 0u;
    if (i < 32u) return (uint32_t)k_half[i];
    return 2047u - (uint32_t)k_half[63u - i];
}

/* Defense-in-depth TX safety gate enforced inside standalone L1C before ANY live TX fire:
 *   - SPI count 2..64, desc count 5..32
 *   - burst_ticks in 1..245,760 (<= 2.000 ms hard cap)
 *   - fpvos_sched_spi_safe_ex(): gain <= max_gain, whitelisted Band-4 TX regs only,
 *     unconditional both-chain TX-off & RX-restore at end of SPI program
 *   - fpvos_sched_desc_safe(): cold-switching invariant (no SPDT switch while PA ON),
 *     no simultaneous TX+RX on same FEM, unconditional PA-OFF & TXDFE-STOP. */
static inline int fpvos_l1c_tx_safety_check_ex(const uint32_t *spi, uint32_t sc,
                                               const uint32_t *desc, uint32_t dc,
                                               uint32_t burst_ticks, uint8_t max_gain) {
    if (sc < 2u || sc > 64u || dc < 5u || dc > 32u) return 0;
    if (burst_ticks == 0u || burst_ticks > FPVOS_L1C_MAX_BURST_TICKS) return 0;
    if (!fpvos_sched_spi_safe_ex(spi, sc, max_gain)) return 0;
    if (desc && !fpvos_sched_desc_safe(desc, dc, FPVOS_L1C_MAX_BURST_TICKS)) return 0;
    return 1;
}

static inline int fpvos_l1c_tx_safety_check(const uint32_t *spi, uint32_t sc,
                                            uint32_t dc, uint32_t burst_ticks) {
    return fpvos_l1c_tx_safety_check_ex(spi, sc, (const uint32_t *)0, dc,
                                        burst_ticks, FPVOS_SCHED_TX_GAIN_MAX);
}

#endif /* FPVOS_L1C_LITE_H */
