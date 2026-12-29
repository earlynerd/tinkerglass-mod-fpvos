/* SPDX-License-Identifier: MIT */
/*
 * txdfe.c — Standalone Sparrow2 Band 3/4/5 5.8 GHz TDD TX driver:
 *   - TXDFE2 (0x52087000) cold-boot ring init + 2-descriptor payload/flush submit
 *   - AFE_TX2 (0x48059600) power-on/off sequencing
 *   - MDM_SEQ0 (0x52000800, RAM 0x5200d000, SPI 0x5200d800) timed burst trigger on BB_TIMER_0
 *   - Autonomous fpvos_sched (0x733f8500) + one-shot L1C_RFC_CMD (0x733f8200) execution
 *   - Stock-faithful hardware safety gates:
 *       1. Validated pwr.bin + rf_nvram.bin + amt.bin + live SCP thermal solver (fpvos_tx_pwr.h)
 *       2. L1C-authoritative RFIC gain & TXDFE digital scale patching + SPI/RFC cold-switching checks
 *       3. Hard burst cap <= 2.000 ms + 100 ms sliding-window duty-cycle guard (<= 50%)
 *       4. 10 Hz live SCP thermal monitor (-6 dB throttle @ 80/90 C, hard cutoff @ 85/95 C,
 *          replies go on by themselves once it is below 80/90 C again)
 *       5. Unconditional both-chain TX-off & PA-OFF + 200 ms host heartbeat watchdog
 *       6. Zero-emission internal RFIC1 TX->RX loopback for TX IQMC & LO-leakage calibration
 */
#include "s2_cm7.h"
#include "../../../include/fpvos_l1c_lite.h"

#define TXDFETOP_MMIO       0x52080000u
/* "TXDFE2" and "AFE_TX2" name the lane this goggles transmits on: lane 2 on the Goggles 3, lane 0 on the N3 (contract). The
 * digital lanes are 0x3000 apart from 0x52081000, the analog ones 0x100 apart from 0x48059400. */
#ifndef TXDFE_LANE
#define TXDFE_LANE          ((uint32_t)TG_S2DSP_TXDFE_5G_LANE)
#endif
#define TXDFE2_MMIO         ((uint32_t)TG_S2DSP_TXDFE_5G_MMIO)
#define TXDFE2_RAMP_LUT     (TXDFE2_MMIO + 0x2f00u) /* 64-tap raised-cosine TX ramp RAM */
_Static_assert(TG_S2DSP_TXDFE_5G_MMIO == 0x52081000 + TG_S2DSP_TXDFE_5G_LANE * 0x3000, "TXDFE lane and address disagree");
_Static_assert(TG_S2DSP_AFE_TX_5G_MMIO == 0x48059400 + TG_S2DSP_TXDFE_5G_LANE * 0x100, "TXDFE and AFE_TX lanes disagree");
#define TXDFE2_DOORBELL     (TXDFE2_MMIO + 0x64u)
#define AFE_TX2_MMIO        ((uint32_t)TG_S2DSP_AFE_TX_5G_MMIO)
#define MDM_SEQ0_SPI        0x5200d800u
#define TXDFE_RING_SLOTS    8u
#define TXDFE_DESC_WORDS    36u
#define TXDFE_STS_WORDS     12u
#define TXDFE_DAC_CLK_HZ    494000000u /* 2 x 247 MHz AFE PLL */
#define TXDFE_RESAMP_30M72  0x0feb6fe5u /* (245.76 / 247.00) * 2^28 */

#define L1C_CTRL_SHM_ADDR   0x733f8100u
#define L1C_RFC_CMD_ADDR    0x733f8200u
#define L1C_TXDFE_DESC_ADDR 0x733f8400u
#define L1C_RFC_ARM_MAGIC   0x31434652u /* 'RFC1' */
#define L1C_STAT_MAGIC_W    0x43314c46u /* 'FL1C' */
#define TXDFE_TAIL_TICKS_V  8192u

#define TX_PRE_LEAD_MIN     3000u       /* >= 24.4 us before TX-on (covers AFE pre-warm + submit) */
#define TX_PRE_LEAD_MAX     90000u      /* <= 732 us before TX-on */
#define TX_DRAIN_MARGIN     6000u       /* ~48.8 us post-burst drain before AFE_TX2 power-down */

struct l1c_rfc_cmd_shm {
    volatile uint32_t arm_magic;      /* +0x00 */
    volatile uint32_t target_sf;      /* +0x04 */
    volatile uint32_t spi_cnt;        /* +0x08 */
    volatile uint32_t desc_cnt;       /* +0x0c */
    volatile uint32_t status;         /* +0x10 */
    volatile uint32_t exec_bb28;      /* +0x14 */
    volatile uint32_t txdfe_en;       /* +0x18 */
    volatile uint32_t txdfe_widx;     /* +0x1c */
    volatile uint32_t spi_words[64];  /* +0x20..+0x11f */
    volatile uint32_t desc_words[32]; /* +0x120..+0x19f */
    volatile uint32_t stock_mid;      /* +0x1a0: permanently 0 on standalone L1C! */
    volatile uint32_t req_bb28;       /* +0x1a4 */
    volatile uint32_t burst_end_lin;  /* +0x1a8 */
};

__attribute__((aligned(64)))
static uint32_t g_txdfe_cfg_ring[TXDFE_RING_SLOTS][TXDFE_DESC_WORDS];

__attribute__((aligned(64)))
static uint32_t g_txdfe_sts_ring[TXDFE_RING_SLOTS][TXDFE_STS_WORDS];

static uint32_t g_txdfe_widx;
static uint32_t g_tx_active;
static uint32_t g_tx_seen_in_ms;
static uint32_t g_tx_end_lin;
static uint32_t g_tx_slot;
static uint32_t g_tx_from_sched;
#if defined(S2_BOARD_N3)
static uint32_t g_tx_fault; /* N3: the amplifiers' pins did not come back. Nothing is scheduled until the image is loaded anew. */
#endif
static uint32_t g_tx_inited;

/* Stock-faithful TX power, live SCP thermal, duty-cycle, and TXDFE IQMC/DC state (.bss). */
static uint32_t                    g_tx_blobs_mask;
static uint32_t                    g_tx_blobs_crc;
static uint32_t                    g_tx_region_id;
static int32_t                     g_tx_user_cap_hdb;
static uint32_t                    g_tx_pwr_solved;
static struct fpvos_tx_pwr_query   g_tx_query;
static struct fpvos_tx_pwr_solution g_tx_sol;
static struct fpvos_tx_temps       g_tx_temps;
static uint8_t                     g_tx_hot;     /* fpvos_tx_temps_hold() */
static uint8_t                     g_tx_held;    /* the thermal monitor has TX off */
static struct fpvos_tx_cal         g_tx_cal[2]; /* [0]=lane 2 (Ch0), [1]=lane 3 (Ch1) */
static struct fpvos_tx_duty        g_tx_duty;
static uint32_t                    g_tx_duty_rejects;
static uint32_t                    g_tx_thermal_ms;
static uint32_t                    g_tx_seq[3];
static uint8_t                     g_tx_stale[3];
static uint8_t                     g_tx_lpf_cap;
static uint8_t                     g_tx_lb_fem_b1;
static uint32_t                    g_tx_lpf_mult;

static void tx_read_temps(int check_stale)
{
    uint32_t magic  = S2_REG32(FPVOS_L1C_TEMP_LOCAL + 0x00u);
    uint32_t seq[3] = {
        S2_REG32(FPVOS_L1C_TEMP_LOCAL + 0x04u),
        S2_REG32(FPVOS_L1C_TEMP_LOCAL + 0x08u),
        S2_REG32(FPVOS_L1C_TEMP_LOCAL + 0x0cu),
    };
    cm7_dmb();
    int16_t pa0 = (int16_t)(int32_t)S2_REG32(FPVOS_L1C_TEMP_LOCAL + 0x10u);
    int16_t pa1 = (int16_t)(int32_t)S2_REG32(FPVOS_L1C_TEMP_LOCAL + 0x14u);
    int16_t die = (int16_t)(int32_t)S2_REG32(FPVOS_L1C_TEMP_LOCAL + 0x18u);
    int ok = (magic == FPVOS_L1C_TEMP_MAGIC);
    for (uint32_t i = 0u; i < 3u; i++) {
        if (seq[i] == 0u) {
            ok = 0;
        } else if (seq[i] != g_tx_seq[i]) {
            g_tx_seq[i]   = seq[i];
            g_tx_stale[i] = 0u;
        } else if (check_stale && ++g_tx_stale[i] >= 10u) {
            ok = 0; /* >1.0 s without fresh HW conversion on sensor i: fail closed */
        }
    }
    if (!ok) pa0 = 0, pa1 = 0, die = 0;
    fpvos_tx_temps_eval(pa0, pa1, die, &g_tx_temps);
    g_tx_hot = fpvos_tx_temps_hold(&g_tx_temps, g_tx_hot);
}

static void tx_publish_tlm(volatile struct fpvos_l1c_tx_tlm *tlm)
{
    if (!tlm) return;
    tlm->valid_mask   = g_tx_blobs_mask;
    tlm->blob_crc     = g_tx_blobs_crc;
    tlm->region_id    = g_tx_region_id;
    tlm->user_cap_hdb = g_tx_user_cap_hdb;
    tlm->reject_mask  = g_tx_pwr_solved ? g_tx_sol.reject_mask
                                        : (g_tx_sol.reject_mask | FPVOS_TX_REJ_NOT_SOLVED);
    tlm->solved_word0 = (uint32_t)g_tx_sol.gain_idx
                      | ((uint32_t)g_tx_sol.rfic_tx_gain << 8)
                      | ((uint32_t)g_tx_sol.txdfe_dig_gain << 16)
                      | (((uint32_t)g_tx_sol.res_reg45 & 0x1fu) << 24)
                      | (((uint32_t)g_tx_sol.res_reg41 & 0x07u) << 29);
    tlm->solved_word1 = ((uint32_t)(uint8_t)g_tx_sol.pwr_bin_cap_hdb)
                      | (((uint32_t)(uint8_t)g_tx_sol.eff_target_hdb) << 8)
                      | (((uint32_t)(uint8_t)g_tx_sol.amt_trim_hdb) << 16)
                      | (((uint32_t)(uint8_t)g_tx_sol.temp_comp_hdb) << 24);
    tlm->solved_word2 = ((uint32_t)(uint8_t)g_tx_sol.rfnv_ant_off_q2)
                      | (((uint32_t)(uint8_t)g_tx_sol.cal_temp_c) << 8)
                      | ((uint32_t)g_tx_sol.spdt_b2 << 16)
                      | ((uint32_t)g_tx_sol.fem_tx_b1 << 24);
    tlm->temps_word   = ((uint32_t)(uint8_t)(int8_t)g_tx_temps.pa_ch0_c)
                      | (((uint32_t)(uint8_t)(int8_t)g_tx_temps.pa_ch1_c) << 8)
                      | (((uint32_t)(uint16_t)g_tx_temps.soc_die_d10) << 16);
    tlm->temp_flags   = (uint32_t)g_tx_temps.valid
                      | ((uint32_t)g_tx_temps.throttle << 1)
                      | ((uint32_t)g_tx_temps.cutoff << 2)
                      | ((g_tx_duty_rejects & 0xffffffu) << 8);
    tlm->cal_flags    = g_tx_cal[0].flags;
    tlm->cal_iqmc     = ((uint32_t)(uint16_t)g_tx_cal[0].c_phase)
                      | ((uint32_t)(g_tx_cal[0].g_q ? g_tx_cal[0].g_q : 0x0800u) << 16);
    tlm->cal_dc       = ((uint32_t)(uint16_t)g_tx_cal[0].dc_i)
                      | (((uint32_t)(uint16_t)g_tx_cal[0].dc_q) << 16);
    tlm->duty_ticks   = g_tx_duty.sum_ticks;
    tlm->tx_lpf_cap   = (uint32_t)g_tx_lpf_cap | ((uint32_t)g_tx_lb_fem_b1 << 16);
    cm7_dmb();
    tlm->magic        = FPVOS_L1C_TX_TLM_MAGIC;
    cm7_dsb();
}

static uint32_t tx_lpf_mult_from_sel(uint32_t sel)
{
    switch (sel & 7u) {
    case 1u: return FPVOS_TX_LPF_MULT_5M;
    case 2u: return FPVOS_TX_LPF_MULT_20M;
    case 3u: return FPVOS_TX_LPF_MULT_33M;
    case 4u: return FPVOS_TX_LPF_MULT_40M;
    default: return FPVOS_TX_LPF_MULT_10M;
    }
}

static enum fpvos_l1c_status tx_pwr_init(uint32_t region_id, int32_t user_cap_hdb,
                                         volatile struct fpvos_l1c_tx_tlm *tlm)
{
    const volatile uint8_t *pwr  = (const volatile uint8_t *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR;
    const volatile uint8_t *rfnv = (const volatile uint8_t *)(uintptr_t)FPVOS_TX_RF_NVRAM_ADDR;
    const volatile uint8_t *amt  = (const volatile uint8_t *)(uintptr_t)FPVOS_TX_AMT_TABLE_ADDR;
    uint32_t crc = 0u;
    g_tx_blobs_mask = fpvos_tx_pwr_validate_blobs(pwr, rfnv, amt, &crc);
    g_tx_blobs_crc  = crc;
    g_tx_region_id  = (region_id <= FPVOS_TX_REGION_MAX) ? region_id : FPVOS_TX_REGION_CE;
    if (user_cap_hdb < FPVOS_TX_MIN_PWR_HDB) user_cap_hdb = FPVOS_TX_MIN_PWR_HDB;
    if (user_cap_hdb > FPVOS_TX_MAX_CAP_HDB) user_cap_hdb = FPVOS_TX_MAX_CAP_HDB;
    g_tx_user_cap_hdb = user_cap_hdb;
    tx_read_temps(0);
    if (g_tx_blobs_mask != 0x07u) g_tx_pwr_solved = 0u;
    tx_publish_tlm(tlm);
    return (g_tx_blobs_mask == 0x07u) ? FPVOS_L1C_OK : FPVOS_L1C_TX_REJECTED;
}

static enum fpvos_l1c_status tx_pwr_set(uint32_t freq_khz, uint32_t packed_q, uint32_t dry_run,
                                        volatile struct fpvos_l1c_tx_tlm *tlm)
{
    struct fpvos_tx_pwr_query q;
    q.freq_khz         = freq_khz;
    q.ant_idx          = (uint8_t)(packed_q & 0x0fu);
    q.pwr_mode         = (uint8_t)((packed_q >> 4) & 0x0fu);
    q.mimo_2tx         = (uint8_t)((packed_q >> 8) & 0x01u);
    q.papr_backoff_hdb = (uint8_t)((packed_q >> 12) & 0x0fu);
    q.req_pwr_hdb      = (int8_t)((packed_q >> 16) & 0xffu);
    uint32_t lpf_mult  = tx_lpf_mult_from_sel((packed_q >> 24) & 0x07u);

    const volatile uint8_t *pwr  = (const volatile uint8_t *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR;
    const volatile uint8_t *rfnv = (const volatile uint8_t *)(uintptr_t)FPVOS_TX_RF_NVRAM_ADDR;
    const volatile uint8_t *amt  = (const volatile uint8_t *)(uintptr_t)FPVOS_TX_AMT_TABLE_ADDR;
    tx_read_temps(0);

    struct fpvos_tx_pwr_solution sol;
    fpvos_tx_pwr_solve(&q, pwr, rfnv, amt, g_tx_blobs_mask,
                       g_tx_user_cap_hdb,
                       &g_tx_temps, &sol);

    if (dry_run) {
        struct fpvos_tx_pwr_solution saved_sol = g_tx_sol;
        uint32_t saved_solved = g_tx_pwr_solved;
        g_tx_sol = sol;
        g_tx_pwr_solved = (sol.reject_mask == 0u) ? 1u : 0u;
        tx_publish_tlm(tlm);
        g_tx_sol = saved_sol;
        g_tx_pwr_solved = saved_solved;
        return (sol.reject_mask == 0u) ? FPVOS_L1C_OK : FPVOS_L1C_TX_REJECTED;
    }

    g_tx_query    = q;
    g_tx_sol      = sol;
    g_tx_lpf_mult = lpf_mult;
    /* Too hot is no reason to forget the rest: reject_mask keeps TX off, and the thermal monitor clears it */
    if (sol.reject_mask & ~FPVOS_TX_REJ_THERMAL_TRIP) {
        g_tx_pwr_solved = 0u;
        tx_publish_tlm(tlm);
        return FPVOS_L1C_TX_REJECTED;
    }

    enum fpvos_l1c_status st = rfic_apply_tx_rf_cal(sol.tx_lane, &sol, lpf_mult, &g_tx_lpf_cap);
    g_tx_pwr_solved = (st == FPVOS_L1C_OK) ? 1u : 0u;
    tx_publish_tlm(tlm);
    return sol.reject_mask ? FPVOS_L1C_TX_REJECTED : st;
}

static void tx_pwr_recheck_on_retune(uint32_t new_freq_khz, volatile struct fpvos_l1c_tx_tlm *tlm)
{
    if (!g_tx_pwr_solved) return;
    g_tx_query.freq_khz = new_freq_khz;
    const volatile uint8_t *pwr  = (const volatile uint8_t *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR;
    const volatile uint8_t *rfnv = (const volatile uint8_t *)(uintptr_t)FPVOS_TX_RF_NVRAM_ADDR;
    const volatile uint8_t *amt  = (const volatile uint8_t *)(uintptr_t)FPVOS_TX_AMT_TABLE_ADDR;
    tx_read_temps(0);
    fpvos_tx_pwr_solve(&g_tx_query, pwr, rfnv, amt, g_tx_blobs_mask,
                       g_tx_user_cap_hdb,
                       &g_tx_temps, &g_tx_sol);
    if (g_tx_sol.reject_mask & ~FPVOS_TX_REJ_THERMAL_TRIP) {
        g_tx_pwr_solved = 0u;
    } else if (rfic_apply_tx_rf_cal(g_tx_sol.tx_lane, &g_tx_sol, g_tx_lpf_mult, &g_tx_lpf_cap) != FPVOS_L1C_OK) {
        g_tx_pwr_solved = 0u;
    }
    tx_publish_tlm(tlm);
}

static enum fpvos_l1c_status tx_cal_set(uint32_t a0, uint32_t a1, uint32_t a2,
                                        volatile struct fpvos_l1c_tx_tlm *tlm)
{
    uint32_t lane = a0 & 0x0fu;
    if (lane != TXDFE_LANE && lane != TXDFE_LANE + 1u) return FPVOS_L1C_BAD_ARG;
    struct fpvos_tx_cal *c = &g_tx_cal[lane - TXDFE_LANE];
    c->flags   = (uint8_t)((a0 >> 8) & (FPVOS_TX_CAL_IQMC_EN | FPVOS_TX_CAL_DC_EN));
    c->c_phase = fpvos_tx_clamp_s12((int16_t)(a1 & 0xffffu));
    uint16_t gq = (uint16_t)((a1 >> 16) & 0x3fffu);
    c->g_q     = gq ? gq : 0x0800u;
    c->dc_i    = fpvos_tx_clamp_s12((int16_t)(a2 & 0xffffu));
    c->dc_q    = fpvos_tx_clamp_s12((int16_t)((a2 >> 16) & 0xffffu));
    if (a0 & (1u << 16)) rxdfe_set_dcoc_bypass(1);
    else if (a0 & (1u << 17)) rxdfe_set_dcoc_bypass(0);
    tx_publish_tlm(tlm);
    return FPVOS_L1C_OK;
}

static uint32_t tx_nco_step_494m(int32_t offset_hz)
{
    uint32_t rem = (uint32_t)(offset_hz < 0 ? -offset_hz : offset_hz);
    uint32_t step = 0u;
    for (unsigned bit = 0u; bit < 32u; bit++) {
        rem <<= 1;
        step <<= 1;
        if (rem >= TXDFE_DAC_CLK_HZ) {
            rem -= TXDFE_DAC_CLK_HZ;
            step |= 1u;
        }
    }
    if (rem >= TXDFE_DAC_CLK_HZ / 2u) step++;
    return (offset_hz < 0) ? (0u - step) : step;
}

static void afe_tx2_power(uint32_t on)
{
    if (on) {
        S2_REG32(AFE_TX2_MMIO + 0x10u) = 1u;
        S2_REG32(AFE_TX2_MMIO + 0x00u) = 1u;
        S2_REG32(AFE_TX2_MMIO + 0x14u) = 1u;
        cm7_dsb();
        for (volatile uint32_t d = 0u; d < 1600u; d++) cm7_nop(); /* ~10 us DAC analog pre-warm */
        S2_REG32(AFE_TX2_MMIO + 0x04u) = 1u;
        S2_REG32(AFE_TX2_MMIO + 0x08u) = 1u;
        S2_REG32(AFE_TX2_MMIO + 0x0cu) = 1u;
        S2_REG32(AFE_TX2_MMIO + 0x80u) = 1u;
        S2_REG32(AFE_TX2_MMIO + 0x84u) = 1u;
        cm7_dsb();
    } else {
        S2_REG32(AFE_TX2_MMIO + 0x84u) = 0u;
        S2_REG32(AFE_TX2_MMIO + 0x80u) = 0u;
        S2_REG32(AFE_TX2_MMIO + 0x0cu) = 0u;
        S2_REG32(AFE_TX2_MMIO + 0x08u) = 0u;
        S2_REG32(AFE_TX2_MMIO + 0x04u) = 0u;
        cm7_dsb();
        S2_REG32(AFE_TX2_MMIO + 0x14u) = 0u;
        S2_REG32(AFE_TX2_MMIO + 0x00u) = 0u;
        S2_REG32(AFE_TX2_MMIO + 0x10u) = 0u;
        cm7_dsb();
    }
}

/* Cold-boot TXDFE2 (0x52087000) CFG/STS descriptor rings, ramp LUT, and AFE_TX2 clock gate.
 * Returns TXDFE2 ID register readback (0x52087000). */
static uint32_t txdfe2_init(void)
{
    /* Enable the lane's TX DAC clock gate & cold-boot bias trims. */
    S2_REG32(AFE_BASE + 0x00a0u + 4u * TXDFE_LANE) = 1u;
    S2_REG32(AFE_TX2_MMIO + 0x90u) = 0u;
    S2_REG32(AFE_TX2_MMIO + 0x40u) = 0u;
    S2_REG32(AFE_TX2_MMIO + 0x44u) = 0u;
    S2_REG32(AFE_TX2_MMIO + 0x48u) = 0u;
    S2_REG32(AFE_TX2_MMIO + 0x18u) = 0u;
    for (uint32_t off = 0x20u; off <= 0x3cu; off += 4u) S2_REG32(AFE_TX2_MMIO + off) = 0x0006u;
    S2_REG32(AFE_TX2_MMIO + 0x94u) = 0u;
    S2_REG32(AFE_TX2_MMIO + 0x88u) = 0u;
    cm7_dsb();
    afe_tx2_power(0u);

    /* Enable TXDFE sample clock divider & global clocks/resets (stock 0x71030bbc / 0x73018a30),
     * then pulse TXDFE2 lane reset (bit 0 = common, bit 3 = lane 2) and clear TXDFETOP latches. */
    S2_REG32(MDM_RST_BASE + 0x0164u) = 0x000f0000u;
    S2_REG32(MDM_RST_BASE + 0x0030u) = 0x000f8000u;
    S2_REG32(MDM_RST_BASE + 0x0054u) = 0x008f8000u;
    S2_REG32(MDM_RST_BASE + 0x0058u) = 0x008f8000u;
    cm7_dsb();
    S2_REG32(MDM_RST_BASE + 0x00d8u) = (1u << (TXDFE_LANE + 1u)) | 1u;
    cm7_dsb();
    for (volatile uint32_t d = 0u; d < 128u; d++) cm7_nop();
    S2_REG32(MDM_RST_BASE + 0x00dcu) = (1u << (TXDFE_LANE + 1u)) | 1u;
    cm7_dsb();
    for (volatile uint32_t d = 0u; d < 128u; d++) cm7_nop();
    S2_REG32(TXDFETOP_MMIO + 0x14u) = 0x0fffffffu;
    S2_REG32(TXDFETOP_MMIO + 0x28u) = 0x0fffffffu;
    S2_REG32(TXDFETOP_MMIO + 0x3cu) = 0x0fffffffu;
    S2_REG32(TXDFETOP_MMIO + 0x10u) = 0u;
    S2_REG32(TXDFETOP_MMIO + 0x24u) = 0u;
    S2_REG32(TXDFETOP_MMIO + 0x38u) = 0u;

    for (uint32_t s = 0u; s < TXDFE_RING_SLOTS; s++) {
        for (uint32_t i = 0u; i < TXDFE_DESC_WORDS; i++) g_txdfe_cfg_ring[s][i] = 0u;
        for (uint32_t i = 0u; i < TXDFE_STS_WORDS; i++)  g_txdfe_sts_ring[s][i] = 0u;
    }

    /* Zero DPD (+0x0500) and TX FIR (+0x2900) tables cleanly */
    for (uint32_t off = 0x0500u; off < 0x0700u; off += 4u) S2_REG32(TXDFE2_MMIO + off) = 0u;
    for (uint32_t off = 0x2900u; off < 0x2a00u; off += 4u) S2_REG32(TXDFE2_MMIO + off) = 0u;

    uint32_t cfg_global = (uint32_t)(uintptr_t)g_txdfe_cfg_ring + DTCM_TO_GLOBAL;
    uint32_t sts_global = (uint32_t)(uintptr_t)g_txdfe_sts_ring + DTCM_TO_GLOBAL;

    S2_REG32(TXDFE2_MMIO + 0x50u) = 0u;
    cm7_dsb();
    S2_REG32(TXDFE2_MMIO + 0x54u) = cfg_global;
    S2_REG32(TXDFE2_MMIO + 0x58u) = TXDFE_RING_SLOTS;
    S2_REG32(TXDFE2_MMIO + 0x5cu) = sts_global;
    S2_REG32(TXDFE2_MMIO + 0x60u) = TXDFE_RING_SLOTS;
    S2_REG32(TXDFE2_MMIO + 0x68u) = 0u;
    S2_REG32(TXDFE2_MMIO + 0x6cu) = 0u;
    S2_REG32(TXDFE2_MMIO + 0x78u) = 0x80080080u;
    S2_REG32(TXDFE2_MMIO + 0x50u) = 1u;

    /* Populate TXDFE2 64-tap raised-cosine ramp RAM (zeroed on cold boot -> would mute ramp). */
    for (uint32_t i = 0u; i < 64u; i++) {
        S2_REG32(TXDFE2_RAMP_LUT + i * 4u) = fpvos_l1c_tx_ramp_tap(i);
    }
    cm7_dsb();
    cm7_isb();

    g_txdfe_widx = 0u;
    g_tx_active  = 0u;
    g_tx_inited  = 1u;
    return S2_REG32(TXDFE2_MMIO + 0x00u);
}

static uint32_t txdfe2_submit_ring(const volatile uint32_t *src)
{
    uint32_t s0 = g_txdfe_widx & (TXDFE_RING_SLOTS - 1u);
    uint32_t s1 = (g_txdfe_widx + 1u) & (TXDFE_RING_SLOTS - 1u);
    volatile uint32_t *d0 = g_txdfe_cfg_ring[s0];
    volatile uint32_t *d1 = g_txdfe_cfg_ring[s1];

    for (uint32_t i = 0u; i < TXDFE_DESC_WORDS; i++) d0[i] = src[i];
    /* Authoritatively apply L1C-solved TXDFE digital gain (0x80/0x40/0x20) + active TX IQMC/DC cal. */
    uint8_t dg = (g_tx_pwr_solved && g_tx_sol.txdfe_dig_gain) ? g_tx_sol.txdfe_dig_gain : 0x80u;
    fpvos_tx_desc_apply_cal(d0, dg, &g_tx_cal[0]);
    fpvos_l1c_txdfe_build_flush(d0, d1);

    g_txdfe_widx = (g_txdfe_widx + 2u) & 0x7ffffu;
    cm7_isb();
    cm7_dsb();
    S2_REG32(TXDFE2_DOORBELL) = 2u;
    cm7_dsb();
    return s0;
}

static uint32_t txdfe2_submit(const volatile uint32_t *src)
{
    if (!g_tx_inited) (void)txdfe2_init();
    afe_tx2_power(1u);
    return txdfe2_submit_ring(src);
}

#if defined(S2_BOARD_N3)
/* The N3 plays only a whole reply on its own lane, chip and amplifier pins, or a program that switches nothing. The
 * amplifiers then go back to what the present gain wants (on or bypassed), not to the host's fixed pattern. */
static int tx_n3_program(const uint32_t *spi, uint32_t sc, uint32_t *desc, uint32_t dc, int tx, uint32_t burst)
{
    if (!tx) return fpvos_sched_n3_quiet(spi, sc, desc, dc);
    if (!g_fem_rx_b1 || !fpvos_sched_n3_safe(spi, sc, desc, dc, TXDFE_LANE, TG_S2DSP_RFIC_TX_5G_SPI_PORT,
                                             TG_S2DSP_FEM_5G_TX, TG_S2DSP_FEM_5G_RX, burst)) return 0;
    for (uint32_t i = 0u; i < dc; i++) {
        if (desc[i] == FPVOS_SCHED_BANK1(TG_S2DSP_FEM_5G_RX)) desc[i] = FPVOS_SCHED_BANK1(g_fem_rx_b1);
    }
    return 1;
}

static void seq0_halt(void)
{
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    cm7_dsb();
}
#endif

static void tx_force_safe_off(void)
{
#if defined(S2_BOARD_N3)
    /* A program still in its wait would turn the amplifier on after we turned it off. */
    if (g_rx_timer_started) seq0_halt();
#else
    S2_REG32(RF_GPIO_BANK1) = 0u;
#endif
    afe_tx2_power(0u);
    rfic_emergency_tx_off();
    g_tx_active = 0u;
    struct l1c_rfc_cmd_shm *cmd = (struct l1c_rfc_cmd_shm *)(uintptr_t)L1C_RFC_CMD_ADDR;
    cmd->txdfe_en = 0u;
    struct fpvos_sched *sc = (struct fpvos_sched *)(uintptr_t)FPVOS_SCHED_BASE;
    for (uint32_t k = 0u; k < 2u; k++) {
        if (sc->slot[k].state == FPVOS_SLOT_PLAYING) sc->slot[k].state = FPVOS_SLOT_FREE;
    }
    cm7_dsb();
}

/* Zero-emission internal RFIC1 TX->RX loopback burst for TX IQMC & LO-leakage calibration.
 * External 5.8 GHz FEM Bank 1 is HARD-HELD at 0x00 before, during, and after the burst. */
static enum fpvos_l1c_status tx_run_loopback(uint32_t a0, uint32_t a1, uint32_t a2,
                                             volatile struct fpvos_l1c_mbox *mb,
                                             volatile struct fpvos_l1c_tx_tlm *tlm)
{
    uint32_t lane      = a0 & 0x0fu;
    uint8_t  tx_gain   = (uint8_t)((a0 >> 8) & 0xffu);
    int      fast_ret  = (a0 & (1u << 16)) ? 1 : 0;
    int      do_stop   = (a0 & (1u << 17)) ? 1 : 0;
    int      dcoc_byp  = (a0 & (1u << 18)) ? 1 : 0;
    int      dma_mode  = (a0 & (1u << 19)) ? 1 : 0;
    int32_t  rx_gain   = (int32_t)a2;

    if (g_tx_active) tx_force_safe_off();
    /* Keep main loop out of RXDFE/AGC while loopback owns IQ_RING_DEFAULT! */
    mb->state = FPVOS_L1C_STATE_IDLE;
    g_rx_active_mask = 0u;

    if (do_stop) {
        afe_tx2_power(0u);
        rfic_tx_loopback_exit();
        rxdfe_stop();
        g_tx_lb_fem_b1 = (uint8_t)S2_REG32(RF_GPIO_BANK1);
        tx_publish_tlm(tlm);
        return FPVOS_L1C_OK;
    }
    if (lane != TXDFE_LANE) return FPVOS_L1C_BAD_ARG; /* Lane 2 on G3, Lane 0 on N3 */

    uint32_t lo_khz = mb->center_khz ? mb->center_khz : 5839500u;
    uint32_t pll_words[4];
    if (fpvos_l1c_band4_pll(lo_khz, mb->ref_trim, (uint32_t *)0, (uint32_t *)0, pll_words) != 0) {
        return FPVOS_L1C_BAD_ARG;
    }

    rxdfe_stop();
    uint32_t fem_b1 = 0xffu;
    enum fpvos_l1c_status st = rfic_tx_loopback_enter(lane, tx_gain, rx_gain, lo_khz,
                                                      pll_words, fast_ret, &fem_b1);
    if (st != FPVOS_L1C_OK || fem_b1 != 0u) {
        tx_force_safe_off();
        return (st != FPVOS_L1C_OK) ? st : FPVOS_L1C_TX_REJECTED;
    }

    /* Configure RXDFE on the TX RFIC's lane pair (0x0c on G3, 0x03 on N3; 27.0 MS/s 16-bit -> IQ_RING_DEFAULT). */
    const uint32_t rx_mask = 0x03u << TXDFE_LANE;
    struct fpvos_l1c_rxdfe_cfg rc;
    (void)fpvos_l1c_rate_params(FPVOS_L1C_RATE_27M0, &rc);
    if (dcoc_byp) rc.d6 |= 0x00400000u;
    g_rx_active_mask = rx_mask;
    g_rx_rate_mode   = FPVOS_L1C_RATE_27M0;
    g_rx_resamp_step = rc.d32;
    g_rx_nco_step    = 0u;
    g_rx_ring_base   = IQ_RING_DEFAULT;
    g_rx_door2_en    = 0u;
    g_rx_block_bytes = rc.block_bytes;
    g_rx_ring_len    = rc.block_bytes * rc.ring_blocks;
    rxdfe_start_modem_timer();
    for (unsigned l = 0u; l < RXDFE_NUM_LANES; l++) {
        if (rx_mask & (1u << l)) rxdfe_init_lane(l, &rc, 0u, rc.d32);
        else S2_REG32(rxdfe_lane_base(l) + 0xa0u) = 0u;
    }
    S2_REG32(RXDFE_GLOB_BASE + 0x20u) = 0xd1d1d0d0u;
    S2_REG32(RXDFE_GLOB_BASE + 0x24u) = 0xfbfbfbfbu;
    S2_REG32(RXDFE_GLOB_BASE + 0x34u) = 0xd1d1d0d0u;
    S2_REG32(RXDFE_GLOB_BASE + 0x48u) = 0xd1d1d0d0u;
    S2_REG32(RXDFE_GLOB_BASE + 0x10u) = 0xffffffffu;
    S2_REG32(RXDFE_GLOB_BASE + 0x38u) = 0xffffffffu;
    S2_REG32(RXDFE_GLOB_BASE + 0x58u) = 0x00000060u;
    S2_REG32(RXDFE_GLOB_BASE + 0x5cu) = 0x733c9278u;
    S2_REG32(RXDFE_GLOB_BASE + 0x60u) = 0x00000010u;
    rxdfe_door2_stop();
    rxdfe_arm_dump_dma(g_rx_ring_base, g_rx_ring_len);
    S2_REG32(rxdfe_lane_base(TXDFE_LANE) + 0xb4u) = 1u;
    S2_REG32(rxdfe_lane_base(TXDFE_LANE + 1u) + 0xb4u) = 1u;
    g_rx_submitted[TXDFE_LANE] = 1u;
    g_rx_submitted[TXDFE_LANE + 1u] = 1u;
    cm7_dsb();

    /* Build 1.000 ms CW or SHARERAM DMA loopback descriptor on TXDFE2 (Lane 2). */
    (void)txdfe2_init();
    afe_tx2_power(1u);
    uint32_t d0[TXDFE_DESC_WORDS];
    for (uint32_t i = 0u; i < TXDFE_DESC_WORDS; i++) d0[i] = 0u;
    if (dma_mode) {
        const volatile uint32_t *td = (const volatile uint32_t *)(uintptr_t)L1C_TXDFE_DESC_ADDR;
        for (uint32_t i = 0u; i < TXDFE_DESC_WORDS; i++) d0[i] = td[i];
    } else {
        int32_t cw_hz = (int32_t)(int16_t)(a1 & 0xffffu) * 1000;
        int16_t amp   = (int16_t)((a1 >> 16) & 0xffffu);
        if (amp == 0) amp = 0x2fa; /* stock loopback CW I=762, Q=0 */
        /* Exact stock bw_sel=0 (8x HB interp, 61.44 MS/s, NCO @ 494 MHz = 1:1 Hz) CW descriptor. */
        d0[0]  = (1u << 31) | (1u << 30) | (0x140u << 16) | 0x120u;
        d0[1]  = (8u << 28) | (1u << 24) | (14u << 14); /* 8x interp, 14 syms = 1.000 ms */
        d0[6]  = (1u << 12);
        d0[7]  = (1u << 27) | (1u << 26) | (1u << 25) | (1u << 24) | (1u << 23);
        d0[8]  = (1u << 31) | ((uint32_t)(uint16_t)amp & 0x0fffu);
        d0[9]  = (1u << 31) | 0x15u;
        d0[11] = (0x16u << 12);
        d0[12] = TXDFE_RESAMP_30M72;
        d0[14] = tx_nco_step_494m(cw_hz);
        d0[16] = 0x0080u | (0x7fu << 16) | (1u << 9) | (1u << 11) | (1u << 12) |
                 (1u << 13) | (1u << 14) | (1u << 27) | (1u << 28) | (1u << 29) | (1u << 31);
        d0[17] = 0x98000000u;
        d0[19] = 0x1fba0000u;
        d0[20] = 0x10100101u;
        d0[21] = 0x202029ffu;
        d0[22] = 0x8007fc00u;
        d0[24] = 0x028ffc00u;
        d0[25] = 0x0007fc00u;
        d0[26] = 0x30000800u;
        d0[28] = 0x23800800u;
        d0[29] = 0x0030u;
        d0[30] = 0x000cu;
        d0[31] = 0x0018u;
        d0[32] = 0x0010u;
        d0[35] = 61440u;
    }
    fpvos_tx_desc_apply_cal(d0, 0x80u, &g_tx_cal[0]);
    for (uint32_t i = 0u; i < TXDFE_DESC_WORDS; i++) g_txdfe_cfg_ring[0][i] = d0[i];
    if (dma_mode) {
        fpvos_l1c_txdfe_build_flush(g_txdfe_cfg_ring[0], g_txdfe_cfg_ring[1]);
    } else {
        /* Exact stock Slot 1 CW flush/tail descriptor (0x71017fb4, fft_code=8, tag=0x2a). */
        for (uint32_t i = 0u; i < TXDFE_DESC_WORDS; i++) g_txdfe_cfg_ring[1][i] = d0[i];
        g_txdfe_cfg_ring[1][1]  = (8u << 28) | (1u << 24) | (1u << 14);
        g_txdfe_cfg_ring[1][6]  = (1u << 12);
        g_txdfe_cfg_ring[1][7] &= ~(0x7fu << 16);
        g_txdfe_cfg_ring[1][9]  = 0x00000015u;
        g_txdfe_cfg_ring[1][11] = (0x16u << 12);
        g_txdfe_cfg_ring[1][16] |= (1u << 15);
        g_txdfe_cfg_ring[1][33] = 0u;
        g_txdfe_cfg_ring[1][34] = 0u;
        g_txdfe_cfg_ring[1][35] = (0x2au << 18) | 61440u;
    }
    g_txdfe_widx = 2u;
    cm7_isb();
    cm7_dsb();
    S2_REG32(TXDFE2_DOORBELL) = 2u;
    cm7_dsb();

    /* Exact stock simultaneous 1.000 ms TXDFE + RXDFE loopback sequencer (PA STRICTLY OFF!). */
    const uint32_t tm = 1u << (18u + TXDFE_LANE); /* Lane 2 on G3, Lane 0 on N3 */
    const uint32_t rm = rx_mask << 18;            /* Lanes 2 & 3 on G3, Lanes 0 & 1 on N3 */
    const uint32_t seq[16] = {
        0x00000001u,
        0x29000001u,               /* FEM Bank 1 = 0x00 (PA STRICTLY OFF!) */
        0x23890001u, 0x238b0001u, 0x238d0001u, 0x238f0001u,
        0x38800001u | tm,          /* TXDFE start */
        0x30010a8cu | tm,          /* TXDFE/DAC gate ON (+21.97 us) */
        0x3800000au | rm,          /* RXDFE simultaneous capture start (+10 ticks) */
        0x0000ffffu,               /* wait 65535 ticks */
        0x3880dfb1u | tm,          /* TXDFE flush at +1.000 ms (0x1e000 - 0x50 - 0xffff) */
        0x38000050u | rm,          /* RXDFE stop (+0x50 ticks) */
        0x300001eau | tm,          /* TXDFE/DAC gate OFF (+0x1ea ticks) */
        0x29000001u,               /* FEM Bank 1 = 0x00 */
        0x10000000u,
        0x00000001u,
    };
    S2_REG32(0x52000c14u) = 0u;
    S2_REG32(0x52000c10u) = 0xffff0000u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;
    S2_REG32(MDM_CLK_BASE + 0x04u) &= ~1u;
    for (uint32_t i = 0u; i < 16u; i++) S2_REG32(MDM_SEQ0_RAM + i * 4u) = seq[i];
    cm7_dsb();
    cm7_isb();
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0xffffffffu;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0x00000010u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0x00000001u;
    cm7_dsb();

    /* Wait up to ~10 ms for RXDFE lane completion (1.000 ms burst + margins) + DMA drain. */
    for (uint32_t w = 0u; w < 2000000u; w++) {
        if (S2_REG32(rxdfe_lane_base(TXDFE_LANE) + 0xbcu) >= 1u) break;
        cm7_nop();
    }
    rfic_delay_us(200u);
    afe_tx2_power(0u);
    S2_REG32(RF_GPIO_BANK1) = 0u;
    cm7_dsb();
    g_tx_lb_fem_b1 = (uint8_t)S2_REG32(RF_GPIO_BANK1);
    tx_publish_tlm(tlm);
    return (g_tx_lb_fem_b1 == 0u) ? FPVOS_L1C_OK : FPVOS_L1C_TX_REJECTED;
}

/* Load SPI FIFO + sanitized RFC descriptors into MDM_SEQ0 and trigger immediately. */
static void seq0_load_and_fire(const uint32_t *spi, uint32_t sc,
                               const uint32_t *desc, uint32_t dc,
                               int patch_wait, uint32_t wait_ticks)
{
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x1cu) = 0u;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0u;

    for (uint32_t i = 0u; i < sc; i++) S2_REG32(MDM_SEQ0_SPI + i * 4u) = spi[i];
    for (uint32_t i = 0u; i < dc; i++) S2_REG32(MDM_SEQ0_RAM + i * 4u) = desc[i];
    if (patch_wait && dc >= FPVOS_SCHED_WAIT_IDX + FPVOS_SCHED_WAIT_WORDS) {
        uint32_t ww[FPVOS_SCHED_WAIT_WORDS];
        fpvos_sched_split(wait_ticks, ww);
        for (uint32_t i = 0u; i < FPVOS_SCHED_WAIT_WORDS; i++) {
            S2_REG32(MDM_SEQ0_RAM + (FPVOS_SCHED_WAIT_IDX + i) * 4u) = ww[i];
        }
    }
    cm7_dsb();
    cm7_isb();

    S2_REG32(MDM_SEQ0_CTRL + 0x18u) = 0xffffffffu;
    S2_REG32(MDM_SEQ0_CTRL + 0x14u) = 0x00000010u;
    S2_REG32(MDM_SEQ0_CTRL + 0x10u) = 0x00000001u;
    cm7_dsb();
}

/* Called once per 1.000 ms BB_TIMER_0 subframe boundary (exact hardware 1 kHz tick). */
static void tx_on_1khz_tick(volatile struct fpvos_l1c_mbox *mb,
                            volatile struct fpvos_l1c_tx_tlm *tlm)
{
    volatile uint32_t *shm = (volatile uint32_t *)(uintptr_t)L1C_CTRL_SHM_ADDR;
    struct fpvos_sched *sc = (struct fpvos_sched *)(uintptr_t)FPVOS_SCHED_BASE;
    struct l1c_rfc_cmd_shm *cmd = (struct l1c_rfc_cmd_shm *)(uintptr_t)L1C_RFC_CMD_ADDR;

    shm[4] = L1C_STAT_MAGIC_W;
    shm[5]++; /* ipc_calls */
    shm[6]++; /* c44b_calls */
    shm[9] = bb_timer_read();
    shm[18]++; /* rfc_calls */
    if (!g_tx_active) shm[19]++; /* rfc_idle_slots */
    cmd->stock_mid = 0u; /* zero stock RFC contention on standalone L1C */

    /* Advance 100 ms sliding-window duty-cycle guard. */
    fpvos_tx_duty_tick(&g_tx_duty);

    /* 10 Hz live thermal monitor: auto -6 dB throttle (>=80/90 C), hard cutoff (>=85/95 C). */
    if (++g_tx_thermal_ms >= 100u) {
        g_tx_thermal_ms = 0u;
        tx_read_temps(1);
        if (g_tx_pwr_solved) {
            const volatile uint8_t *pwr  = (const volatile uint8_t *)(uintptr_t)FPVOS_TX_PWR_TABLE_ADDR;
            const volatile uint8_t *rfnv = (const volatile uint8_t *)(uintptr_t)FPVOS_TX_RF_NVRAM_ADDR;
            const volatile uint8_t *amt  = (const volatile uint8_t *)(uintptr_t)FPVOS_TX_AMT_TABLE_ADDR;
            fpvos_tx_pwr_solve(&g_tx_query, pwr, rfnv, amt, g_tx_blobs_mask,
                               g_tx_user_cap_hdb,
                               &g_tx_temps, &g_tx_sol);
            const uint32_t other = g_tx_sol.reject_mask & ~FPVOS_TX_REJ_THERMAL_TRIP;
            const uint8_t held = g_tx_sol.reject_mask != 0u;
            if (other && sc->enable == FPVOS_SCHED_MAGIC) sc->enable = 0u;
            if (other || (held && !g_tx_held)) { /* for heat the scheduler stays on: tx_poll_sched() leaves the replies out until then */
                mb->tx_rejects++;
                tx_force_safe_off();
            }
            g_tx_held = held;
        }
        tx_publish_tlm(tlm);
    }

    /* Host heartbeat watchdog: > 200 ms without heartbeat change -> immediate safe TX shutdown. */
    if (sc->enable == FPVOS_SCHED_MAGIC) {
        uint32_t hb = sc->heartbeat;
        if (hb != sc->hb_seen) {
            sc->hb_seen = hb;
            sc->hb_age  = 0u;
        } else if (++sc->hb_age > FPVOS_SCHED_HB_MAX) {
            sc->enable = 0u;
            sc->wd_trips++;
            mb->tx_wd_trips++;
            tx_force_safe_off();
        }
    }
}

/* Complete an in-flight TX burst once BB_TIMER_0 passes g_tx_end_lin. */
static void tx_poll_completion(volatile struct fpvos_l1c_mbox *mb)
{
    if (!g_tx_active) return;
    uint32_t now_lin = fpvos_sched_lin(bb_timer_read());
    uint32_t rem = fpvos_sched_sub(g_tx_end_lin, now_lin);
    if (rem > 0u && rem < (FPVOS_SCHED_WRAP / 2u)) return;

    afe_tx2_power(0u);
#if defined(S2_BOARD_N3)
    /* The program's last act is to give the amplifiers' pins back. If they are not back it has stalled: stop it, all off. */
    if (S2_REG32(RF_GPIO_BANK1) != g_fem_rx_b1) {
        const uint32_t oneshot = !g_tx_from_sched;
        tx_force_safe_off();
        if (oneshot) ((struct l1c_rfc_cmd_shm *)(uintptr_t)L1C_RFC_CMD_ADDR)->status = 0xe000002cu;
        mb->tx_wd_trips++;
        if (!oneshot) { /* the AP sets enable again by itself: latch it */
            struct fpvos_sched *sc = (struct fpvos_sched *)(uintptr_t)FPVOS_SCHED_BASE;
            g_tx_fault = 1u;
            sc->enable = 0u;
            sc->wd_trips++; /* wd= in the join log */
        }
        return;
    }
#endif
    g_tx_active = 0u;
    struct l1c_rfc_cmd_shm *cmd = (struct l1c_rfc_cmd_shm *)(uintptr_t)L1C_RFC_CMD_ADDR;
    cmd->txdfe_en = 0u;
    if (g_tx_from_sched) {
        struct fpvos_sched *sc = (struct fpvos_sched *)(uintptr_t)FPVOS_SCHED_BASE;
        struct fpvos_sched_slot *sl = &sc->slot[g_tx_slot & 1u];
        if (sl->state == FPVOS_SLOT_PLAYING) {
            sl->state = FPVOS_SLOT_FREE;
            sc->done++;
        }
    }
    mb->tx_done++;
    cm7_dsb();
}

/* Service one-shot L1C_RFC_CMD ('RFC1') for `fpvos_view tx-cal`. */
static void tx_poll_oneshot(volatile struct fpvos_l1c_mbox *mb)
{
    struct l1c_rfc_cmd_shm *cmd = (struct l1c_rfc_cmd_shm *)(uintptr_t)L1C_RFC_CMD_ADDR;
    volatile uint32_t *shm = (volatile uint32_t *)(uintptr_t)L1C_CTRL_SHM_ADDR;
    if (cmd->arm_magic != L1C_RFC_ARM_MAGIC || g_tx_active) return;

    uint32_t bb_now = bb_timer_read();
    uint32_t tgt = cmd->target_sf;
    if (tgt & 0x80000000u) {
        uint32_t cur_sf  = (bb_now >> 20) & 0x3ffu;
        uint32_t want_sf = tgt & 0x3ffu;
        uint32_t diff    = (cur_sf - want_sf) & 0x3ffu;
        if (diff > 1u && diff < 512u) {
            cmd->exec_bb28 = bb_now;
            cmd->status    = 0xe0000018u;
            cmd->arm_magic = 0u;
            shm[21]++; /* rfc_splices_err */
            cm7_dsb();
            return;
        }
        if (diff > 1u) return; /* wait for target subframe */
    }

    uint32_t scnt = cmd->spi_cnt, dcnt = cmd->desc_cnt;
    uint32_t spi_copy[64], desc_copy[32];
    if (scnt < 2u || scnt > 64u || dcnt < 5u || dcnt > 32u) {
        cmd->status    = 0xe0000001u;
        cmd->arm_magic = 0u;
        shm[21]++;
        cm7_dsb();
        return;
    }
    for (uint32_t i = 0u; i < scnt; i++) spi_copy[i] = cmd->spi_words[i];
    fpvos_l1c_rfc_prepare_standalone(cmd->desc_words, dcnt, desc_copy);
#if !defined(S2_BOARD_N3)
    fpvos_l1c_rfc_patch_fem_rx(desc_copy, dcnt, (uint8_t)g_fem_rx_b1);
#endif

    int tx = (cmd->txdfe_en == 1u);
    int live_rfc = tx || !fpvos_sched_n3_quiet(spi_copy, scnt, desc_copy, dcnt);
    uint32_t b_ticks = 0u;
    const volatile uint32_t *td = (const volatile uint32_t *)(uintptr_t)L1C_TXDFE_DESC_ADDR;
#if defined(S2_BOARD_N3)
    const uint32_t play = tx ? fpvos_txdfe_play_ticks(td[1], td[12]) : 0u; /* at the rate it is sent, not 15.36 MS/s */
    if (tx) b_ticks = play + TXDFE_TAIL_TICKS_V;
    if ((tx && play == 0u) || !tx_n3_program(spi_copy, scnt, desc_copy, dcnt, tx, b_ticks)) {
        cmd->status    = 0xe000002bu;
        cmd->arm_magic = 0u;
        shm[21]++;
        mb->tx_rejects++;
        cm7_dsb();
        return;
    }
#else
    if (tx) {
        uint32_t n_syms = (td[1] >> 14) & 0x3ffu;
        b_ticks = ((n_syms + 1u) << 13) + TXDFE_TAIL_TICKS_V;
    } else if (live_rfc) {
        /* Live RFC splice without TXDFE samples (e.g. tx-cal --no-txdfe): still guard PA/thermal/duty. */
        b_ticks = FPVOS_L1C_MAX_BURST_TICKS;
    }
#endif
    if (live_rfc) {
        /* Strict stock calibration + live thermal + duty-cycle + cold-switching gate. */
        if (g_tx_blobs_mask != 0x07u || !g_tx_pwr_solved || g_tx_sol.reject_mask != 0u ||
            g_tx_temps.cutoff || !fpvos_tx_duty_allow(&g_tx_duty, b_ticks, FPVOS_TX_DUTY_MAX_TICKS)) {
            if (!fpvos_tx_duty_allow(&g_tx_duty, b_ticks, FPVOS_TX_DUTY_MAX_TICKS)) g_tx_duty_rejects++;
            cmd->status    = 0xe000002au;
            cmd->arm_magic = 0u;
            shm[21]++;
            mb->tx_rejects++;
            cm7_dsb();
            return;
        }
        /* Authoritatively patch RFIC TX gain to L1C's solved value before validating SPI & desc. */
        if (fpvos_sched_spi_patch_gain(spi_copy, scnt, g_tx_sol.rfic_tx_gain) == 0u ||
            !fpvos_l1c_tx_safety_check_ex(spi_copy, scnt, desc_copy, dcnt, b_ticks, g_tx_sol.rfic_tx_gain)) {
            cmd->status    = 0xe000002au;
            cmd->arm_magic = 0u;
            shm[21]++;
            mb->tx_rejects++;
            cm7_dsb();
            return;
        }
        fpvos_tx_duty_record(&g_tx_duty, b_ticks);
        if (tx) cmd->txdfe_widx = txdfe2_submit(td);
    }

    uint32_t exec_bb = bb_timer_read();
    seq0_load_and_fire(spi_copy, scnt, desc_copy, dcnt, 0, 0u);
    cmd->req_bb28  = exec_bb;
    cmd->exec_bb28 = exec_bb;
    cmd->status    = 1u;
    cmd->arm_magic = 0u;
    shm[20]++; /* rfc_splices_ok */
    shm[22] = exec_bb;
    mb->tx_fires++;

    if (tx) {
        uint32_t w_lead = 0u;
        for (uint32_t i = 0u; i < FPVOS_SCHED_WAIT_WORDS; i++) {
            uint32_t ww = desc_copy[FPVOS_SCHED_WAIT_IDX + i];
            if ((ww >> 16) == 0u) w_lead += ww;
        }
        uint32_t end_lin = fpvos_sched_lin(exec_bb) + w_lead + b_ticks + TX_DRAIN_MARGIN;
        while (end_lin >= FPVOS_SCHED_WRAP) end_lin -= FPVOS_SCHED_WRAP;
        cmd->burst_end_lin = end_lin;
        cmd->txdfe_en      = 3u;
        g_tx_end_lin       = end_lin;
        g_tx_from_sched    = 0u;
        g_tx_active        = 1u;
        g_tx_seen_in_ms    = 1u;
    }
    cm7_dsb();
}

/* Autonomous one-reply-per-TDD-cycle scheduler (struct fpvos_sched @ 0x733f8500). */
static void tx_poll_sched(volatile struct fpvos_l1c_mbox *mb, volatile struct fpvos_l1c_hop *hop)
{
    struct fpvos_sched *sc = (struct fpvos_sched *)(uintptr_t)FPVOS_SCHED_BASE;
    struct l1c_rfc_cmd_shm *cmd = (struct l1c_rfc_cmd_shm *)(uintptr_t)L1C_RFC_CMD_ADDR;
    if (sc->enable != FPVOS_SCHED_MAGIC || g_tx_active || cmd->arm_magic == L1C_RFC_ARM_MAGIC) return;
#if defined(S2_BOARD_N3)
    /* The watchdog has tripped and the host is still silent: the AP, which enables us by itself, does not count. */
    if (sc->hb_age > FPVOS_SCHED_HB_MAX || g_tx_fault) return;
#endif

    if (sc->anchor_gen != sc->cur_gen) {
        sc->next_tx   = sc->anchor_tx;
        sc->next_frac = sc->anchor_frac;
        sc->cur_gen   = sc->anchor_gen;
    }

    uint32_t pipe_lead = fpvos_l1c_sched_pipe_lead(sc->lat_total);
    uint32_t now_lin = fpvos_sched_lin(bb_timer_read());
    uint32_t tx = sc->next_tx, frac = sc->next_frac;
    uint32_t rem = 0u;

    for (uint32_t n = 0u; n < 4u; n++) {
        rem = fpvos_sched_sub(tx, now_lin + pipe_lead);
        if (rem >= TX_PRE_LEAD_MIN && rem < (FPVOS_SCHED_WRAP / 2u)) break;
        sc->late++;
        fpvos_sched_advance(&tx, &frac, sc->period_q8);
    }

    if (rem >= (FPVOS_SCHED_WRAP / 2u) || rem > TX_PRE_LEAD_MAX) {
        sc->next_tx   = tx;
        sc->next_frac = frac;
        return;
    }

    /* The radio is to be on another channel before this one would be out: none this time */
    if (hop->seq != hop->done && fpvos_l1c_hop_cuts(hop->at, tx, sc->burst_ticks)) {
        hop->skipped++;
        fpvos_sched_advance(&tx, &frac, sc->period_q8);
        sc->next_tx   = tx;
        sc->next_frac = frac;
        cm7_dsb();
        return;
    }

    uint32_t seq = sc->consume_seq;
    uint32_t k   = seq & 1u;
    struct fpvos_sched_slot *sl = &sc->slot[k];
    if (sl->state != FPVOS_SLOT_READY || sl->seq != seq) {
        /* Give AP until 16,000 ticks (~130 us) before TX-on to finish synthesizing the slot. */
        if (rem > 16000u) {
            sc->next_tx   = tx;
            sc->next_frac = frac;
            return;
        }
        sc->misses++;
        if (sl->state != FPVOS_SLOT_READY) {
            sc->miss_slot += (sl->state == FPVOS_SLOT_PLAYING) ? 0x10001u : 1u;
        } else {
            sc->miss_seq++;
        }
        fpvos_sched_advance(&tx, &frac, sc->period_q8);
        sc->next_tx   = tx;
        sc->next_frac = frac;
        cm7_dsb();
        return;
    }

    uint32_t scnt = cmd->spi_cnt, dcnt = cmd->desc_cnt;
    uint32_t live = sc->flags & FPVOS_SCHED_F_LIVE;
    uint32_t spi_copy[64], desc_copy[32];
    if (scnt < 2u || scnt > 64u || dcnt < 5u || dcnt > 32u) {
        sc->enable = 0u;
        mb->tx_rejects++;
        return;
    }
    for (uint32_t i = 0u; i < scnt; i++) spi_copy[i] = cmd->spi_words[i];
    fpvos_l1c_rfc_prepare_standalone(cmd->desc_words, dcnt, desc_copy);
#if defined(S2_BOARD_N3)
    if (!tx_n3_program(spi_copy, scnt, desc_copy, dcnt, live != 0u, sc->burst_ticks)) {
        sc->enable = 0u;
        mb->tx_rejects++;
        tx_force_safe_off();
        return;
    }
#else
    fpvos_l1c_rfc_patch_fem_rx(desc_copy, dcnt, (uint8_t)g_fem_rx_b1);
#endif

    if (live) {
        /* Strict stock calibration + SCP thermal + duty-cycle + cold-switching gate. */
        if (g_tx_blobs_mask != 0x07u || !g_tx_pwr_solved || (g_tx_sol.reject_mask & ~FPVOS_TX_REJ_THERMAL_TRIP)) {
            sc->enable = 0u;
            mb->tx_rejects++;
            tx_force_safe_off();
            return;
        }
        if (g_tx_sol.reject_mask != 0u || g_tx_temps.cutoff) { /* too hot: no reply now, but the rhythm goes on */
            fpvos_sched_advance(&tx, &frac, sc->period_q8);
            sc->next_tx   = tx;
            sc->next_frac = frac;
            cm7_dsb();
            return;
        }
        if (!fpvos_tx_duty_allow(&g_tx_duty, sc->burst_ticks, FPVOS_TX_DUTY_MAX_TICKS)) {
            g_tx_duty_rejects++;
            sc->late++;
            fpvos_sched_advance(&tx, &frac, sc->period_q8);
            sc->next_tx   = tx;
            sc->next_frac = frac;
            cm7_dsb();
            return;
        }
        if (fpvos_sched_spi_patch_gain(spi_copy, scnt, g_tx_sol.rfic_tx_gain) == 0u ||
            !fpvos_l1c_tx_safety_check_ex(spi_copy, scnt, desc_copy, dcnt,
                                          sc->burst_ticks, g_tx_sol.rfic_tx_gain)) {
            sc->enable = 0u;
            mb->tx_rejects++;
            tx_force_safe_off();
            return;
        }
    }

    if (live) {
        if (!g_tx_inited) (void)txdfe2_init();
        afe_tx2_power(1u);
    }

    /* Sample live BB_TIMER_0 right after AFE pre-warm, and only ring TXDFE2 doorbell
     * once wait is verified in-bounds so we never leave orphan descriptors in TXDFE2. */
    uint32_t fire_bb  = bb_timer_read();
    uint32_t fire_lin = fpvos_sched_lin(fire_bb);
    uint32_t w = fpvos_sched_sub(tx, fire_lin + pipe_lead);
    if (w < FPVOS_SCHED_WAIT_MIN || w > FPVOS_SCHED_WAIT_MAX) {
        if (live) afe_tx2_power(0u);
        sc->late++;
        fpvos_sched_advance(&tx, &frac, sc->period_q8);
        sc->next_tx   = tx;
        sc->next_frac = frac;
        cm7_dsb();
        return;
    }

    if (live) {
        fpvos_tx_duty_record(&g_tx_duty, sc->burst_ticks);
        cmd->txdfe_widx = txdfe2_submit_ring(sc->txdfe[k]);
    }

    int patch_w = (sc->flags & FPVOS_SCHED_F_WAIT) ? 1 : 0;
    seq0_load_and_fire(spi_copy, scnt, desc_copy, dcnt, patch_w, w);

    sl->state       = live ? FPVOS_SLOT_PLAYING : FPVOS_SLOT_FREE;
    sc->last_slot   = k;
    sc->last_wait   = w;
    sc->last_bb28   = fire_bb;
    sc->consume_seq = seq + 1u;
    sc->fires++;
    mb->tx_fires++;

    if (live) {
        uint32_t end_lin = tx + sc->burst_ticks + TX_DRAIN_MARGIN;
        while (end_lin >= FPVOS_SCHED_WRAP) end_lin -= FPVOS_SCHED_WRAP;
        cmd->req_bb28      = fire_bb;
        cmd->burst_end_lin = end_lin;
        cmd->txdfe_en      = 3u;
        g_tx_end_lin       = end_lin;
        g_tx_slot          = k;
        g_tx_from_sched    = 1u;
        g_tx_active        = 1u;
        g_tx_seen_in_ms    = 1u;
    } else {
        sc->done++;
        mb->tx_done++;
    }

    fpvos_sched_advance(&tx, &frac, sc->period_q8);
    sc->next_tx   = tx;
    sc->next_frac = frac;
    cm7_dsb();
}
