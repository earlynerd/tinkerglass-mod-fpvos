/* SPDX-License-Identifier: MIT */
/*
 * l1c_fpvos.c — Standalone Sparrow2 L1C firmware for fpvOS Band 4 (5.8 GHz) RX + TDD TX.
 *
 * Boots from cold reset with zero stock l1c.img (only bootarea.img + scp.img), publishes
 * struct fpvos_l1c_mbox at L1C DTCM 0x20000000 (AP global 0x71200000), and runs:
 *   - 247 MHz AFE PLL + 4x RX ADC + AFE_TX2 gate + 819 MHz DSP PLL
 *   - Per-port live MEASURE_RC (RFIC0 + RFIC1) + factory amt.bin Band 4 trims (0x73005000)
 *   - Fast <15 ms Band 4 retune across all 42 fpvOS channels (5470..5970 MHz)
 *   - Configurable RXDFE rate (15.36 / 11.2 / 22.4 / 44.8 / 27.0 / 17.0 MS/s) & 2-ant/4-ant mask
 *   - Independent 4-antenna RFIC RX gain control (zero stock L1C overwrite)
 *   - Autonomous fpvos_sched TDD TX scheduler (TXDFE2 + AFE_TX2 + RFIC port 1 + MDM_SEQ0)
 *     with hardware-enforced gain <= 0x15, burst <= 2.0 ms, unconditional TX-off, and
 *     200 ms host heartbeat watchdog.
 */
#define S2_CUSTOM_HARDFAULT 1
#include "l1c/s2_crt0.h"
#include "l1c/s2_cm7.h"
#include "../../gen/tg_fpvos_contract.h"
#if TG_S2DSP_BOARD_N3
#define S2_BOARD_N3 1
#endif
#include "../../include/fpvos_l1c_lite.h"
#include "../../include/fpvos_rx_gain.h"

#include "l1c/rfic.c"
#include "l1c/rxdfe.c"
#if RF_TX_BUILT
#include "l1c/txdfe.c"
#else
/* N3 with the contract's tx_live at 0: receive only. The TX driver is not built; these stand in for what the code below calls. */
#define L1C_CTRL_SHM_ADDR   0x733f8100u /* as in l1c/txdfe.c */
#define L1C_STAT_MAGIC_W    0x43314c46u /* 'FL1C' */
static const uint32_t g_tx_active = 0u;
static uint32_t g_tx_seen_in_ms;
static void tx_force_safe_off(void) {}
static void tx_poll_completion(volatile struct fpvos_l1c_mbox *mb) { (void)mb; }
static void tx_poll_oneshot(volatile struct fpvos_l1c_mbox *mb) { (void)mb; }
static void tx_poll_sched(volatile struct fpvos_l1c_mbox *mb, volatile struct fpvos_l1c_hop *hop) { (void)mb; (void)hop; }
/* The 1 kHz telemetry counters the diagnostics watch. */
static void tx_on_1khz_tick(volatile struct fpvos_l1c_mbox *mb, volatile struct fpvos_l1c_tx_tlm *tlm)
{
    (void)mb;
    (void)tlm;
    volatile uint32_t *shm = (volatile uint32_t *)(uintptr_t)L1C_CTRL_SHM_ADDR;
    shm[4] = L1C_STAT_MAGIC_W;
    shm[5]++;
    shm[6]++;
    shm[9] = bb_timer_read();
    shm[18]++;
    shm[19]++;
}
#endif

#define AMT_SHM_BASE 0x73005000u

__attribute__((section(".mailbox")))
static volatile struct fpvos_l1c_mbox g_mbox;

__attribute__((section(".tx_tlm")))
static volatile struct fpvos_l1c_tx_tlm g_tx_tlm;
__attribute__((section(".hop")))
static volatile struct fpvos_l1c_hop g_hop;
__attribute__((section(".temp")))
static volatile struct fpvos_l1c_temp g_temp;

static uint32_t g_prev_sf;
static uint32_t g_cur_lpf_mult;
static int      g_has_tuned;
static uint8_t  g_agc_auto;
static uint8_t  g_agc_hold_ticks;
static uint8_t  g_agc_quiet[4];

#define FPVOS_L1C_AGC_MAX_STEP 40u /* -35 dB floor for pre-lock AGC (genuine IQ_RING power) */

static void clear_mbox(void)
{
    volatile uint8_t *p = (volatile uint8_t *)&g_mbox;
    for (size_t i = 0u; i < sizeof(g_mbox); i++) p[i] = 0u;
    volatile uint8_t *q = (volatile uint8_t *)&g_tx_tlm;
    for (size_t i = 0u; i < sizeof(g_tx_tlm); i++) q[i] = 0u;
    volatile uint8_t *h = (volatile uint8_t *)&g_hop;
    for (size_t i = 0u; i < sizeof(g_hop); i++) h[i] = 0u;
    volatile uint8_t *tp = (volatile uint8_t *)&g_temp;
    for (size_t i = 0u; i < sizeof(g_temp); i++) tp[i] = 0u;
}

static void sync_gain_mbox(void)
{
    for (unsigned a = 0u; a < 4u; a++) {
        g_mbox.gain_idx[a]  = g_gain_idx[a];
        g_mbox.gain_byte[a] = g_gain_byte[a];
    }
#if !defined(S2_BOARD_N3) /* the N3's stays 0: its amplifiers are not switched one by one */
    g_mbox.fem_lna_mask = rfic_fem_lna_mask() | ((g_fem_rx_b1 & 0xffu) << 8) | ((g_fem_rx_b2 & 0xffu) << 16);
#endif
}

static void agc_reset(int enable)
{
    g_agc_auto       = enable ? 1u : 0u;
    g_agc_hold_ticks = enable ? 2u : 0u; /* skip 2 x 8 ms = 16 ms lane-reset transients */
    for (unsigned a = 0u; a < 4u; a++) g_agc_quiet[a] = 0u;
}

/* Pre-lock AGC runs at 125 Hz (every 8 ms) ONLY while g_agc_auto != 0 (before AP takes
 * gain ownership via CMD_SET_GAIN_STEPS), eliminating L1C SHARERAM contention during RX. */
static void agc_on_8ms_tick(void)
{
    uint32_t mask = g_mbox.ant_mask & 0x0fu;
    if (!g_agc_auto || g_tx_active || mask == 0u) return;
    if (g_agc_hold_ticks > 0u) { g_agc_hold_ticks--; return; }
    uint8_t steps[4];
    uint32_t changed = 0u;
    for (unsigned a = 0u; a < 4u; a++) {
        steps[a] = g_gain_idx[a];
        if (!(mask & (1u << a))) continue;
        uint32_t pwr = g_mbox.rx_power[a];
        if (pwr > FPVOS_GAIN_CLIP) {
            uint32_t nxt = (uint32_t)steps[a] + 4u; /* fast -8 dB clip recovery */
            if (nxt > FPVOS_L1C_AGC_MAX_STEP) nxt = FPVOS_L1C_AGC_MAX_STEP;
            if (nxt != steps[a]) { steps[a] = (uint8_t)nxt; changed |= (1u << a); }
            g_agc_quiet[a] = 0u;
        } else if (pwr > FPVOS_GAIN_HIGH) {
            g_agc_quiet[a] = 0u;
            uint32_t nxt = steps[a];
            for (uint32_t p = pwr; p > FPVOS_GAIN_TARGET && nxt < FPVOS_L1C_AGC_MAX_STEP; p = (p / 8u) * 5u) {
                nxt++;
            }
            if (nxt != steps[a]) { steps[a] = (uint8_t)nxt; changed |= (1u << a); }
        } else if (pwr < FPVOS_GAIN_LOW) {
            if (++g_agc_quiet[a] >= 4u) {
                g_agc_quiet[a] = 0u;
                if (steps[a] > 0u) { steps[a]--; changed |= (1u << a); }
            }
        } else {
            g_agc_quiet[a] = 0u;
        }
    }
    if (changed) {
        (void)rfic_set_gain_steps(changed, steps);
        sync_gain_mbox();
    }
}

/* The step for a wanted gain. On the N3 it holds the factory trim (n3_lna_choose()); on the Goggles 3 rfic.c adds that. */
static uint8_t gain_step(uint32_t ant, int32_t db)
{
#if defined(S2_BOARD_N3)
    return fpvos_l1c_gain_db_to_step(db, (int32_t)g_rx_gain_trim[ant]);
#else
    (void)ant;
    return fpvos_l1c_gain_db_to_step(db, 0);
#endif
}

static enum fpvos_l1c_status handle_tune(uint32_t freq_arg, uint32_t mode_arg, int32_t gain_arg)
{
    /* Accept either Band-4 nf (< 0x10000, e.g. 0x0a5d = 5839 MHz) or center frequency in kHz. */
    uint32_t lo_khz, nf, freq_mhz;
    if (freq_arg < 0x10000u) {
        nf = freq_arg;
        if (nf < FPVOS_L1C_BAND4_NF_MIN || nf > FPVOS_L1C_BAND4_NF_MAX) return FPVOS_L1C_BAD_ARG;
        freq_mhz = nf + 3186u;
        lo_khz   = freq_mhz * 1000u + 500u; /* matches stock Band-4 +500 kHz LO grid */
    } else {
        lo_khz = freq_arg;
        if (lo_khz < FPVOS_L1C_BAND4_LO_MIN_KHZ || lo_khz > FPVOS_L1C_BAND4_LO_MAX_KHZ) {
            return FPVOS_L1C_BAD_ARG;
        }
        freq_mhz = lo_khz / 1000u;
        nf = (freq_mhz >= 3186u) ? (freq_mhz - 3186u) : FPVOS_L1C_BAND4_NF_MIN;
    }

    uint32_t ant_mask  = mode_arg & 0x0fu;
    if (ant_mask == 0u) ant_mask = 0x03u; /* default ANT0+ANT1 16-bit */
    uint32_t rate_mode  = (mode_arg >> 8) & 0x0fu;
    uint32_t want_door2 = (mode_arg & FPVOS_L1C_FLAG_DOOR2) ? 1u : 0u;
    g_rx_door2_long = (mode_arg & FPVOS_L1C_FLAG_LONG) ? 1u : 0u;
    struct fpvos_l1c_rxdfe_cfg rcfg;
    if (fpvos_l1c_rate_params(rate_mode, &rcfg) != 0) return FPVOS_L1C_BAD_ARG;

    uint32_t pll_words[4];
    if (fpvos_l1c_band4_pll(lo_khz, g_mbox.ref_trim, (uint32_t *)0, (uint32_t *)0, pll_words) != 0) {
        return FPVOS_L1C_BAD_ARG;
    }

    /* Load factory amt.bin Band 4 trims (LNA-ON and LNA-BYPASS) from SHARERAM 0x73005000 if available. */
#if defined(S2_BOARD_N3)
    int8_t trims[4];
    if (fpvos_l1c_parse_amt_trims((const volatile uint8_t *)(uintptr_t)AMT_SHM_BASE, freq_mhz, trims)) {
        rfic_set_rx_trim(trims);
        for (unsigned a = 0u; a < 4u; a++) g_mbox.rx_trim[a] = trims[a];
        (void)fpvos_l1c_parse_amt_trims_lna((const volatile uint8_t *)(uintptr_t)AMT_SHM_BASE, freq_mhz, 1, trims);
        rfic_set_lna_byp_trim(trims);
    }
#else
    int8_t tr_on[6], tr_byp[6];
    if (fpvos_l1c_parse_amt_trims_n((const volatile uint8_t *)(uintptr_t)AMT_SHM_BASE, freq_mhz, 0, 6u, tr_on)) {
        if (!fpvos_l1c_parse_amt_trims_n((const volatile uint8_t *)(uintptr_t)AMT_SHM_BASE, freq_mhz, 1, 6u, tr_byp)) {
            for (unsigned a = 0u; a < 6u; a++) tr_byp[a] = 0;
        }
        rfic_set_rx_trim6(tr_on, tr_byp);
        for (unsigned a = 0u; a < 4u; a++) g_mbox.rx_trim[a] = g_rx_gain_trim[a];
    }
#endif

    int auto_gain = (gain_arg == FPVOS_L1C_GAIN_KEEP || gain_arg == FPVOS_L1C_GAIN_STAY || gain_arg == FPVOS_L1C_GAIN_DB_MAX);
    uint8_t steps[4];
    /* An antenna that was off has no step of its own: it takes the least gain of those that were on, not the most there is */
    uint8_t was_on = 0u;
    for (unsigned a = 0u; a < 4u; a++) if ((g_mbox.ant_mask >> a & 1u) && g_gain_idx[a] > was_on) was_on = g_gain_idx[a];
    for (unsigned a = 0u; a < 4u; a++) {
        if ((gain_arg == FPVOS_L1C_GAIN_KEEP || gain_arg == FPVOS_L1C_GAIN_STAY) && g_has_tuned) {
            steps[a] = (g_mbox.ant_mask >> a & 1u) ? g_gain_idx[a] : was_on;
        } else {
            /* Start mid-range (+25 dB) under pre-lock AGC so near-field never clips on ms 0.
             * Trim and FEM LNA bypass compensation are applied inside rfic_tune_port(). */
            int32_t db = auto_gain ? 25 : gain_arg;
            steps[a] = gain_step(a, db);
        }
    }

    /* Wait for any active TX burst to finish cleanly before retuning RFIC. */
    if (g_tx_active) tx_force_safe_off();

    uint32_t expect_d2 = (want_door2 && ant_mask == 0x0fu && fpvos_l1c_door2_rate(rate_mode)) ? 1u : 0u;
    int fast_retune = (g_mbox.state == FPVOS_L1C_STATE_RUNNING &&
                       ant_mask == g_mbox.ant_mask &&
                       rate_mode == g_mbox.rate_mode &&
                       expect_d2 == g_mbox.door2_en &&
                       (!expect_d2 || g_rx_door2_words == ((g_rx_door2_long && rate_mode == FPVOS_L1C_RATE_44M8) ? DOOR2_RING_LONG : DOOR2_RING_WORDS)) &&
                       rcfg.lpf_mult == g_cur_lpf_mult);

    /* Run live per-port MEASURE_RC once on first tune (after AP has booted, keeping cold boot <30 ms). */
    if (!g_port_rc_valid && g_mbox.afe_locked) {
        uint32_t rc0 = 16u, rc1 = 16u;
        if (rfic_measure_rc_port(0u, &rc0) == FPVOS_L1C_OK) g_mbox.rc_port[0] = rc0;
        if (rfic_measure_rc_port(1u, &rc1) == FPVOS_L1C_OK) g_mbox.rc_port[1] = rc1;
        g_mbox.rc_valid_mask = g_port_rc_valid;
    }

    uint32_t rf_chk[2] = { 0u, 0u };
    if (!fast_retune && g_mbox.state == FPVOS_L1C_STATE_RUNNING) {
        rxdfe_stop();
    }

    enum fpvos_l1c_status st = rfic_start_band4(ant_mask, nf, pll_words, rcfg.lpf_mult, steps, rf_chk);
    g_mbox.rf_reg_check[0] = rf_chk[0];
    g_mbox.rf_reg_check[1] = rf_chk[1];
    if (st != FPVOS_L1C_OK) return st;

    if (!fast_retune) {
        rxdfe_start_modem_timer();
#if RF_TX_BUILT
        if (!g_tx_inited) g_mbox.txdfe2_id = txdfe2_init();
#endif
        st = rxdfe_start(ant_mask, rate_mode, g_mbox.nco_step, 0u, want_door2);
        if (st != FPVOS_L1C_OK) {
            rfic_stop_all(ant_mask);
            return st;
        }
        g_prev_sf = (bb_timer_read() >> 20) & 0x3ffu;
    }

    uint32_t bw_hi = (rate_mode >= FPVOS_L1C_RATE_22M4) ? (5u << 16) : (4u << 16);
    g_cur_lpf_mult        = rcfg.lpf_mult;
    g_has_tuned           = 1;
    g_mbox.cur_nf         = bw_hi | nf;
    g_mbox.center_khz     = lo_khz;
    g_mbox.ant_mask       = ant_mask;
    g_mbox.rate_mode      = rate_mode;
    g_mbox.resampler_step    = g_rx_resamp_step;
    g_mbox.ring_base         = g_rx_ring_base;
    g_mbox.ring_len          = g_rx_ring_len;
    g_mbox.door2_en          = g_rx_door2_en;
    g_mbox.door2_lane_stride = g_rx_door2_en ? DOOR2_LANE_STRIDE : 0u;
    g_mbox.door2_ring_words  = g_rx_door2_en ? g_rx_door2_words : 0u;
    g_mbox.door2_wr0         = g_rx_door2_en ? g_rx_door2_wr0 : 0u;
    g_mbox.state             = FPVOS_L1C_STATE_RUNNING;
    if (gain_arg != FPVOS_L1C_GAIN_STAY) agc_reset(auto_gain);
    sync_gain_mbox();
    /* Re-solve TX power & resonator/LPF for the new frequency so a channel change
     * can never inherit an old channel's gain or transmit on a forbidden channel. */
#if RF_TX_BUILT
    tx_pwr_recheck_on_retune(lo_khz, &g_tx_tlm);
#endif

    /* Mirror into SHARERAM L1C_SHM telemetry so existing diagnostics work identically. */
    volatile uint32_t *shm = (volatile uint32_t *)(uintptr_t)L1C_CTRL_SHM_ADDR;
    shm[4]  = L1C_STAT_MAGIC_W;
    shm[30]++; /* rxdfe_calls */
    shm[31] = (rate_mode >= FPVOS_L1C_RATE_22M4) ? 0x0504u : 0x0404u;
    shm[32] = rcfg.d7;
    shm[33]++; /* rxdfe_forced */
    cm7_dsb();
    return FPVOS_L1C_OK;
}

/* The link goes to another channel: some 1.4 ms, between two bursts. Samples keep coming meanwhile. */
static void hop_poll(void)
{
    const uint32_t seq = g_hop.seq;
    if (seq == g_hop.done || g_tx_active) return;
    cm7_dmb();
    const uint32_t from = fpvos_sched_lin(bb_timer_read()), late = fpvos_sched_sub(from, g_hop.at);
    if (late >= FPVOS_SCHED_WRAP / 2u) return;
    g_hop.status = handle_tune(g_hop.nf, g_mbox.ant_mask | g_mbox.rate_mode << 8 | (g_mbox.door2_en ? FPVOS_L1C_FLAG_DOOR2 : 0u) | (g_rx_door2_long ? FPVOS_L1C_FLAG_LONG : 0u), FPVOS_L1C_GAIN_STAY);
    g_hop.took = fpvos_sched_sub(fpvos_sched_lin(bb_timer_read()), from);
    g_hop.late = late;
    cm7_dmb();
    g_hop.done = seq;
    cm7_dsb();
}

static uint32_t dispatch_cmd(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2)
{
    switch (op) {
    case FPVOS_L1C_CMD_QUERY:
        return FPVOS_L1C_OK;

    case FPVOS_L1C_CMD_MEASURE_RC: {
        if (a0 > 2u || (int32_t)a1 < -10000000 || (int32_t)a1 > 10000000) return FPVOS_L1C_BAD_ARG;
        g_mbox.ref_trim = (int32_t)a1;
        if (a0 == 2u) {
            uint32_t rc0 = 16u, rc1 = 16u;
            enum fpvos_l1c_status s0 = rfic_measure_rc_port(0u, &rc0);
            enum fpvos_l1c_status s1 = rfic_measure_rc_port(1u, &rc1);
            if (s0 == FPVOS_L1C_OK) g_mbox.rc_port[0] = rc0;
            if (s1 == FPVOS_L1C_OK) g_mbox.rc_port[1] = rc1;
            g_mbox.rc_valid_mask = g_port_rc_valid;
            return (s0 != FPVOS_L1C_OK) ? s0 : s1;
        }
        uint32_t rc = 16u;
        enum fpvos_l1c_status st = rfic_measure_rc_port(a0, &rc);
        if (st == FPVOS_L1C_OK) {
            g_mbox.rc_port[a0]   = rc;
            g_mbox.rc_valid_mask = g_port_rc_valid;
        }
        return st;
    }

    case FPVOS_L1C_CMD_SET_TRIM: {
        int8_t tr[4];
        for (unsigned a = 0u; a < 4u; a++) {
            tr[a] = (int8_t)((a0 >> (a << 3)) & 0xffu);
            g_mbox.rx_trim[a] = tr[a];
        }
        rfic_set_rx_trim(tr);
        if ((int32_t)a1 >= -10000000 && (int32_t)a1 <= 10000000) g_mbox.ref_trim = (int32_t)a1;
        return FPVOS_L1C_OK;
    }

    case FPVOS_L1C_CMD_TUNE:
        return handle_tune(a0, a1, (int32_t)a2);

    case FPVOS_L1C_CMD_SET_RATE: {
        if (g_mbox.state != FPVOS_L1C_STATE_RUNNING) return FPVOS_L1C_NOT_RUNNING;
        struct fpvos_l1c_rxdfe_cfg rcfg;
        if (fpvos_l1c_rate_params(a0, &rcfg) != 0) return FPVOS_L1C_BAD_ARG;
        uint32_t new_mask   = (a1 & 0x0fu) ? (a1 & 0x0fu) : g_mbox.ant_mask;
        uint32_t want_door2 = (a1 & FPVOS_L1C_FLAG_DOOR2) ? 1u : 0u;
        g_rx_door2_long = (a1 & FPVOS_L1C_FLAG_LONG) ? 1u : 0u;
        if (new_mask != g_mbox.ant_mask) {
            return handle_tune(g_mbox.center_khz,
                               new_mask | (a0 << 8) | (a1 & (FPVOS_L1C_FLAG_DOOR2 | FPVOS_L1C_FLAG_LONG)),
                               FPVOS_L1C_GAIN_KEEP);
        }
        if (rcfg.lpf_mult != g_cur_lpf_mult) {
            enum fpvos_l1c_status st = rfic_set_lpf(rcfg.lpf_mult, g_mbox.lpf_check);
            if (st != FPVOS_L1C_OK) return st;
            g_cur_lpf_mult = rcfg.lpf_mult;
        }
        rxdfe_switch_rate_live(a0, a2, want_door2);
        if (g_agc_auto) agc_reset(1);
        g_mbox.rate_mode         = a0;
        g_mbox.resampler_step    = g_rx_resamp_step;
        g_mbox.ring_len          = g_rx_ring_len;
        g_mbox.door2_en          = g_rx_door2_en;
        g_mbox.door2_lane_stride = g_rx_door2_en ? DOOR2_LANE_STRIDE : 0u;
        g_mbox.door2_ring_words  = g_rx_door2_en ? g_rx_door2_words : 0u;
        g_mbox.door2_wr0         = g_rx_door2_en ? g_rx_door2_wr0 : 0u;
        volatile uint32_t *shm = (volatile uint32_t *)(uintptr_t)L1C_CTRL_SHM_ADDR;
        shm[30]++;
        shm[32] = rcfg.d7;
        return FPVOS_L1C_OK;
    }

    case FPVOS_L1C_CMD_SET_LPF: {
        if (g_mbox.state != FPVOS_L1C_STATE_RUNNING) return FPVOS_L1C_NOT_RUNNING;
        if ((a0 & ~FPVOS_L1C_LPF_ADC_OPEN) < 0x4000u || (a0 & ~FPVOS_L1C_LPF_ADC_OPEN) > 0x40000u) return FPVOS_L1C_BAD_ARG;
        enum fpvos_l1c_status st = rfic_set_lpf(a0, g_mbox.lpf_check);
        if (st == FPVOS_L1C_OK) g_cur_lpf_mult = a0;
        return st;
    }

    case FPVOS_L1C_CMD_SET_GAIN_DB: {
        if (g_mbox.state != FPVOS_L1C_STATE_RUNNING) return FPVOS_L1C_NOT_RUNNING;
        agc_reset(0);
        uint32_t mask = a0 ? (a0 & 0x0fu) : g_mbox.ant_mask;
        int32_t db[4] = {
            (int16_t)(a1 & 0xffffu), (int16_t)((a1 >> 16) & 0xffffu),
            (int16_t)(a2 & 0xffffu), (int16_t)((a2 >> 16) & 0xffffu),
        };
        uint8_t steps[4];
        for (unsigned a = 0u; a < 4u; a++) {
            steps[a] = fpvos_l1c_gain_db_to_step(db[a], 0);
        }
        enum fpvos_l1c_status st = rfic_set_gain_steps(mask, steps);
        sync_gain_mbox();
        return st;
    }

    case FPVOS_L1C_CMD_SET_GAIN_STEPS: {
        if (g_mbox.state != FPVOS_L1C_STATE_RUNNING) return FPVOS_L1C_NOT_RUNNING;
        agc_reset(0);
        uint32_t mask = a0 ? (a0 & 0x0fu) : g_mbox.ant_mask;
        uint8_t steps[4];
        for (unsigned a = 0u; a < 4u; a++) steps[a] = (uint8_t)((a1 >> (a << 3)) & 0xffu);
        enum fpvos_l1c_status st = rfic_set_gain_steps(mask, steps);
        sync_gain_mbox();
        return st;
    }

    case FPVOS_L1C_CMD_SET_NCO:
        if (g_mbox.state != FPVOS_L1C_STATE_RUNNING) return FPVOS_L1C_NOT_RUNNING;
        g_mbox.nco_step = a0;
        rxdfe_set_nco(a0);
        return FPVOS_L1C_OK;

    case FPVOS_L1C_CMD_CAL_DCOC: {
        if (g_mbox.state != FPVOS_L1C_STATE_RUNNING) return FPVOS_L1C_NOT_RUNNING;
        uint32_t mask = a0 ? (a0 & 0x0fu) : g_mbox.ant_mask;
        uint32_t vm = 0u, br = 0u, ar = 0u;
        enum fpvos_l1c_status st = rfic_cal_dcoc(mask, a1, &vm, &br, &ar);
        if (st == FPVOS_L1C_OK) {
            g_mbox.dcoc_valid_mask = vm;
            g_mbox.dcoc_before_rms = br;
            g_mbox.dcoc_after_rms  = ar;
        }
        return st;
    }

    case FPVOS_L1C_CMD_STOP: {
        struct fpvos_sched *sc = (struct fpvos_sched *)(uintptr_t)FPVOS_SCHED_BASE;
        sc->enable = 0u;
        tx_force_safe_off();
        if (g_mbox.state == FPVOS_L1C_STATE_RUNNING) {
            rxdfe_stop();
            rfic_stop_all(g_mbox.ant_mask);
        }
        g_mbox.state = FPVOS_L1C_STATE_IDLE;
        return FPVOS_L1C_OK;
    }

#if RF_TX_BUILT
    case FPVOS_L1C_CMD_TX_PWR_INIT:
        return tx_pwr_init(a0, (int32_t)a1, &g_tx_tlm);

    case FPVOS_L1C_CMD_TX_PWR_SET: {
        uint32_t fkhz = a0 ? a0 : g_mbox.center_khz;
        return tx_pwr_set(fkhz, a1, a2, &g_tx_tlm);
    }

    case FPVOS_L1C_CMD_TX_CAL_SET:
        return tx_cal_set(a0, a1, a2, &g_tx_tlm);

    case FPVOS_L1C_CMD_TX_LOOPBACK:
        return tx_run_loopback(a0, a1, a2, &g_mbox, &g_tx_tlm);
#endif

    case FPVOS_L1C_CMD_SET_ANT_SW: {
#if defined(S2_BOARD_N3)
#if RF_TX_BUILT
        /* No antenna switches: only which of the two transmits, and with what power. */
        if (!(a0 & 0x100u) || !(a1 & 0x08u) || (a1 & ~0x18u) != 0u || a2 != 0u) return FPVOS_L1C_BAD_CMD;
        return tx_route_set(g_mbox.center_khz, (uint8_t)((a0 >> 12) & 0x0fu), (uint8_t)((a0 >> 16) & 0x0fu),
                            (a1 & 0x10u) != 0u, (int8_t)((a0 >> 24) & 0xffu), &g_tx_tlm);
#else
        return FPVOS_L1C_BAD_CMD;
#endif
#else
        if (g_tx_active) return FPVOS_L1C_TX_REJECTED;
        if (!(a0 & 0x100u)) {
            uint32_t b2 = a0 & 0x3fu; /* bits[5:0] only; never touch RFIC reset pins 22/23 (0xc0) */
            g_fem_rx_b2 = b2;
            rfic_sync_lane_trims_from_b2();
            for (unsigned a = 0u; a < 4u; a++) g_mbox.rx_trim[a] = g_rx_gain_trim[a];
            if ((a1 & 1u) && g_mbox.state == FPVOS_L1C_STATE_RUNNING) {
                uint32_t cur = S2_REG32(RF_GPIO_BANK2);
                S2_REG32(RF_GPIO_BANK2) = (cur & ~0x3fu) | b2;
                cm7_dsb();
                if (!(a1 & 0x04u) && !(a2 & 0x80000000u) && (g_mbox.ant_mask & 0x0cu)) {
                    (void)rfic_set_gain_steps(g_mbox.ant_mask & 0x0cu, g_gain_idx);
                }
            }
        }
        if ((a1 & 0x04u) && g_mbox.state == FPVOS_L1C_STATE_RUNNING) {
            /* Atomic per-lane gain step update alongside SPDT switch (zero AGC transient). */
            agc_reset(0);
            uint32_t mask = (a1 >> 8) & 0x0fu;
            if (!mask) mask = g_mbox.ant_mask & 0x0cu;
            uint8_t steps[4];
            for (unsigned a = 0u; a < 4u; a++) steps[a] = (uint8_t)((a2 >> (a << 3)) & 0xffu);
            (void)rfic_set_gain_steps(mask, steps);
        } else if ((a2 & 0x80000000u) && g_mbox.state == FPVOS_L1C_STATE_RUNNING) {
            agc_reset(0);
            uint8_t stp = (uint8_t)(a2 & 0x3fu);
            uint8_t steps[4] = { stp, stp, stp, stp };
            (void)rfic_set_gain_steps(g_mbox.ant_mask, steps);
        }
        enum fpvos_l1c_status st = FPVOS_L1C_OK;
        if (a1 & 0x08u) {
            uint8_t tx_cm  = (uint8_t)((a0 >> 12) & 0x0fu);
            uint8_t tx_b2  = (uint8_t)((a0 >> 16) & 0x0fu);
            int8_t  tx_pwr = (int8_t)((a0 >> 24) & 0xffu);
            st = tx_route_set(g_mbox.center_khz, tx_cm, tx_b2, (a1 & 0x10u) != 0u, tx_pwr, &g_tx_tlm);
        }
        if ((a1 & 2u) && g_mbox.state == FPVOS_L1C_STATE_RUNNING) {
            rxdfe_measure_power(g_mbox.rx_power);
        }
        sync_gain_mbox();
        return st;
#endif
    }

    default:
        return FPVOS_L1C_BAD_CMD;
    }
}

void HardFault_Handler(void)
{
#if !defined(S2_BOARD_N3)
    /* Unconditionally power off external PA and TX DAC on any fault before halting. */
    S2_REG32(RF_GPIO_BANK1) = 0u;
#endif
#if RF_TX_BUILT
    afe_tx2_power(0u);
    if (g_rx_timer_started) seq0_halt();
#if defined(S2_BOARD_N3)
    if (g_fem_rx_b1) S2_REG32(RF_GPIO_BANK1) = g_fem_rx_b1;
#endif
#endif
    g_mbox.fault_cfsr = S2_REG32(CM7_SCB_CFSR);
    g_mbox.fault_hfsr = S2_REG32(CM7_SCB_HFSR);
    g_mbox.state      = FPVOS_L1C_STATE_FAULT;
    cm7_dsb();
#if RF_TX_BUILT
    rfic_emergency_tx_off(); /* the halted program can no longer turn the chip's TX off itself */
#endif
    for (;;) cm7_wfi();
}

int main(void)
{
    clear_mbox();
    rfic_init_fem_defaults();
    g_mbox.version    = FPVOS_L1C_VERSION;
    g_mbox.rc_port[0] = 16u;
    g_mbox.rc_port[1] = 16u;

    /* Cold-boot AFE 247 MHz PLL + 4x RX ADC + 819 MHz DSP PLL + RF GPIO reset
     * (matches silicon-verified l1c_ofdm.c cold boot; MEASURE_RC/BB_TIMER_0/TXDFE2 run on first TUNE). */
    g_mbox.afe_locked = (uint32_t)rfic_init_afe_clocks();
#if !defined(S2_BOARD_N3)
    tx_read_temps(0);
    tx_publish_tlm(&g_tx_tlm);
#elif RF_TX_BUILT
    tx_read_temps(0); /* nothing is published yet, so the cutoff stands until the sensors are read */
#endif

    cm7_dmb();
    g_mbox.magic = FPVOS_L1C_MAGIC;
    cm7_dsb();

    volatile uint32_t *shm = (volatile uint32_t *)(uintptr_t)L1C_CTRL_SHM_ADDR;
    for (;;) {
        g_mbox.heartbeat++;

        /* 1. Exact 1 kHz BB_TIMER_0 subframe tick + TX completion once modem timer is active.
         * Calling bb_timer_read() every loop iteration also keeps 0x52000028/2c continuously
         * refreshed for AP (ap_fpvos.c ring_watch / dsp_boot / rxgain_service). */
        if (g_rx_timer_started) {
            uint32_t cur_sf = (bb_timer_read() >> 20) & 0x3ffu;
            if (cur_sf != g_prev_sf) {
                g_prev_sf = cur_sf;
                uint32_t tx_touched = (g_tx_active || g_tx_seen_in_ms) ? 1u : 0u;
                if (tx_touched) {
                    for (unsigned a = 0u; a < 4u; a++) g_mbox.rx_power[a] = 0u;
                    g_tx_seen_in_ms = g_tx_active ? 1u : 0u;
                }
                tx_on_1khz_tick(&g_mbox, &g_tx_tlm);
                if (g_mbox.state == FPVOS_L1C_STATE_RUNNING && !tx_touched) {
                    rxdfe_read_hw_telemetry(g_mbox.hw_power, g_mbox.hw_clip);
                }
                /* Only read IQ_RING on L1C every 8 ms during initial pre-lock AGC (g_agc_auto != 0).
                 * Once AP takes gain control (g_agc_auto == 0), L1C makes zero IQ_RING reads so
                 * DUMP_DMA has zero SHARERAM arbiter contention. */
                if (g_agc_auto && g_mbox.state == FPVOS_L1C_STATE_RUNNING &&
                    !tx_touched && (cur_sf & 7u) == 0u) {
                    rxdfe_measure_power(g_mbox.rx_power);
                    agc_on_8ms_tick();
                }
            }
            tx_poll_completion(&g_mbox);
        }

        /* 3. Keep RXDFE descriptor ring fed & watch ap_fpvos.c's L1C_SHM->rx_rate2 toggle. */
        if (g_mbox.state == FPVOS_L1C_STATE_RUNNING) {
            uint32_t done[4], cur = 0u;
            rxdfe_poll(done, &cur);
            for (unsigned a = 0u; a < 4u; a++) g_mbox.rxdfe_done[a] = done[a];
            g_mbox.dma_cursor = cur;

            /* Watch AP bridge's rx_rate2 (0x733f8190): FIQ1 -> 11.2 MS/s once our DSP runs! */
            uint32_t want_fast = (shm[36] == FIQ_MAGIC_WORD) ? 1u : 0u;
            /* The change replaces the sequencer's program: not under a burst, whose end turns TX off. */
            const int rate_hold = g_tx_active != 0u;
            if (rate_hold) {
                /* next pass */
            } else if (want_fast && g_mbox.rate_mode == FPVOS_L1C_RATE_15M36) {
                rxdfe_switch_rate_live(FPVOS_L1C_RATE_11M2, 0u, g_rx_door2_en);
                if (g_agc_auto) agc_reset(1);
                g_mbox.rate_mode         = FPVOS_L1C_RATE_11M2;
                g_mbox.resampler_step    = g_rx_resamp_step;
                g_mbox.ring_len          = g_rx_ring_len;
                g_mbox.door2_en          = g_rx_door2_en;
                g_mbox.door2_lane_stride = g_rx_door2_en ? DOOR2_LANE_STRIDE : 0u;
                g_mbox.door2_ring_words  = g_rx_door2_en ? g_rx_door2_words : 0u;
                g_mbox.door2_wr0         = g_rx_door2_en ? g_rx_door2_wr0 : 0u;
            } else if (!want_fast && g_mbox.rate_mode == FPVOS_L1C_RATE_11M2) {
                rxdfe_switch_rate_live(FPVOS_L1C_RATE_15M36, 0u, 0u);
                if (g_agc_auto) agc_reset(1);
                g_mbox.rate_mode         = FPVOS_L1C_RATE_15M36;
                g_mbox.resampler_step    = g_rx_resamp_step;
                g_mbox.ring_len          = g_rx_ring_len;
                g_mbox.door2_en          = g_rx_door2_en;
                g_mbox.door2_lane_stride = g_rx_door2_en ? DOOR2_LANE_STRIDE : 0u;
                g_mbox.door2_ring_words  = g_rx_door2_en ? g_rx_door2_words : 0u;
                g_mbox.door2_wr0         = g_rx_door2_en ? g_rx_door2_wr0 : 0u;
            }

            /* Optional FIQ1 ring publisher for non-ring bench commands (`tx-cal`). */
            if (shm[0] == FIQ_MAGIC_WORD) rxdfe_publish_fiq1(shm, g_mbox.rx_power);

            /* 4. Timed TDD TX bursts (one-shot RFC1 or autonomous fpvos_sched). */
            tx_poll_oneshot(&g_mbox);
            hop_poll();
            tx_poll_sched(&g_mbox, &g_hop);
        }

        /* 5. Poll AP -> L1C control mailbox (defer RF/sequencer ops while a TX burst is in flight). */
        uint32_t seq = g_mbox.req_seq;
        if (seq == 0u || seq == g_mbox.rsp_seq) continue;

        cm7_dmb();
        uint32_t op = g_mbox.req_op;
        if (g_tx_active && op != FPVOS_L1C_CMD_STOP && op != FPVOS_L1C_CMD_QUERY) continue;
        uint32_t a0 = g_mbox.req_args[0];
        uint32_t a1 = g_mbox.req_args[1];
        uint32_t a2 = g_mbox.req_args[2];
        cm7_dmb();
        if (g_mbox.req_seq != seq) continue;

        g_mbox.rsp_status = dispatch_cmd(op, a0, a1, a2);
        cm7_dmb();
        g_mbox.rsp_seq = seq;
        cm7_dsb();
    }
}
