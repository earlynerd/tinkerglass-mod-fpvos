/*
 * fpvos_l1c_lite_test.c — Host unit tests for standalone L1C Band 4 PLL/RF/LPF,
 * RXDFE rate & dump-tag configuration, amt.bin trim decoding, TXDFE2 flush builder,
 * standalone RFC sanitizer, and TX safety gates (include/fpvos_l1c_lite.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "ar8030_tx.h"
#include "fpvos_l1c_lite.h"
#include "open8030_mac.h"
#include "tg_fpvos_contract.h"

_Static_assert((uint32_t)TG_S2DSP_L1C_ITCM_GLOBAL == 0x71000000u, "l1c_itcm_global");
_Static_assert((uint32_t)TG_S2DSP_L1C_DTCM_GLOBAL == FPVOS_L1C_MBOX_GLOBAL, "l1c_dtcm_global");
_Static_assert((uint32_t)TG_S2DSP_L1C_LITE_MAGIC == FPVOS_L1C_MAGIC, "l1c_lite_magic");
_Static_assert((uint32_t)TG_S2DSP_IQ_RING_BASE == 0x732f0000u, "iq_ring_base");
_Static_assert((uint32_t)TG_S2DSP_AMT_SHM_BASE == 0x73005000u, "amt_shm_base");
_Static_assert((uint32_t)TG_S2DSP_MDM_SEQ0_CTRL == 0x52000800u, "mdm_seq0_ctrl");
_Static_assert((uint32_t)TG_S2DSP_MDM_SEQ0_RAM == 0x5200d000u, "mdm_seq0_ram");
_Static_assert((uint32_t)TG_S2DSP_MDM_SEQ0_SPI == 0x5200d800u, "mdm_seq0_spi");
_Static_assert((uint32_t)TG_S2DSP_L1C_SYS_GATE0 == 0x4000107cu, "l1c_sys_gate0");
_Static_assert((uint32_t)TG_S2DSP_L1C_SYS_GATE1 == 0x40001080u, "l1c_sys_gate1");
_Static_assert((uint32_t)TG_S2DSP_L1C_RST_CLR == 0x50013138u, "l1c_rst_clr");
_Static_assert((uint32_t)TG_S2DSP_L1C_RST_SET == 0x5001313cu, "l1c_rst_set");
_Static_assert((uint32_t)TG_S2DSP_L1C_RST_STAT == 0x50013140u, "l1c_rst_stat");
_Static_assert((uint32_t)TG_S2DSP_L1C_LITE_RFC_LATENCY_TICKS == 40u, "l1c_lite_rfc_latency_ticks");

static int g_fail;
#define CHECK(c)                                                                  \
    do {                                                                          \
        if (!(c)) {                                                               \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
            g_fail++;                                                             \
        }                                                                         \
    } while (0)

static void test_band4_pll_all_channels(void) {
    /* Reference fixture from stock L1C disassembly: R8 = 5917.5 MHz, ref_trim = 0 -> div=49, frac=0x1989cb. */
    uint32_t div = 0u, frac = 0u, w[4] = { 0 };
    CHECK(fpvos_l1c_band4_pll(5917500u, 0, &div, &frac, w) == 0);
    CHECK(div == 49u && frac == 0x1989cbu);
    CHECK(w[0] == 0x0731u && w[1] == 0x0664u && w[2] == 0x0589u && w[3] == 0x04cbu);

    /* All 42 fpvOS channels (5470..5970 MHz) must lock with valid Band 4 PLL + RF cal tables. */
    uint32_t checked = 0u;
    for (uint8_t ch = 0u; ch < OPEN8030_CHANNEL_COUNT; ch++) {
        uint32_t freq_khz = open8030_channel_freq_khz(ch);
        if (freq_khz < 5470000u || freq_khz > 5969000u) continue;
        uint32_t lo_khz = freq_khz + 500u;
        uint32_t nf = (freq_khz / 1000u) - 3186u;
        CHECK(nf >= FPVOS_L1C_BAND4_NF_MIN && nf <= FPVOS_L1C_BAND4_NF_MAX);
        CHECK(fpvos_l1c_band4_pll(lo_khz, 0, &div, &frac, w) == 0);
        CHECK(div >= 40u && div <= 60u && (frac & 1u) == 1u && frac < FPVOS_L1C_PLL_FRAC_ONE);
        CHECK((w[0] >> 8) == 0x07u && (w[1] >> 8) == 0x06u &&
              (w[2] >> 8) == 0x05u && (w[3] >> 8) == 0x04u);
        struct fpvos_band4_rf_cal rf = fpvos_l1c_band4_rf_lookup(nf);
        CHECK(rf.b1_40 >= 0x04u && rf.b1_40 <= 0x0eu);
        CHECK(rf.lna_5g >= 0x03u && rf.lna_5g <= 0x10u);
        uint8_t b1_46 = fpvos_l1c_band4_b1_46(nf);
        CHECK((b1_46 & 0x80u) == 0x80u);
        checked++;
    }
    CHECK(checked == 14u);

    /* Dense sweep across the entire 5470..5969 MHz Band 4 span (every 10 MHz) */
    for (uint32_t mhz = 5470u; mhz <= 5960u; mhz += 10u) {
        uint32_t lo_khz = mhz * 1000u + 500u;
        uint32_t nf = mhz - 3186u;
        CHECK(fpvos_l1c_band4_pll(lo_khz, 0, &div, &frac, w) == 0);
        CHECK(div >= 40u && div <= 60u && (frac & 1u) == 1u);
        struct fpvos_band4_rf_cal rf = fpvos_l1c_band4_rf_lookup(nf);
        CHECK(rf.b1_40 >= 0x04u && rf.b1_40 <= 0x0eu);
    }

    /* Out-of-band frequencies must be rejected. */
    CHECK(fpvos_l1c_band4_pll(5400000u, 0, &div, &frac, w) != 0);
    CHECK(fpvos_l1c_band4_pll(6000000u, 0, &div, &frac, w) != 0);
}

static void test_gain_and_amt_trims(void) {
    CHECK(fpvos_l1c_gain_lut_byte(0u) == 0x16u);
    CHECK(fpvos_l1c_gain_lut_byte(16u) == 0x06u);
    CHECK(fpvos_l1c_gain_lut_byte(17u) == 0x28u);
    CHECK(fpvos_l1c_gain_lut_byte(43u) == 0x80u);
    CHECK(fpvos_l1c_gain_lut_byte(99u) == 0x80u);

    CHECK(fpvos_l1c_gain_db_to_step(45, 0) == 0u);
    CHECK(fpvos_l1c_gain_db_to_step(-41, 0) == 43u);
    CHECK(fpvos_l1c_gain_db_to_step(45, -5) == 0u);
    CHECK(fpvos_l1c_gain_db_to_step(45, 3) == 3u);

    /* RC-calibrated analog LPF cap matches live-verified 33 MHz wideband (rc=16 -> ~0x74? Check range). */
    for (uint32_t rc = 0u; rc <= 31u; rc++) {
        uint32_t c20 = fpvos_l1c_lpf_cap(rc, FPVOS_L1C_LPF_MULT_20M);
        uint32_t c33 = fpvos_l1c_lpf_cap(rc, FPVOS_L1C_LPF_MULT_33M);
        CHECK(c20 >= 48u && c20 <= 255u);
        CHECK(c33 >= 48u && c33 <= 255u);
        CHECK(c33 <= c20); /* wider bandwidth -> smaller cap code */
    }

    /* amt.bin payload parsing (blank -> 0; populated -> clamped [-12..+12]). */
    uint8_t amt[0x700];
    int8_t tr[4];
    memset(amt, 0, sizeof amt);
    CHECK(fpvos_l1c_parse_amt_trims(amt, 5839u, tr) == 0);
    CHECK(tr[0] == 0 && tr[1] == 0 && tr[2] == 0 && tr[3] == 0);

    amt[0x7cu] = 20u; amt[0x7du] = 20u; amt[0x7eu] = 10u; amt[0x7fu] = 20u;
    /* 5839 MHz -> df = 114: step 20 -> idx = (114/20)*2 + 1 = 11; step 10 -> idx = 11 */
    amt[0x608u + 0u * 30u + 11u * 2u] = (uint8_t)(int8_t)(-3);
    amt[0x608u + 1u * 30u + 11u * 2u] = (uint8_t)(int8_t)(4);
    amt[0x608u + 2u * 30u + 11u * 2u] = (uint8_t)(int8_t)(25);  /* clamp -> +12 */
    amt[0x608u + 3u * 30u + 11u * 2u] = (uint8_t)(int8_t)(-30); /* clamp -> -12 */
    CHECK(fpvos_l1c_parse_amt_trims(amt, 5839u, tr) == 1);
    CHECK(tr[0] == -3 && tr[1] == 4 && tr[2] == 12 && tr[3] == -12);
}

static void test_rxdfe_rates_and_tags(void) {
    struct fpvos_l1c_rxdfe_cfg rc;
    /* 15.36 MS/s (/16 HBF = 0x1f00, ChFIR bypassed, HW DCOC ON) */
    CHECK(fpvos_l1c_rate_params(FPVOS_L1C_RATE_15M36, &rc) == 0);
    CHECK(rc.d6 == 0x2ab79f09u && (rc.d6 & 0x1fc0u) == 0x1f00u);
    CHECK((rc.d6 & 0x00400000u) == 0u && (rc.d6 & 8u) != 0u);
    CHECK((rc.d7 >> 29) == 6u && rc.d32 == 0x20295555u && rc.d35 == 0x07u);
    CHECK(rc.block_bytes == 122880u && rc.ring_blocks == 6u);
    CHECK(rc.block_bytes * rc.ring_blocks <= 737280u);

    /* 11.2 MS/s (5 MHz fpvOS, /16 HBF = 0x1f00) */
    CHECK(fpvos_l1c_rate_params(FPVOS_L1C_RATE_11M2, &rc) == 0);
    CHECK(rc.d6 == 0x2ab79f09u && (rc.d6 & 0x1fc0u) == 0x1f00u);
    CHECK((rc.d6 & 0x00400000u) == 0u && (rc.d6 & 8u) != 0u);
    CHECK(rc.d0 == ((96u << 17) | (6u << 13) | 96u) && rc.d1 == 0x100a0000u);
    CHECK(rc.d32 == 0x2c1b6db6u && rc.d35 == 0x07u && rc.block_bytes == 89600u && rc.ring_blocks == 8u);

    /* 22.4 MS/s (10 MHz fpvOS wideband, /8 HBF = 0x1f80) */
    CHECK(fpvos_l1c_rate_params(FPVOS_L1C_RATE_22M4, &rc) == 0);
    CHECK(rc.d6 == 0x2ab79f89u && (rc.d6 & 0x1fc0u) == 0x1f80u);
    CHECK((rc.d6 & 0x00400000u) == 0u && (rc.d6 & 8u) != 0u);
    CHECK((rc.d7 >> 29) == 7u && rc.d32 == 0x2c1b6db6u && rc.d35 == 0x0fu);
    CHECK(rc.block_bytes == 179200u && rc.ring_blocks == 4u);
    CHECK(rc.block_bytes * rc.ring_blocks <= 737280u);

    /* 27.0 MS/s wideband */
    CHECK(fpvos_l1c_rate_params(FPVOS_L1C_RATE_27M0, &rc) == 0);
    CHECK(rc.d32 == 0x2497b425u && rc.d35 == 0x0fu);

    /* Invalid rate rejected */
    CHECK(fpvos_l1c_rate_params(99u, &rc) != 0);

    /* 2-ant 16-bit vs 4-ant 8-bit dump tags */
    CHECK(fpvos_l1c_lane_dump_tag(0u, 0x03u) == 0x78000031u);
    CHECK(fpvos_l1c_lane_dump_tag(1u, 0x03u) == 0x78000039u);
    CHECK(fpvos_l1c_lane_dump_tag(2u, 0x0cu) == 0x78000031u);
    CHECK(fpvos_l1c_lane_dump_tag(3u, 0x0cu) == 0x78000039u);
    CHECK(fpvos_l1c_lane_dump_tag(0u, 0x0fu) == 0x78000030u);
    CHECK(fpvos_l1c_lane_dump_tag(1u, 0x0fu) == 0x78000034u);
    CHECK(fpvos_l1c_lane_dump_tag(2u, 0x0fu) == 0x78000038u);
    CHECK(fpvos_l1c_lane_dump_tag(3u, 0x0fu) == 0x7800003cu);
}

static void test_txdfe_flush_rfc_and_safety(void) {
    /* TXDFE2 flush descriptor builder */
    uint32_t d0[AR8030_S2_TXDFE_DESC_WORDS], d1[AR8030_S2_TXDFE_DESC_WORDS];
    CHECK(ar8030_s2_build_txdfe_desc(AR8030_S2_TXDFE_DMA_BASE, 10240u, 0x50u, d0) == 0);
    fpvos_l1c_txdfe_build_flush(d0, d1);
    CHECK(((d1[1] >> 14) & 0x3ffu) == 1u);               /* 1-symbol flush */
    CHECK((d1[9] & ((1u << 31) | (1u << 15))) == 0u);    /* burst_en=0, dma=0 */
    CHECK(((d1[11] >> 12) & 0xfffu) == 0x16u);           /* end-of-burst tail */
    CHECK((d1[28] & (1u << 28)) == 0u);                  /* report_en=0 */
    CHECK((d1[35] & 0x3ffffu) == 1024u);                 /* 1024-sample flush count */
    CHECK((d1[35] >> 24) == (d0[35] >> 24));             /* seq tag preserved */

    /* Standalone RFC sanitizer replaces stock 0x383c0028 strobe with 0x00000028 wait */
    ar8030_s2_rfc_tx_prog prog;
    ar8030_s2_rfc_tx_fe_opts fe;
    memset(&fe, 0, sizeof fe);
    fe.fem_bank1_en = 1u; fe.fem_bank1_tx = 0x57u; fe.fem_bank1_rx = 0x4bu;
    fe.fem_bank2_en = 1u; fe.fem_bank2_tx = 0x01u; fe.fem_bank2_rx = 0x02u;
    fe.rx_mute = 1u;
    uint32_t b_ticks = ar8030_s2_txdfe_burst_ticks(10240u);
    CHECK(b_ticks > 0u && b_ticks <= FPVOS_L1C_MAX_BURST_TICKS);
    CHECK(ar8030_s2_build_rfc_tx_prog_ex(1u, 1u, 0x15u, 0x20u, b_ticks, &fe, &prog) == 0);
    /* Burst exceeding 2.000 ms hard cap must be rejected */
    uint32_t over_ticks = ar8030_s2_txdfe_burst_ticks_at(10240u, 5600000.0);
    CHECK(over_ticks > FPVOS_L1C_MAX_BURST_TICKS);
    CHECK(ar8030_s2_build_rfc_tx_prog_ex(1u, 1u, 0x15u, 0x20u, over_ticks, &fe, &prog) != 0);
    /* Rebuild valid program after rejected check */
    CHECK(ar8030_s2_build_rfc_tx_prog_ex(1u, 1u, 0x15u, 0x20u, b_ticks, &fe, &prog) == 0);

    uint32_t san[32];
    fpvos_l1c_rfc_prepare_standalone(prog.desc_words, prog.desc_count, san);
    CHECK(prog.desc_words[0] == 0x383c0028u);
    CHECK(san[0] == 0x00000028u);
    CHECK(memcmp(&san[1], &prog.desc_words[1], (prog.desc_count - 1u) * 4u) == 0);

    /* Pipeline latency mapping */
    CHECK(fpvos_l1c_sched_pipe_lead(125740u + 5280u) == 2860u + 5280u);
    CHECK(fpvos_l1c_sched_pipe_lead(2860u + 5280u) == 2860u + 5280u);

    /* Defense-in-depth TX safety gate */
    CHECK(fpvos_l1c_tx_safety_check(prog.spi_words, prog.spi_count, prog.desc_count, b_ticks) == 1);
    CHECK(fpvos_l1c_tx_safety_check(prog.spi_words, prog.spi_count, prog.desc_count, 0u) == 0);
    CHECK(fpvos_l1c_tx_safety_check(prog.spi_words, prog.spi_count, prog.desc_count, FPVOS_L1C_MAX_BURST_TICKS + 1u) == 0);

    /* Tampering with gain above 0x15 must fail L1C's own safety check */
    uint32_t bad_spi[64];
    memcpy(bad_spi, prog.spi_words, prog.spi_count * 4u);
    for (uint32_t i = 0u; i < prog.spi_count; i++) {
        if ((bad_spi[i] >> 8) == 0x17u) bad_spi[i] = 0x1716u; /* 0x16 > 0x15 */
    }
    CHECK(fpvos_l1c_tx_safety_check(bad_spi, prog.spi_count, prog.desc_count, b_ticks) == 0);

    /* Truncating TX-off tail must fail L1C's own safety check */
    CHECK(fpvos_l1c_tx_safety_check(prog.spi_words, 6u, prog.desc_count, b_ticks) == 0);

    /* Standalone IQ_RING 12-bit mean I^2+Q^2 power helpers (16-bit & 8-bit modes + saturation) */
    CHECK(offsetof(struct fpvos_l1c_mbox, rx_power) == 0xb0u);
    CHECK(sizeof(struct fpvos_l1c_mbox) <= 0x100u);
    CHECK(fpvos_l1c_iq16_pwr_sample(0, 0) == 0u);
    CHECK(fpvos_l1c_iq16_pwr_sample(2047, 2047) == 8380418u);
    CHECK(fpvos_l1c_iq16_pwr_sample(-2047, 2047) == 8380418u);
    CHECK(fpvos_l1c_iq16_pwr_sample(38, 0) == 1444u);
    CHECK(fpvos_l1c_mean_power_iq16(0u) == 0u);
    CHECK(fpvos_l1c_mean_power_iq16(128ull * fpvos_l1c_iq16_pwr_sample(2047, 2047)) == 8380418u);
    CHECK(fpvos_l1c_mean_power_iq16(128ull * fpvos_l1c_iq16_pwr_sample(38, 0)) == 1444u);
    CHECK(fpvos_l1c_mean_power_iq16(128ull * fpvos_l1c_iq16_pwr_sample(4000, 4000)) == FPVOS_L1C_RX_POWER_MAX);
    CHECK(fpvos_l1c_mean_power_iq8(0u) == 0u);
    CHECK(fpvos_l1c_mean_power_iq8(128ull * fpvos_l1c_iq8_pwr_sample(127, 127)) == 8258048u);
    CHECK(fpvos_l1c_mean_power_iq8(128ull * fpvos_l1c_iq8_pwr_sample(-128, -128)) == FPVOS_L1C_RX_POWER_MAX);
    CHECK(fpvos_l1c_comb_cov_power(-100) == 0u);
    CHECK(fpvos_l1c_comb_cov_power(0) == 0u);
    CHECK(fpvos_l1c_comb_cov_power(88 * 158000) == 158000u);
    CHECK(fpvos_l1c_comb_cov_power(88 * 8380418) == FPVOS_L1C_RX_POWER_MAX);
    CHECK(fpvos_l1c_comb_cov_power(0x7fffffff) == FPVOS_L1C_RX_POWER_MAX);

    /* TXDFE2 64-tap raised-cosine ramp LUT: monotonic 0x7ff -> 0x000, symmetric */
    CHECK(fpvos_l1c_tx_ramp_tap(0u) == 0x7ffu);
    CHECK(fpvos_l1c_tx_ramp_tap(63u) == 0u);
    CHECK(fpvos_l1c_tx_ramp_tap(64u) == 0u);
    for (uint32_t i = 0u; i < 63u; i++) {
        CHECK(fpvos_l1c_tx_ramp_tap(i) >= fpvos_l1c_tx_ramp_tap(i + 1u));
        CHECK(fpvos_l1c_tx_ramp_tap(i) + fpvos_l1c_tx_ramp_tap(63u - i) == 0x7ffu);
    }
}

int main(void) {
    test_band4_pll_all_channels();
    test_gain_and_amt_trims();
    test_rxdfe_rates_and_tags();
    test_txdfe_flush_rfc_and_safety();
    if (g_fail) {
        fprintf(stderr, "fpvos_l1c_lite_test: %d failure(s)\n", g_fail);
        return 1;
    }
    printf("fpvos_l1c_lite_test: OK\n");
    return 0;
}
