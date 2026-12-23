/* Host test: RXDFE descriptor decode, HW DCOC/IQMC guard, and factory Band 4 amt.bin / rf_nvram parsers (include/fpvos_rxdfe.h). */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "fpvos_rxdfe.h"

static void build_synthetic_amt(uint8_t buf[FPVOS_AMT_B4_MIN_BYTES],
                                const uint8_t steps[4],
                                const int8_t lna_on[4][FPVOS_AMT_B4_BINS],
                                const int8_t lna_byp[4][FPVOS_AMT_B4_BINS]) {
    memset(buf, 0, FPVOS_AMT_B4_MIN_BYTES);
    memcpy(buf, "SDRH", 4u);
    uint8_t *p = buf + FPVOS_AMT_HDR_BYTES;
    for (uint32_t a = 0u; a < 4u; a++) {
        p[FPVOS_AMT_B4_STEP_OFF + a] = steps[a];
        for (uint32_t b = 0u; b < FPVOS_AMT_B4_BINS; b++) {
            size_t off = FPVOS_AMT_B4_TRIM_OFF + a * FPVOS_AMT_B4_ANT_STRIDE + b * 2u;
            p[off + 0u] = (uint8_t)lna_on[a][b];
            p[off + 1u] = (uint8_t)lna_byp[a][b];
        }
    }
}

int main(void) {
    uint32_t d[FPVOS_RXDFE_DESC_WORDS] = { 0 };
    fpvos_rxdfe_info r;

    /* 1. Descriptor decode: bypassed DCOC & IQMC + w[7] out_mode & shifts */
    d[6] = 0x3ff78001u; d[7] = 0xc146900cu; d[10] = 0x01ff0000u; d[12] = 0x0000b504u; d[13] = 0x80000800u;
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 1u && r.iq_bypass == 3u && r.iq_mode == 4u && r.g0 == 2048u && r.g1 == 0);
    assert(r.out_mode == 6u && r.sh0 == 9u && r.sh1 == 6u && r.sh2 == 4u && r.sh3 == 1u);
    assert(r.c00 == 0u && r.c01 == 0x1ffu && r.c10 == 0u && r.c11 == 0u && r.coeff == 0u && r.dc_i == 0 && r.dc_q == 0);

    /* Correction on, DC removal on, negative values, stock w[7] out_mode = 7 */
    d[6] = 0x3f878001u; d[7] = 0xe146900cu; d[9] = 0x0ffe0003u; d[11] = 0x02000001u; d[12] = 0x0800b504u;
    d[13] = 0x80000000u | (((uint32_t)-52 & 0xfffu) << 16) | 2111u;
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 0u && r.iq_bypass == 0u && r.g0 == 2111u && r.g1 == -52 && r.out_mode == 7u);
    assert(r.c10 == 1u && r.c11 == 0x200u && r.coeff == 0x800u && r.dc_i == 3 && r.dc_q == -2);
    d[6] = 0x3f978001u;
    fpvos_rxdfe_decode(d, &r);
    assert(r.iq_bypass == 1u);

    /* 2. Ring offset wraparound */
    assert(fpvos_rxdfe_last_off(0u, 1u) == 0u);
    assert(fpvos_rxdfe_last_off(0u, 0u) == 31u * 0xa0u);
    assert(fpvos_rxdfe_last_off(1u, 5u) == 0x1400u + 4u * 0xa0u);
    assert(fpvos_rxdfe_last_off(3u, 0u) + 0xa0u == 4u * 0x1400u);

    /* 3. Boot IQ calibration table entry & validation */
    static uint8_t raw[FPVOS_RXDFE_CAL_WORDS * 4u];
    static uint32_t t[FPVOS_RXDFE_CAL_WORDS];
    const uint32_t e = 2u * 0x120u + 3u * 0x24u;
    assert(e + 0xb4u <= sizeof raw);
    raw[e + 0x90u] = 4u; raw[e + 0xa4u] = 0xccu; raw[e + 0xa5u] = 0xffu;
    raw[e + 0xa8u] = 0x3fu; raw[e + 0xa9u] = 0x08u; raw[e + 0xb0u] = 1u;
    memcpy(t, raw, sizeof t);
    fpvos_rxdfe_cal k;
    fpvos_rxdfe_cal_entry(t, 2u, 3u, &k);
    assert(k.valid == 1u && k.mode == 4u && k.g1 == -52 && k.g0 == 2111u);
    assert(fpvos_rxdfe_cal_valid(&k) == 1);
    fpvos_rxdfe_cal_entry(t, 1u, 0u, &k);
    assert(k.valid == 0u && k.g0 == 0u && fpvos_rxdfe_cal_valid(&k) == 0);

    /* Reject zero / wildly out-of-range g0 even if valid=1 */
    fpvos_rxdfe_cal bad_cal = { .valid = 1u, .mode = 2u, .g1 = 0, .g0 = 0u };
    assert(fpvos_rxdfe_cal_valid(&bad_cal) == 0);
    bad_cal.g0 = 500u;
    assert(fpvos_rxdfe_cal_valid(&bad_cal) == 0);
    bad_cal.g0 = 4000u;
    assert(fpvos_rxdfe_cal_valid(&bad_cal) == 0);
    assert(fpvos_rxdfe_cal_valid(NULL) == 0);

    /* 4. HW DCOC + IQMC guard (fpvos_rxdfe_apply_hw_cal) */
    fpvos_rxdfe_cal good_cal = { .valid = 1u, .mode = 2u, .g1 = -62, .g0 = 2034u };

    /* 4a. Stock L1C already enabled valid IQMC + 4-tap delay FIR -> preserve d[10..13] untouched, keep DCOC on */
    memset(d, 0, sizeof d);
    d[6] = 0x2a879f01u; d[10] = 0x03fe01fbu; d[11] = 0x000903feu; d[12] = 0x0000b502u; d[13] = 0x8fc207f2u;
    fpvos_rxdfe_apply_hw_cal(d, &good_cal, 0u);
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 0u && r.iq_bypass == 0u);
    assert(d[10] == 0x03fe01fbu && d[11] == 0x000903feu && d[12] == 0x0000b502u && d[13] == 0x8fc207f2u);

    /* 4b. Stock bypassed DCOC & IQMC -> DCOC enabled, IQMC populated from valid boot cal */
    d[6] = 0x2af79f01u; d[10] = 0u; d[11] = 0x12345678u; d[12] = 0x0000b504u; d[13] = 0x80000800u;
    fpvos_rxdfe_apply_hw_cal(d, &good_cal, 0u);
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 0u && r.iq_bypass == 0u);
    assert(r.g0 == 2034u && r.g1 == -62 && r.iq_mode == 2u);
    assert(d[10] == FPVOS_RXDFE_W10_IDENTITY && d[11] == 0u);
    assert((d[12] & ~7u) == 0x0000b500u && (d[13] & FPVOS_RXDFE_W13_IQ_EN) != 0u);

    /* 4c. Stock bypassed IQMC and boot cal is invalid (g0 == 0) -> DCOC enabled, IQMC stays bypassed */
    d[6] = 0x2af79f01u; d[13] = 0u;
    fpvos_rxdfe_apply_hw_cal(d, &bad_cal, 0u);
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 0u && r.iq_bypass == 3u);

    /* 4d. Corrupted descriptor (iq_bypass == 0 but g0 == 0) with no valid cal -> forced to IQMC bypass! */
    d[6] = 0x2a879f01u; d[13] = 0x80000000u;
    fpvos_rxdfe_apply_hw_cal(d, &bad_cal, 0u);
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 0u && r.iq_bypass == 3u);

    /* 4e. Bench A/B override flags (DCOC_OFF, IQMC_OFF) */
    d[6] = 0x2a879f01u; d[13] = 0x8fc207f2u;
    fpvos_rxdfe_apply_hw_cal(d, &good_cal, FPVOS_RXDFE_CTL_DCOC_OFF);
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 1u && r.iq_bypass == 0u);
    fpvos_rxdfe_apply_hw_cal(d, &good_cal, FPVOS_RXDFE_CTL_IQMC_OFF);
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 0u && r.iq_bypass == 3u);

    /* 5. Read-only factory amt.bin Band 4 gain flatness trim parser (synthetic clean-room buffer) */
    static uint8_t amt_buf[FPVOS_AMT_B4_MIN_BYTES];
    const uint8_t steps[4] = { 20u, 10u, 0u, 5u }; /* 0 & <10 default to 20 MHz */
    int8_t lna_on[4][FPVOS_AMT_B4_BINS];
    int8_t lna_byp[4][FPVOS_AMT_B4_BINS];
    memset(lna_on, 0, sizeof lna_on);
    memset(lna_byp, 0, sizeof lna_byp);
    /* CH 15 = 5839 MHz -> df = 114:
     *   ant0 (step=20): (114/20)*(20/10) + 1 = 5*2 + 1 = 11
     *   ant1 (step=10): 114/10 = 11
     *   ant2 (step=0 -> 20): 11
     *   ant3 (step=5 -> 20): 11 */
    lna_on[0][11] = -2;  lna_byp[0][11] = -5;
    lna_on[1][11] = 1;   lna_byp[1][11] = 3;
    lna_on[2][11] = -30; lna_byp[2][11] = 40; /* verify clamping to [-12, +12] */
    lna_on[3][11] = 4;   lna_byp[3][11] = -1;
    /* Bin 0 / 1 (below 5725 MHz -> df = 0): step=20 -> idx=1, step=10 -> idx=0 */
    lna_on[0][1] = -3;   lna_byp[0][1] = 2;
    lna_on[1][0] = 5;    lna_byp[1][0] = -4;
    /* Upper clamp (e.g. 5960 MHz -> df = 235 -> idx clamped to 14) */
    lna_on[0][14] = 6;   lna_byp[0][14] = -6;
    lna_on[1][14] = -7;  lna_byp[1][14] = 7;

    build_synthetic_amt(amt_buf, steps, lna_on, lna_byp);

    fpvos_amt_b4_trims trims;
    assert(fpvos_amt_parse_b4_file_buf(amt_buf, sizeof amt_buf, 5839, &trims) == 1);
    assert(trims.valid == 1u);
    assert(trims.step_mhz[0] == 20u && trims.step_mhz[1] == 10u && trims.step_mhz[2] == 20u && trims.step_mhz[3] == 20u);
    assert(trims.bin_idx[0] == 11u && trims.bin_idx[1] == 11u && trims.bin_idx[2] == 11u && trims.bin_idx[3] == 11u);
    assert(trims.lna_on[0] == -2 && trims.lna_on[1] == 1 && trims.lna_on[2] == -12 && trims.lna_on[3] == 4);
    assert(trims.lna_bypass[0] == -5 && trims.lna_bypass[1] == 3 && trims.lna_bypass[2] == 12 && trims.lna_bypass[3] == -1);

    /* Residual trim calculation: default (0), LNA-bypass delta, and full opt-in */
    int8_t rt[2];
    fpvos_amt_residual_trim(&trims, 0, 0, rt);
    assert(rt[0] == 0 && rt[1] == 0);
    fpvos_amt_residual_trim(&trims, 1, 0, rt);
    assert(rt[0] == -3 && rt[1] == 2); /* (-5)-(-2)=-3, 3-1=+2 */
    fpvos_amt_residual_trim(&trims, 0, 1, rt);
    assert(rt[0] == -2 && rt[1] == 1);
    fpvos_amt_residual_trim(&trims, 1, 1, rt);
    assert(rt[0] == -5 && rt[1] == 3);

    /* Below 5725 MHz and above 5950 MHz bounds */
    assert(fpvos_amt_parse_b4_file_buf(amt_buf, sizeof amt_buf, 5650, &trims) == 1);
    assert(trims.bin_idx[0] == 1u && trims.lna_on[0] == -3 && trims.lna_bypass[0] == 2);
    assert(trims.bin_idx[1] == 0u && trims.lna_on[1] == 5 && trims.lna_bypass[1] == -4);

    assert(fpvos_amt_parse_b4_file_buf(amt_buf, sizeof amt_buf, 5960, &trims) == 1);
    assert(trims.bin_idx[0] == 14u && trims.lna_on[0] == 6 && trims.lna_bypass[0] == -6);
    assert(trims.bin_idx[1] == 14u && trims.lna_on[1] == -7 && trims.lna_bypass[1] == 7);

    /* Headerless SHARERAM payload path */
    assert(fpvos_amt_parse_b4_payload(amt_buf + FPVOS_AMT_HDR_BYTES, FPVOS_AMT_B4_PAY_MIN, 5839, &trims) == 1);
    assert(trims.valid == 1u && trims.lna_on[0] == -2 && trims.lna_bypass[0] == -5);

    /* Bad magic, truncated buffer, and NULL rejection */
    amt_buf[0] = 'X';
    assert(fpvos_amt_parse_b4_file_buf(amt_buf, sizeof amt_buf, 5839, &trims) == 0 && trims.valid == 0u);
    amt_buf[0] = 'S';
    assert(fpvos_amt_parse_b4_file_buf(amt_buf, FPVOS_AMT_B4_MIN_BYTES - 1u, 5839, &trims) == 0 && trims.valid == 0u);
    assert(fpvos_amt_parse_b4_file_buf(NULL, sizeof amt_buf, 5839, &trims) == 0 && trims.valid == 0u);
    assert(fpvos_amt_parse_b4_payload(NULL, FPVOS_AMT_B4_PAY_MIN, 5839, &trims) == 0 && trims.valid == 0u);

    /* 6. rf_nvram.bin Band 4 RX offsets & FEM Bank 2 LNA bypass mask */
    int8_t nv_off[4];
    fpvos_rfnvram_b4_rx_off(0x0e0eff08u, nv_off);
    assert(nv_off[0] == 8 && nv_off[1] == -1 && nv_off[2] == 14 && nv_off[3] == 14);
    assert(fpvos_fem_lna_bypass_bits(0x00000002u) == 0x00u);
    assert(fpvos_fem_lna_bypass_bits(0x00000016u) == 0x14u);
    assert(fpvos_fem_lna_bypass_bits(0xffffffffu) == 0x14u);

    printf("fpvos_rxdfe_test: all tests passed\n");
    return 0;
}
