/*
 * fpvos_tx_cal.c — Zero-emission internal RFIC1 TX->RX loopback calibration
 *                  (2-phase TX LO leakage + 1-tap TX IQMC + LO-flip TX/RX separation)
 *                  and `fpvos_view tx-safe` dry-run audit CLI.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include "fpvos_thermal.h"
#include "fpvos_tx_cal.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "fpvos_session.h"
#include "fpvos_thermal.h"
#include "fpvos_view_internal.h"
#include "s2_loader.h"
#include "tg_fpvos_contract.h"
#ifdef __ANDROID__
#include <fcntl.h>
#include <sys/stat.h>
#include "tg_contract.h"
#endif

#define TXCAL_PI          3.14159265358979323846
#define TXCAL_FS_HZ       27000000.0
#define TXCAL_TONE_KHZ    2000
#define TXCAL_SKIP_FRAMES 6000u
#define TXCAL_MEAS_FRAMES 13500u /* 0.500 ms @ 27 MS/s = exact 1000.000 cycles of 2 MHz -> zero leakage */
#define TXCAL_GAIN_HI     0x46u
#define TXCAL_GAIN_LO     0x04u

void fpvos_tx_fmt_reject(uint32_t rej, char *buf, size_t cap) {
    if (!buf || cap == 0u) return;
    if (rej == 0u) {
        snprintf(buf, cap, "OK");
        return;
    }
    static const struct { uint32_t bit; const char *name; } k_bits[] = {
        { FPVOS_TX_REJ_BLOBS_INVALID, "BLOBS_INVALID" },
        { FPVOS_TX_REJ_BAD_ANT,       "BAD_ANT" },
        { FPVOS_TX_REJ_BAD_FREQ,      "BAD_FREQ" },
        { FPVOS_TX_REJ_FORBIDDEN_CH,  "FORBIDDEN_CH" },
        { FPVOS_TX_REJ_AMT_UNCAL,     "AMT_UNCAL" },
        { FPVOS_TX_REJ_THERMAL_TRIP,  "THERMAL_TRIP" },
        { FPVOS_TX_REJ_DUTY_LIMIT,    "DUTY_LIMIT" },
        { FPVOS_TX_REJ_NOT_SOLVED,    "NOT_SOLVED" },
    };
    size_t pos = 0u;
    buf[0] = 0;
    for (size_t i = 0u; i < sizeof(k_bits) / sizeof(k_bits[0]); i++) {
        if (!(rej & k_bits[i].bit)) continue;
        int n = snprintf(buf + pos, (pos < cap) ? (cap - pos) : 0u, "%s%s",
                         pos ? "|" : "", k_bits[i].name);
        if (n > 0) pos += (size_t)n;
    }
}

int fpvos_tx_parse_region(const char *s, uint32_t *out_blk, int *is_auto, char cc_out[4]) {
    if (!s || !out_blk) return -1;
    if (is_auto) *is_auto = 0;
    if (!strcmp(s, "auto") || !strcmp(s, "AUTO")) {
        if (is_auto) *is_auto = 1;
        *out_blk = s2_detect_region_block(cc_out);
        return 0;
    }
    if (cc_out) { cc_out[0] = '-'; cc_out[1] = '-'; cc_out[2] = 0; cc_out[3] = 0; }
    if (!strcmp(s, "fcc") || !strcmp(s, "FCC")) { *out_blk = FPVOS_TX_REGION_FCC; return 0; }
    if (!strcmp(s, "ce") || !strcmp(s, "CE"))   { *out_blk = FPVOS_TX_REGION_CE;  return 0; }
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 0);
    if (!end || *end != '\0' || v > FPVOS_TX_REGION_MAX) return -1;
    *out_blk = (uint32_t)v;
    return 0;
}

typedef struct {
    double dc_i, dc_q;
    double pos_re, pos_im, pos_mag;
    double neg_re, neg_im, neg_mag;
    double ratio_re, ratio_im;
    double img_rej_db, snr_db;
} lb_meas;

static int solve_2x2(double j00, double j01, double j10, double j11,
                     double r0, double r1, double *dx0, double *dx1) {
    double det = j00 * j11 - j01 * j10;
    if (fabs(det) < 1e-12) return -1;
    *dx0 = ( j11 * r0 - j01 * r1) / det;
    *dx1 = (-j10 * r0 + j00 * r1) / det;
    return 0;
}

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static int lb_burst_measure(uint8_t lane, uint8_t tx_gain, int fast_ret,
                            uint8_t cal_flags, int rx_dcoc_byp,
                            int16_t c_phase, uint16_t g_q, int16_t dc_i, int16_t dc_q,
                            int16_t cw_khz, int32_t rx_gain_db,
                            uint8_t *rx_buf, lb_meas *out) {
    struct fpvos_l1c_tx_tlm tlm;
    if (s2_bridge_tx_cal_set(lane, cal_flags, c_phase, g_q, dc_i, dc_q, 0, &tlm, 2000) != 0) {
        return -1;
    }
    if (s2_bridge_tx_loopback(lane, tx_gain, fast_ret, 0, rx_dcoc_byp, 0,
                              cw_khz, 0x2fau, rx_gain_db, &tlm, 3000) != 0) {
        return -1;
    }
    /* Hard safety assertion: external FEM Bank 1 MUST remain 0x00 during loopback! */
    if (((tlm.tx_lpf_cap >> 16) & 0xffu) != 0u) {
        fprintf(stderr, "tx-cal: SAFETY ABORT: FEM Bank 1 = 0x%02x != 0x00 during loopback!\n",
                (unsigned)((tlm.tx_lpf_cap >> 16) & 0xffu));
        return -2;
    }

    const uint32_t base = (uint32_t)TG_S2DSP_IQ_RING_BASE + TXCAL_SKIP_FRAMES * 8u;
    const size_t total = TXCAL_MEAS_FRAMES * 8u;
    for (size_t off = 0u; off < total; off += 4096u) {
        size_t chunk = (total - off > 4096u) ? 4096u : (total - off);
        if (s2_bridge_read_shm(base + (uint32_t)off, rx_buf + off, chunk, 2000) != 0) return -1;
    }

    /* Single-tone coherent DFT at +f and -f on RFIC1 ch0 (slot 0 of 2-ant 16-bit 0x0c). */
    const int16_t *iq = (const int16_t *)(const void *)rx_buf;
    const uint32_t slot = (lane == (uint8_t)TG_S2DSP_TXDFE_5G_LANE + 1u) ? 2u : 0u;
    const double w_step = 2.0 * TXCAL_PI * ((double)cw_khz * 1000.0) / TXCAL_FS_HZ;
    const double cd = cos(w_step), sd = sin(w_step);
    double c = 1.0, s = 0.0;
    double sum_i = 0.0, sum_q = 0.0, sum_p = 0.0;
    double pos_re = 0.0, pos_im = 0.0, neg_re = 0.0, neg_im = 0.0;
    for (uint32_t k = 0u; k < TXCAL_MEAS_FRAMES; k++) {
        double vi = (double)iq[k * 4u + slot + 0u];
        double vq = (double)iq[k * 4u + slot + 1u];
        sum_i += vi;
        sum_q += vq;
        sum_p += vi * vi + vq * vq;
        pos_re += vi * c + vq * s;
        pos_im += vq * c - vi * s;
        neg_re += vi * c - vq * s;
        neg_im += vq * c + vi * s;
        double cn = c * cd - s * sd;
        double sn = s * cd + c * sd;
        if ((k & 255u) == 255u) {
            double r = 1.0 / sqrt(cn * cn + sn * sn);
            cn *= r;
            sn *= r;
        }
        c = cn;
        s = sn;
    }

    double invN = 1.0 / (double)TXCAL_MEAS_FRAMES;
    out->dc_i   = sum_i * invN;
    out->dc_q   = sum_q * invN;
    out->pos_re = pos_re * invN;
    out->pos_im = pos_im * invN;
    out->neg_re = neg_re * invN;
    out->neg_im = neg_im * invN;
    double p_pos = out->pos_re * out->pos_re + out->pos_im * out->pos_im;
    double p_neg = out->neg_re * out->neg_re + out->neg_im * out->neg_im;
    double p_dc  = out->dc_i * out->dc_i + out->dc_q * out->dc_q;
    double p_ac  = sum_p * invN - p_dc;
    if (p_ac < 0.0) p_ac = 0.0;
    double p_noise = p_ac - p_pos - p_neg;
    if (p_noise < 1e-9) p_noise = 1e-9;

    out->pos_mag = sqrt(p_pos);
    out->neg_mag = sqrt(p_neg);
    if (p_pos > 1e-12) {
        out->ratio_re = (out->neg_re * out->pos_re + out->neg_im * out->pos_im) / p_pos;
        out->ratio_im = (out->neg_im * out->pos_re - out->neg_re * out->pos_im) / p_pos;
    } else {
        out->ratio_re = 0.0;
        out->ratio_im = 0.0;
    }
    out->img_rej_db = 10.0 * log10((p_pos + 1e-12) / (p_neg + 1e-12));
    out->snr_db     = 10.0 * log10((p_pos + 1e-12) / p_noise);
    return 0;
}

int fpvos_tx_cal_run(uint8_t lane, int32_t rx_gain_db, int verbose, fpvos_tx_cal_result *out) {
    const uint8_t min_lane = (uint8_t)TG_S2DSP_TXDFE_5G_LANE;
    const uint8_t lane_cnt = 2u;
    if ((uint8_t)(lane - min_lane) >= lane_cnt) return -1;
    uint8_t *rx_buf = malloc(TXCAL_MEAS_FRAMES * 8u);
    if (!rx_buf) return -1;

    fpvos_tx_cal_result res;
    memset(&res, 0, sizeof res);
    res.g_q = 0x0800u;

    int rc = -1;
    lb_meas base_hi, base_lo;
    if (lb_burst_measure(lane, TXCAL_GAIN_HI, 0, 0u, 1, 0, 0x0800u, 0, 0,
                         TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &base_hi) != 0) goto cleanup;
    if (lb_burst_measure(lane, TXCAL_GAIN_LO, 1, 0u, 1, 0, 0x0800u, 0, 0,
                         TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &base_lo) != 0) goto cleanup;

    double base_di = base_hi.dc_i - base_lo.dc_i;
    double base_dq = base_hi.dc_q - base_lo.dc_q;
    double base_dm = hypot(base_di, base_dq);
    double gain_scale = 1.0 - (base_lo.pos_mag / (base_hi.pos_mag + 1e-9));
    res.lo_before_dbc = 20.0 * log10((base_dm / (fabs(gain_scale) + 1e-6) + 1e-9) / (base_hi.pos_mag + 1e-9));
    res.lo_after_dbc  = res.lo_before_dbc;
    res.irr_before_db = base_hi.img_rej_db;
    res.irr_after_db  = base_hi.img_rej_db;

    /* Phase 1: TX LO-leakage calibration via gain-differenced DC (cancels RX analog DC). */
    {
        const int16_t probe = 100;
        lb_meas m0, mdi, mdq;
        if (lb_burst_measure(lane, TXCAL_GAIN_HI, 1, FPVOS_TX_CAL_DC_EN, 1,
                             0, 0x0800u, 0, 0, TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &m0) == 0 &&
            lb_burst_measure(lane, TXCAL_GAIN_HI, 1, FPVOS_TX_CAL_DC_EN, 1,
                             0, 0x0800u, probe, 0, TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &mdi) == 0 &&
            lb_burst_measure(lane, TXCAL_GAIN_HI, 1, FPVOS_TX_CAL_DC_EN, 1,
                             0, 0x0800u, 0, probe, TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &mdq) == 0) {
            double j00 = (mdi.dc_i - m0.dc_i) / (double)probe;
            double j10 = (mdi.dc_q - m0.dc_q) / (double)probe;
            double j01 = (mdq.dc_i - m0.dc_i) / (double)probe;
            double j11 = (mdq.dc_q - m0.dc_q) / (double)probe;
            double jnorm = hypot(hypot(j00, j10), hypot(j01, j11));
            if (jnorm > 0.05 && fabs(gain_scale) > 0.2) {
                int32_t ci = 0, cq = 0;
                double best_err = base_dm;
                double cur_di = m0.dc_i - base_lo.dc_i;
                double cur_dq = m0.dc_q - base_lo.dc_q;
                for (int iter = 0; iter < 3; iter++) {
                    double si = 0.0, sq = 0.0;
                    if (solve_2x2(j00, j01, j10, j11, -cur_di / gain_scale, -cur_dq / gain_scale, &si, &sq) != 0) break;
                    int32_t ni = clamp_i32(ci + (int32_t)lrint(si), -1024, 1023);
                    int32_t nq = clamp_i32(cq + (int32_t)lrint(sq), -1024, 1023);
                    if (iter > 0 && ni == ci && nq == cq) break;
                    ci = ni; cq = nq;
                    lb_meas mh, ml;
                    if (lb_burst_measure(lane, TXCAL_GAIN_HI, 1, FPVOS_TX_CAL_DC_EN, 1,
                                         0, 0x0800u, (int16_t)ci, (int16_t)cq,
                                         TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &mh) != 0 ||
                        lb_burst_measure(lane, TXCAL_GAIN_LO, 1, FPVOS_TX_CAL_DC_EN, 1,
                                         0, 0x0800u, (int16_t)ci, (int16_t)cq,
                                         TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &ml) != 0) break;
                    cur_di = mh.dc_i - ml.dc_i;
                    cur_dq = mh.dc_q - ml.dc_q;
                    double err = hypot(cur_di, cur_dq);
                    if (err < best_err) {
                        best_err = err;
                        res.dc_i = (int16_t)ci;
                        res.dc_q = (int16_t)cq;
                        res.lo_after_dbc = 20.0 * log10((err / (fabs(gain_scale) + 1e-6) + 1e-9) / (mh.pos_mag + 1e-9));
                    }
                    if (err < 1.0) break;
                }
                res.flags |= FPVOS_TX_CAL_DC_EN;
            }
        }
    }

    /* Phase 2: 1-tap TX IQMC calibration + LO-flip TX/RX IQ separation. */
    {
        const int16_t probe = 64;
        uint8_t iq_f = (uint8_t)(FPVOS_TX_CAL_IQMC_EN | (res.flags & FPVOS_TX_CAL_DC_EN));
        lb_meas r0, rcp, rgq;
        if (lb_burst_measure(lane, TXCAL_GAIN_HI, 1, iq_f, 0,
                             0, 0x0800u, res.dc_i, res.dc_q, TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &r0) == 0 &&
            lb_burst_measure(lane, TXCAL_GAIN_HI, 1, iq_f, 0,
                             probe, 0x0800u, res.dc_i, res.dc_q, TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &rcp) == 0 &&
            lb_burst_measure(lane, TXCAL_GAIN_HI, 1, iq_f, 0,
                             0, (uint16_t)(0x0800u + (uint16_t)probe), res.dc_i, res.dc_q,
                             TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &rgq) == 0) {
            double j00 = (rcp.ratio_re - r0.ratio_re) / (double)probe;
            double j10 = (rcp.ratio_im - r0.ratio_im) / (double)probe;
            double j01 = (rgq.ratio_re - r0.ratio_re) / (double)probe;
            double j11 = (rgq.ratio_im - r0.ratio_im) / (double)probe;
            int32_t cur_c = 0, cur_g = 0x0800;
            double best_irr = r0.img_rej_db;
            lb_meas cur_m = r0;
            for (int iter = 0; iter < 4; iter++) {
                double dc = 0.0, dg = 0.0;
                if (solve_2x2(j00, j01, j10, j11, -cur_m.ratio_re, -cur_m.ratio_im, &dc, &dg) != 0) break;
                int32_t nc = clamp_i32(cur_c + (int32_t)lrint(dc), -1024, 1023);
                int32_t ng = clamp_i32(cur_g + (int32_t)lrint(dg), 0x0400, 0x0c00);
                if (iter > 0 && nc == cur_c && ng == cur_g) break;
                cur_c = nc; cur_g = ng;
                if (lb_burst_measure(lane, TXCAL_GAIN_HI, 1, iq_f, 0,
                                     (int16_t)cur_c, (uint16_t)cur_g, res.dc_i, res.dc_q,
                                     TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &cur_m) != 0) break;
                if (cur_m.img_rej_db > best_irr) {
                    best_irr    = cur_m.img_rej_db;
                    res.c_phase = (int16_t)cur_c;
                    res.g_q     = (uint16_t)cur_g;
                }
                if (cur_m.img_rej_db > 66.0) break;
            }
            /* Phase 2b: Separate pure TX IQ from RX IQ via RFIC1's /2 quadrature LO phase flip. */
            double sb_re = cur_m.ratio_re, sb_im = cur_m.ratio_im;
            for (int tries = 0; tries < 6; tries++) {
                lb_meas mr;
                if (lb_burst_measure(lane, TXCAL_GAIN_HI, 0, iq_f, 0,
                                     res.c_phase, res.g_q, res.dc_i, res.dc_q,
                                     TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &mr) != 0) break;
                double jump = hypot(mr.ratio_re - sb_re, mr.ratio_im - sb_im);
                if (jump > 0.0025) {
                    res.rx_iq_floor_db = -20.0 * log10(0.5 * jump + 1e-12);
                    double dc_s = 0.0, dg_s = 0.0;
                    if (solve_2x2(j00, j01, j10, j11, -0.5 * (mr.ratio_re + sb_re),
                                  -0.5 * (mr.ratio_im + sb_im), &dc_s, &dg_s) == 0) {
                        res.c_phase = (int16_t)clamp_i32((int32_t)res.c_phase + (int32_t)lrint(dc_s), -1024, 1023);
                        res.g_q     = (uint16_t)clamp_i32((int32_t)res.g_q + (int32_t)lrint(dg_s), 0x0400, 0x0c00);
                        lb_meas mp;
                        if (lb_burst_measure(lane, TXCAL_GAIN_HI, 1, iq_f, 0,
                                             res.c_phase, res.g_q, res.dc_i, res.dc_q,
                                             TXCAL_TONE_KHZ, rx_gain_db, rx_buf, &mp) == 0) {
                            best_irr = mp.img_rej_db;
                        }
                    }
                    break;
                }
            }
            res.flags |= FPVOS_TX_CAL_IQMC_EN;
            res.irr_after_db = best_irr;
        }
    }

    /* Commit final volatile calibration to L1C. */
    struct fpvos_l1c_tx_tlm tlm;
    if (s2_bridge_tx_cal_set(lane, res.flags, res.c_phase, res.g_q, res.dc_i, res.dc_q, -1, &tlm, 2000) == 0) {
        rc = 0;
    }

cleanup:
    (void)s2_bridge_tx_loopback(lane, 0u, 0, 1, 0, 0, 0, 0u, 0, NULL, 2000);
    free(rx_buf);
    if (out) *out = res;
    if (verbose && rc == 0) {
        printf("tx-cal: PA-OFF loopback lane=%u flags=0x%02x c_phase=%+d g_q=0x%04x dc=(%+d,%+d) "
               "IRR %.1f->%.1f dB (RX floor %.1f dB) LO %.1f->%.1f dBc\n",
               lane, res.flags, res.c_phase, res.g_q, res.dc_i, res.dc_q,
               res.irr_before_db, res.irr_after_db, res.rx_iq_floor_db,
               res.lo_before_dbc, res.lo_after_dbc);
    }
    return rc;
}

static void print_tlm_solve(const char *tag, uint32_t freq_khz, uint8_t ant, double req_dbm,
                            const struct fpvos_l1c_tx_tlm *t) {
    char rbuf[128];
    fpvos_tx_fmt_reject(t->reject_mask, rbuf, sizeof rbuf);
    uint8_t idx   = (uint8_t)(t->solved_word0 & 0xffu);
    uint8_t rfic  = (uint8_t)((t->solved_word0 >> 8) & 0xffu);
    uint8_t dgain = (uint8_t)((t->solved_word0 >> 16) & 0xffu);
    uint8_t res45 = (uint8_t)((t->solved_word0 >> 24) & 0x1fu);
    uint8_t res41 = (uint8_t)((t->solved_word0 >> 29) & 0x07u);
    int8_t regcap = (int8_t)(t->solved_word1 & 0xffu);
    int8_t efftgt = (int8_t)((t->solved_word1 >> 8) & 0xffu);
    int8_t amttrm = (int8_t)((t->solved_word1 >> 16) & 0xffu);
    int8_t tcomp  = (int8_t)((t->solved_word1 >> 24) & 0xffu);
    int8_t antoff = (int8_t)(t->solved_word2 & 0xffu);
    int8_t calt   = (int8_t)((t->solved_word2 >> 8) & 0xffu);
    uint8_t spdt  = (uint8_t)((t->solved_word2 >> 16) & 0xffu);
    uint8_t fem1  = (uint8_t)((t->solved_word2 >> 24) & 0xffu);
    int8_t pa0    = (int8_t)(t->temps_word & 0xffu);
    int8_t pa1    = (int8_t)((t->temps_word >> 8) & 0xffu);
    int16_t die   = (int16_t)((t->temps_word >> 16) & 0xffffu);
    printf("%s f=%u ant=%u req=%+.1f | rej=0x%x(%s) | cap=%+.1f eff=%+.1f off=%+.2f amt=%+.1f calT=%dC tcomp=%+.1f | "
           "idx=%2u rfic=0x%02x dig=0x%02x b1=0x%02x b2=0x%02x res=(%02x,%02x) | THERM(PA0=%dC PA1=%dC Die=%.1fC)\n",
           tag, freq_khz, ant, req_dbm, t->reject_mask, rbuf,
           0.5 * regcap, 0.5 * efftgt, 0.25 * antoff, 0.5 * amttrm, calt, 0.5 * tcomp,
           idx, rfic, dgain, fem1, spdt, res45, res41, pa0, pa1, 0.1 * die);
}

static double pwr_to_db(uint32_t p) {
    return (p > 0u) ? 10.0 * log10((double)p) : 0.0;
}

static int run_ant_probe(uint32_t freq_khz, int32_t gain_db, int sweep_all, int set_b2, int watch_s, int six_s) {
    s2_rx_stats rst;
    memset(&rst, 0, sizeof rst);
    if (s2_bridge_tune_5g(freq_khz / 1000u, 0x1004u, &rst, 5000) != 0) {
        fprintf(stderr, "ant-probe: 4-ant tune to %u MHz failed\n", freq_khz / 1000u);
        return 1;
    }
    uint8_t gstep = fpvos_l1c_gain_db_to_step(gain_db, 0);
    struct fpvos_l1c_tx_tlm tlm;
    if (s2_bridge_set_ant_sw(0x100u, 2u, 0x80000000u | (uint32_t)gstep, &tlm, 2000) != 0) {
        fprintf(stderr, "ant-probe: failed to lock RX gain step %u\n", gstep);
        return 1;
    }
    uint32_t gpio[3] = { 0, 0, 0 }, g2c = 0;
    (void)s2_bridge_read_shm(0x5200c810u, gpio, sizeof gpio, 1000);
    (void)s2_bridge_read_shm(0x5200c82cu, &g2c, sizeof g2c, 1000);
    printf("ant-probe: f=%u MHz fixed_gain=%+d dB (step=%u) PA=OFF init_gpio=[B0=0x%02x B1=0x%02x B2=0x%02x C82C=0x%02x]\n",
           freq_khz / 1000u, gain_db, gstep, gpio[0] & 0xffu, gpio[1] & 0xffu, gpio[2] & 0xffu, g2c & 0xffu);

    if (six_s > 0) {
        printf("ant-probe: live 6-antenna monitor for %d s (alternating B2=0x00 and B2=0x03, 250 ms/state)\n", six_s);
        printf("  time   |  L0    L1   | L2(b0=0) L2(b0=1) | L3(b1=0) L3(b1=1) | floor(L0..3)\n");
        for (int t = 0; t < six_s * 2 && !g_stop; t++) {
            uint32_t pk0[4] = { 0 }, pk3[4] = { 0 };
            uint32_t mn[4] = { 0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu };
            for (int st = 0; st < 2 && !g_stop; st++) {
                uint8_t b2 = st ? 0x03u : 0x00u;
                uint32_t *pk = st ? pk3 : pk0;
                (void)s2_bridge_set_ant_sw(b2, 1u, 0u, &tlm, 1000);
                usleep(10000);
                for (int k = 0; k < 24 && !g_stop; k++) {
                    (void)s2_bridge_set_ant_sw(0x100u, 2u, 0u, &tlm, 1000);
                    struct fpvos_l1c_mbox mb;
                    if (s2_bridge_read_shm(FPVOS_L1C_MBOX_GLOBAL, &mb, sizeof mb, 1000) == 0) {
                        for (int a = 0; a < 4; a++) {
                            if (mb.rx_power[a] > pk[a]) pk[a] = mb.rx_power[a];
                            if (mb.rx_power[a] < mn[a]) mn[a] = mb.rx_power[a];
                        }
                    }
                    usleep(10000);
                }
            }
            uint32_t l0 = pk0[0] > pk3[0] ? pk0[0] : pk3[0];
            uint32_t l1 = pk0[1] > pk3[1] ? pk0[1] : pk3[1];
            printf("  %4.1fs  | %5.1f %5.1f |  %5.1f    %5.1f  |  %5.1f    %5.1f  | %4.1f %4.1f %4.1f %4.1f\n",
                   0.5 * (t + 1),
                   pwr_to_db(l0), pwr_to_db(l1),
                   pwr_to_db(pk0[2]), pwr_to_db(pk3[2]),
                   pwr_to_db(pk0[3]), pwr_to_db(pk3[3]),
                   pwr_to_db(mn[0]), pwr_to_db(mn[1]), pwr_to_db(mn[2]), pwr_to_db(mn[3]));
            fflush(stdout);
        }
        return 0;
    }

    if (watch_s > 0) {
        if (set_b2 >= 0) (void)s2_bridge_set_ant_sw((uint32_t)set_b2 & 0x3fu, 1u, 0u, &tlm, 2000);
        printf("ant-probe: watching L0..L3 for %d s (B2=0x%02x) — cover each physical antenna to identify lane\n",
               watch_s, (set_b2 >= 0) ? (set_b2 & 0x3f) : (int)(gpio[2] & 0x3fu));
        for (int t = 0; t < watch_s * 4 && !g_stop; t++) {
            uint32_t pk[4] = { 0, 0, 0, 0 }, mn[4] = { 0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu };
            for (int k = 0; k < 10 && !g_stop; k++) {
                (void)s2_bridge_set_ant_sw(0x100u, 2u, 0u, &tlm, 1000);
                struct fpvos_l1c_mbox mb;
                if (s2_bridge_read_shm(FPVOS_L1C_MBOX_GLOBAL, &mb, sizeof mb, 1000) == 0) {
                    for (int a = 0; a < 4; a++) {
                        if (mb.rx_power[a] > pk[a]) pk[a] = mb.rx_power[a];
                        if (mb.rx_power[a] < mn[a]) mn[a] = mb.rx_power[a];
                    }
                }
                usleep(20000);
            }
            printf("  t=%5.2fs  peak(dB): L0=%5.1f L1=%5.1f L2=%5.1f L3=%5.1f | min: %4.1f %4.1f %4.1f %4.1f\n",
                   0.25 * (t + 1),
                   pwr_to_db(pk[0]), pwr_to_db(pk[1]), pwr_to_db(pk[2]), pwr_to_db(pk[3]),
                   pwr_to_db(mn[0]), pwr_to_db(mn[1]), pwr_to_db(mn[2]), pwr_to_db(mn[3]));
            fflush(stdout);
        }
        return 0;
    }

    static const uint8_t k_pats[] = {
        0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x08u, 0x10u, 0x20u,
        0x05u, 0x06u, 0x09u, 0x0au, 0x0cu, 0x11u, 0x12u, 0x13u,
        0x14u, 0x15u, 0x16u, 0x17u, 0x21u, 0x22u, 0x23u, 0x24u,
        0x28u, 0x30u, 0x3fu,
    };
    uint32_t count = sweep_all ? 64u : (uint32_t)(sizeof(k_pats) / sizeof(k_pats[0]));
    printf("  B2_wr  B0   B1   B2_rd | L0_pk L1_pk L2_pk L3_pk (dB) | L0_mn L1_mn L2_mn L3_mn (dB)\n");
    for (uint32_t i = 0u; i < count && !g_stop; i++) {
        uint8_t b2 = sweep_all ? (uint8_t)i : k_pats[i];
        if (s2_bridge_set_ant_sw(b2, 1u, 0u, &tlm, 2000) != 0) {
            fprintf(stderr, "ant-probe: SET_ANT_SW(0x%02x) failed\n", b2);
            return 1;
        }
        usleep(20000);
        uint32_t pk[4] = { 0, 0, 0, 0 }, mn[4] = { 0xffffffffu, 0xffffffffu, 0xffffffffu, 0xffffffffu };
        for (int k = 0; k < 12 && !g_stop; k++) {
            (void)s2_bridge_set_ant_sw(0x100u, 2u, 0u, &tlm, 1000);
            struct fpvos_l1c_mbox mb;
            if (s2_bridge_read_shm(FPVOS_L1C_MBOX_GLOBAL, &mb, sizeof mb, 1000) == 0) {
                for (int a = 0; a < 4; a++) {
                    if (mb.rx_power[a] > pk[a]) pk[a] = mb.rx_power[a];
                    if (mb.rx_power[a] < mn[a]) mn[a] = mb.rx_power[a];
                }
            }
            usleep(3000);
        }
        (void)s2_bridge_read_shm(0x5200c810u, gpio, sizeof gpio, 1000);
        printf("  0x%02x  0x%02x 0x%02x 0x%02x  | %5.1f %5.1f %5.1f %5.1f      | %5.1f %5.1f %5.1f %5.1f\n",
               b2, gpio[0] & 0xffu, gpio[1] & 0xffu, gpio[2] & 0xffu,
               pwr_to_db(pk[0]), pwr_to_db(pk[1]), pwr_to_db(pk[2]), pwr_to_db(pk[3]),
               pwr_to_db(mn[0]), pwr_to_db(mn[1]), pwr_to_db(mn[2]), pwr_to_db(mn[3]));
        fflush(stdout);
    }
    return 0;
}

static int read_shm_chunked(uint32_t addr, uint8_t *dst, size_t len) {
    size_t off = 0u;
    while (off < len) {
        size_t chunk = len - off;
        if (chunk > 4096u) chunk = 4096u;
        if (s2_bridge_read_shm(addr + (uint32_t)off, dst + off, chunk, 2000) != 0) return -1;
        off += chunk;
    }
    return 0;
}

#ifdef __ANDROID__
static void probe_file_info(const char *label, const char *path) {
    struct stat st;
    if (stat(path, &st) != 0) {
        printf("board-probe: file %-13s exists=0\n", label);
        return;
    }
    int sdrh = 0;
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd >= 0) {
        uint8_t hdr[4] = { 0 };
        if (pread(fd, hdr, 4u, 0) == 4 && memcmp(hdr, "SDRH", 4u) == 0) sdrh = 1;
        close(fd);
    }
    printf("board-probe: file %-13s exists=1 size=%llu sdrh=%d\n",
           label, (unsigned long long)st.st_size, sdrh);
}
#endif

static int run_board_probe(uint32_t reg_blk, const char *cc, uint32_t freq_khz) {
    printf("board-probe: === ZERO-EMISSION SPARROW2 BOARD PROBE (PA OFF, PASTE-SAFE) ===\n");
#ifdef __ANDROID__
    printf("board-probe: platform=%s board_n3=%d tx_live=%d tx_lane=%u fem_tx=0x%02x region=%u cc=%s\n",
           TG_PLATFORM, (int)TG_S2DSP_BOARD_N3, (int)TG_S2DSP_TX_LIVE,
           (unsigned)TG_S2DSP_TXDFE_5G_LANE, (unsigned)TG_S2DSP_FEM_5G_TX, reg_blk, cc);
    probe_file_info("set/pwr.bin",  TG_PATH_RADIO_FIRMWARE_SET "/pwr.bin");
    probe_file_info("pwr.bin",      TG_PATH_RADIO_FIRMWARE "/pwr.bin");
    probe_file_info("rf_nvram.bin", TG_PATH_RADIO_CALIBRATION "/rf_nvram.bin");
    probe_file_info("amt.bin",      TG_PATH_RADIO_CALIBRATION "/amt.bin");
    probe_file_info("cp_nvram.bin", TG_PATH_RADIO_CALIBRATION "/cp_nvram.bin");
#else
    printf("board-probe: platform=host board_n3=%d tx_live=%d tx_lane=%u fem_tx=0x%02x region=%u cc=%s\n",
           (int)TG_S2DSP_BOARD_N3, (int)TG_S2DSP_TX_LIVE,
           (unsigned)TG_S2DSP_TXDFE_5G_LANE, (unsigned)TG_S2DSP_FEM_5G_TX, reg_blk, cc);
#endif

    /* 1. Live Sparrow2 SARADC + on-die TSEN snapshot (works on both G3 and N3). */
    struct fpvos_l1c_temp tmbox;
    memset(&tmbox, 0, sizeof tmbox);
    int tm_ok = 0;
    for (int tries = 0; tries < 10 && !g_stop; tries++) {
        if (s2_bridge_read_shm(FPVOS_L1C_TEMP_GLOBAL, &tmbox, sizeof tmbox, 1000) == 0 &&
            tmbox.magic == FPVOS_L1C_TEMP_MAGIC && tmbox.die_seq > 0u && tmbox.pa0_seq > 0u) {
            tm_ok = 1;
            break;
        }
        usleep(50000);
    }
    if (tm_ok) {
        printf("board-probe: saradc magic=0x%08x seq=(%u,%u,%u) stat=0x%08x tsen=[%u,%u,%u,%u] die=%.1fC\n",
               tmbox.magic, tmbox.pa0_seq, tmbox.pa1_seq, tmbox.die_seq, tmbox.saradc_stat,
               tmbox.tsen_raw[0], tmbox.tsen_raw[1], tmbox.tsen_raw[2], tmbox.tsen_raw[3],
               0.1 * (double)tmbox.soc_die_d10);
        for (int row = 0; row < 2; row++) {
            printf("board-probe: saradc ch%02d..%02d:", row * 6, row * 6 + 5);
            for (int c = row * 6; c < row * 6 + 6; c++) {
                uint16_t raw = tmbox.adc_raw[c];
                uint32_t mv = fpvos_saradc_raw_to_mv(raw);
                int16_t tc = fpvos_ntc_raw_to_c(raw);
                if (tc == (int16_t)FPVOS_THERM_FAULT_PA_C) {
                    printf(" %d=%u(%umV,--)", c, (unsigned)raw, (unsigned)mv);
                } else {
                    printf(" %d=%u(%umV,%dC)", c, (unsigned)raw, (unsigned)mv, (int)tc);
                }
            }
            printf("\n");
        }
    } else {
        printf("board-probe: saradc UNAVAILABLE (magic=0x%08x seq=%u,%u,%u)\n",
               tmbox.magic, tmbox.pa0_seq, tmbox.pa1_seq, tmbox.die_seq);
    }

    /* 2. Read back SHARERAM-staged calibration blobs & run structural validation in userspace. */
    uint8_t *pwr  = calloc(1u, FPVOS_TX_PWR_BLOCK_BYTES);
    uint8_t *rfnv = calloc(1u, FPVOS_TX_RFNV_BYTES);
    uint8_t *amt  = calloc(1u, FPVOS_TX_AMT_BYTES);
    int rd_pwr  = pwr  && read_shm_chunked((uint32_t)TG_S2DSP_PWR_TABLE_SHM_BASE, pwr,  FPVOS_TX_PWR_BLOCK_BYTES) == 0;
    int rd_rfnv = rfnv && read_shm_chunked((uint32_t)TG_S2DSP_RF_NVRAM_BASE,      rfnv, FPVOS_TX_RFNV_BYTES) == 0;
    int rd_amt  = amt  && read_shm_chunked((uint32_t)TG_S2DSP_AMT_SHM_BASE,       amt,  FPVOS_TX_AMT_BYTES) == 0;
    uint32_t crc = 0u;
    uint32_t vmask = fpvos_tx_pwr_validate_blobs(rd_pwr ? pwr : NULL,
                                                 rd_rfnv ? rfnv : NULL,
                                                 rd_amt ? amt : NULL, &crc);
    printf("board-probe: shm_read=(pwr:%d rfnv:%d amt:%d) valid_mask=0x%x (pwr=%u rfnv=%u amt=%u) crc=0x%08x\n",
           rd_pwr, rd_rfnv, rd_amt, vmask, vmask & 1u, (vmask >> 1) & 1u, (vmask >> 2) & 1u, crc);

    if (rd_pwr) {
        uint32_t allowed = 0u, forbidden = 0u, oob = 0u;
        for (uint32_t ch = 0u; ch < 150u; ch++) {
            int8_t v = (int8_t)pwr[FPVOS_TX_PWR_B4_OFF + 2u * 150u + ch];
            if (v == FPVOS_TX_PWR_FORBIDDEN) forbidden++;
            else if (v < -20 || v > 64) oob++;
            else if (v > 0) allowed++;
        }
        printf("board-probe: pwr_b4(m2): allowed=%u forbidden=%u out_of_range=%u\n", allowed, forbidden, oob);
        static const uint32_t k_chs[5] = { 0u, 20u, 75u, 114u, 120u };
        static const uint32_t k_modes[3] = { 2u, 5u, 8u };
        for (unsigned mi = 0u; mi < 3u; mi++) {
            uint32_t m = k_modes[mi];
            printf("board-probe: pwr_b4(m%u):", m);
            for (unsigned ci = 0u; ci < 5u; ci++) {
                int8_t v = (int8_t)pwr[FPVOS_TX_PWR_B4_OFF + m * 150u + k_chs[ci]];
                if (v == FPVOS_TX_PWR_FORBIDDEN) printf(" %u=FORB", 5725u + k_chs[ci]);
                else printf(" %u=%+.1f", 5725u + k_chs[ci], 0.5 * (double)v);
            }
            printf("\n");
        }
    }

    if (rd_rfnv) {
        const uint8_t *gtbl4 = rfnv + FPVOS_TX_RFNV_GAIN_TBL + 4u * 0x13cu;
        uint32_t e0  = fpvos_tx_rd32(gtbl4);
        uint32_t e78 = fpvos_tx_rd32(gtbl4 + 78u * 4u);
        int8_t t_min = 127, t_max = -128, d_min = 127, d_max = -128;
        for (uint32_t i = 0u; i < 23u; i++) {
            int8_t tc = (int8_t)rfnv[FPVOS_TX_RFNV_TEMP_CURVE + 4u * 46u + i * 2u];
            int8_t dh = (int8_t)rfnv[FPVOS_TX_RFNV_TEMP_CURVE + 4u * 46u + i * 2u + 1u];
            if (tc < t_min) t_min = tc;
            if (tc > t_max) t_max = tc;
            if (dh < d_min) d_min = dh;
            if (dh > d_max) d_max = dh;
        }
        printf("board-probe: rfnv_b4: off_q2=[%d,%d,%d,%d] lut0=(0x%02x,s%u) lut78=(0x%02x,s%u) temp_en=%u tcomp=[%d..%dC,%+d..%+dhdb]\n",
               (int)(int8_t)rfnv[FPVOS_TX_RFNV_ANT_OFF + 4u * 8u + 0u],
               (int)(int8_t)rfnv[FPVOS_TX_RFNV_ANT_OFF + 4u * 8u + 1u],
               (int)(int8_t)rfnv[FPVOS_TX_RFNV_ANT_OFF + 4u * 8u + 2u],
               (int)(int8_t)rfnv[FPVOS_TX_RFNV_ANT_OFF + 4u * 8u + 3u],
               e0 & 0xffu, e0 >> 28, e78 & 0xffu, e78 >> 28,
               (unsigned)rfnv[FPVOS_TX_RFNV_TEMP_EN + 4u],
               (int)t_min, (int)t_max, (int)d_min, (int)d_max);
    }

    if (rd_amt) {
        uint8_t flags = amt[FPVOS_TX_AMT_FLAGS_OFF];
        int8_t rx_act[6] = { 0 }, rx_byp[6] = { 0 };
        int ok_act = fpvos_l1c_parse_amt_trims_n(amt, freq_khz / 1000u, 0, 6u, rx_act);
        int ok_byp = fpvos_l1c_parse_amt_trims_n(amt, freq_khz / 1000u, 1, 6u, rx_byp);
        printf("board-probe: amt: flags=0x%02x(cal=%u) calT_b4=[%d(%u),%d(%u),%d(%u),%d(%u)]\n",
               flags, (flags >> 7) & 1u,
               (int)(int8_t)amt[FPVOS_TX_AMT_TEMP_BASE + 4u * 16u + 0u], (unsigned)amt[FPVOS_TX_AMT_TEMP_BASE + 4u * 16u + 1u],
               (int)(int8_t)amt[FPVOS_TX_AMT_TEMP_BASE + 4u * 16u + 2u], (unsigned)amt[FPVOS_TX_AMT_TEMP_BASE + 4u * 16u + 3u],
               (int)(int8_t)amt[FPVOS_TX_AMT_TEMP_BASE + 4u * 16u + 4u], (unsigned)amt[FPVOS_TX_AMT_TEMP_BASE + 4u * 16u + 5u],
               (int)(int8_t)amt[FPVOS_TX_AMT_TEMP_BASE + 4u * 16u + 6u], (unsigned)amt[FPVOS_TX_AMT_TEMP_BASE + 4u * 16u + 7u]);
        printf("board-probe: amt_rx(%uMHz): ok=(%d,%d) lna_on=[%d,%d,%d,%d,%d,%d] lna_byp=[%d,%d,%d,%d,%d,%d]\n",
               freq_khz / 1000u, ok_act, ok_byp,
               rx_act[0], rx_act[1], rx_act[2], rx_act[3], rx_act[4], rx_act[5],
               rx_byp[0], rx_byp[1], rx_byp[2], rx_byp[3], rx_byp[4], rx_byp[5]);
    }

    if (vmask == 0x07u) {
        struct fpvos_tx_temps synth_t;
        int16_t die_d10 = (tm_ok && tmbox.soc_die_d10 > -300 && tmbox.soc_die_d10 < 1200)
                              ? (int16_t)tmbox.soc_die_d10 : 400;
        fpvos_tx_temps_eval(40, 40, die_d10, &synth_t);
        static const uint32_t k_freqs[3] = { 5745000u, 5800000u, 5839000u };
        for (unsigned fi = 0u; fi < 3u; fi++) {
            for (uint8_t a = 0u; a < 4u; a++) {
                struct fpvos_tx_pwr_query q;
                memset(&q, 0, sizeof q);
                q.freq_khz = k_freqs[fi];
                q.ant_idx = a;
                q.pwr_mode = 2u;
                q.req_pwr_hdb = 20; /* +10.0 dBm dry-run */
                struct fpvos_tx_pwr_solution sol;
                fpvos_tx_pwr_solve(&q, pwr, rfnv, amt, vmask, 60, &synth_t, &sol);
                char rbuf[96];
                fpvos_tx_fmt_reject(sol.reject_mask, rbuf, sizeof rbuf);
                printf("board-probe: dry_solve f=%u ant=%u | rej=0x%x(%s) cap=%+.1f eff=%+.1f off=%+.2f amt=%+.1f calT=%dC idx=%2u rfic=0x%02x dig=0x%02x\n",
                       k_freqs[fi], (unsigned)a, sol.reject_mask, rbuf,
                       0.5 * (double)sol.pwr_bin_cap_hdb, 0.5 * (double)sol.eff_target_hdb,
                       0.25 * (double)sol.rfnv_ant_off_q2, 0.5 * (double)sol.amt_trim_hdb,
                       (int)sol.cal_temp_c, (unsigned)sol.gain_idx,
                       (unsigned)sol.rfic_tx_gain, (unsigned)sol.txdfe_dig_gain);
            }
        }
    }
    free(pwr);
    free(rfnv);
    free(amt);

    /* 3. RX-only 4-antenna tune & RF GPIO / L1C mailbox snapshot (zero TX). */
    s2_rx_stats rst;
    memset(&rst, 0, sizeof rst);
    if (s2_bridge_tune_5g(freq_khz / 1000u, 0x1004u, &rst, 5000) == 0) {
        usleep(50000);
        uint32_t gpio[3] = { 0, 0, 0 }, g2c = 0u;
        (void)s2_bridge_read_shm(0x5200c810u, gpio, sizeof gpio, 1000);
        (void)s2_bridge_read_shm(0x5200c82cu, &g2c, sizeof g2c, 1000);
        struct fpvos_l1c_mbox mb;
        memset(&mb, 0, sizeof mb);
        (void)s2_bridge_read_shm(FPVOS_L1C_MBOX_GLOBAL, &mb, sizeof mb, 1000);
        printf("board-probe: rx_tune f=%uMHz gpio=[B0=0x%02x B1=0x%02x B2=0x%02x C82C=0x%02x] rc=(%u,%u)\n",
               freq_khz / 1000u, gpio[0] & 0xffu, gpio[1] & 0xffu, gpio[2] & 0xffu, g2c & 0xffu,
               mb.rc_port[0], mb.rc_port[1]);
        printf("board-probe: rx_mbox trim=[%d,%d,%d,%d] gstep=[%u,%u,%u,%u] pwr=[%.1f,%.1f,%.1f,%.1f]dB\n",
               mb.rx_trim[0], mb.rx_trim[1], mb.rx_trim[2], mb.rx_trim[3],
               mb.gain_idx[0], mb.gain_idx[1], mb.gain_idx[2], mb.gain_idx[3],
               pwr_to_db(mb.rx_power[0]), pwr_to_db(mb.rx_power[1]),
               pwr_to_db(mb.rx_power[2]), pwr_to_db(mb.rx_power[3]));
    } else {
        printf("board-probe: rx_tune f=%uMHz FAILED\n", freq_khz / 1000u);
    }

    printf("board-probe: === PROBE COMPLETE (zero RF emitted, safe to share) ===\n");
    fflush(stdout);
    return 0;
}

/* "tx-safe temps": the sensors as the AP publishes them, once a second. Nothing is tuned and nothing is sent. */
static int tx_safe_temps(int seconds) {
    struct fpvos_l1c_temp t, first = { 0 };
    int reads = 0, faults = 0;
    for (int i = 0; i < seconds && !g_stop; i++) {
        sleep(1);
        if (s2_bridge_read_shm(FPVOS_L1C_TEMP_GLOBAL, &t, sizeof t, 1000) != 0 || t.magic != FPVOS_L1C_TEMP_MAGIC) {
            printf("temps: %3d s: no reading\n", i + 1);
            faults++;
            continue;
        }
        if (!reads++) first = t;
        if (t.pa_ch0_c == FPVOS_THERM_FAULT_PA_C || t.pa_ch1_c == FPVOS_THERM_FAULT_PA_C || t.soc_die_d10 == FPVOS_THERM_FAULT_DIE_D10) faults++;
        printf("temps: %3d s: PA0=%dC PA1=%dC die=%.1fC seq=(%u,%u,%u) raw=[", i + 1, (int)t.pa_ch0_c, (int)t.pa_ch1_c,
               0.1 * t.soc_die_d10, t.pa0_seq, t.pa1_seq, t.die_seq);
        for (int c = 0; c < 12; c++) printf("%s%u", c ? "," : "", t.adc_raw[c]);
        printf("] tsen=[%u,%u,%u,%u]\n", t.tsen_raw[0], t.tsen_raw[1], t.tsen_raw[2], t.tsen_raw[3]);
        fflush(stdout);
    }
    const int moving = reads > 1 && t.pa0_seq != first.pa0_seq && t.pa1_seq != first.pa1_seq && t.die_seq != first.die_seq;
    printf("temps: %d readings, %d faults, counters %s\n", reads, faults, moving ? "advance" : "DO NOT advance");
    return moving && !faults ? 0 : 1;
}

int cmd_tx_safe(int argc, char **argv) {
    const char *sub = (argc > 2 && argv[2][0] != '-') ? argv[2] : "audit";
    const char *reg_str = "auto";
    double cap_dbm = 12.5, req_dbm = 10.0;
    uint32_t freq_khz = 5839000u;
    const uint8_t tx_lane_base = (uint8_t)TG_S2DSP_TXDFE_5G_LANE;
    const uint8_t tx_lane_cnt  = 2u;
    uint8_t ant = TG_S2DSP_BOARD_N3 ? 0u : 2u, mode = 2u, mimo = 0u;
    int cal_lane_opt = -1;
    int32_t rx_gain = 0, probe_gain = 15;
    int sweep_all = 0, set_b2 = -1, watch_s = 0, six_s = 0;
    int seconds = 60;

    for (int i = 2; i < argc; i++) {
        if (!strncmp(argv[i], "--region=", 9)) reg_str = argv[i] + 9;
        else if (!strncmp(argv[i], "--cap-dbm=", 10)) cap_dbm = atof(argv[i] + 10);
        else if (!strncmp(argv[i], "--pwr-dbm=", 10)) req_dbm = atof(argv[i] + 10);
        else if (!strncmp(argv[i], "--freq=", 7)) freq_khz = (uint32_t)strtoul(argv[i] + 7, NULL, 0);
        else if (!strncmp(argv[i], "--ant=", 6)) ant = (uint8_t)strtoul(argv[i] + 6, NULL, 0);
        else if (!strncmp(argv[i], "--lane=", 7)) cal_lane_opt = atoi(argv[i] + 7);
        else if (!strncmp(argv[i], "--mode=", 7)) mode = (uint8_t)strtoul(argv[i] + 7, NULL, 0);
        else if (!strcmp(argv[i], "--mimo")) mimo = 1u;
        else if (!strncmp(argv[i], "--rx-gain=", 10)) rx_gain = atoi(argv[i] + 10);
        else if (!strncmp(argv[i], "--gain=", 7)) probe_gain = atoi(argv[i] + 7);
        else if (!strcmp(argv[i], "--all")) sweep_all = 1;
        else if (!strncmp(argv[i], "--b2=", 5)) set_b2 = (int)strtoul(argv[i] + 5, NULL, 0);
        else if (!strncmp(argv[i], "--watch=", 8)) watch_s = atoi(argv[i] + 8);
        else if (!strncmp(argv[i], "--six=", 6)) six_s = atoi(argv[i] + 6);
        else if (!strncmp(argv[i], "--seconds=", 10)) seconds = atoi(argv[i] + 10);
    }

    uint32_t reg_blk = FPVOS_TX_REGION_CE;
    int reg_auto = 1;
    char cc[4] = { 0 };
    if (fpvos_tx_parse_region(reg_str, &reg_blk, &reg_auto, cc) != 0) {
        fprintf(stderr, "tx-safe: invalid --region=%s (use auto|ce|fcc|0..14)\n", reg_str);
        return 2;
    }

    size_t ap_len = 0, l1c_len = 0;
    uint8_t *ap = fpvos_load_ap_image(&ap_len);
    uint8_t *l1c = fpvos_load_l1c_image(&l1c_len);
    if (!ap || !l1c) {
        free(ap); free(l1c);
        return 1;
    }
    const s2_load_plan plan = { .ap = ap, .ap_len = ap_len, .l1c = l1c, .l1c_len = l1c_len };
    int rc = 1;
    if (fpvos_radio_load(&plan, &g_stop) != 0) goto out;

    if (!strcmp(sub, "temps")) {
        rc = tx_safe_temps(seconds);
        goto restore;
    }

    /* Stage explicitly requested region if not auto-detected at boot. */
    if (!reg_auto && s2_bridge_tx_pwr_stage_region(reg_blk, 3000) != 0) {
        fprintf(stderr, "tx-safe: failed to stage pwr.bin region=%u\n", reg_blk);
        goto restore;
    }

    /* Zero-emission Sparrow2 board diagnostic (works on both G3 and N3; bypasses G3-only L1C TX_PWR_INIT). */
    if (!strcmp(sub, "board-probe")) {
        rc = run_board_probe(reg_blk, cc, freq_khz);
        goto restore;
    }

    int32_t cap_hdb = (int32_t)llround(cap_dbm * 2.0);
    struct fpvos_l1c_tx_tlm tlm;
    memset(&tlm, 0, sizeof tlm);
    if (s2_bridge_tx_pwr_init(reg_blk, cap_hdb, &tlm, 3000) != 0) {
        fprintf(stderr, "tx-safe: L1C calibration blob validation failed (valid_mask=0x%x)\n", tlm.valid_mask);
        goto restore;
    }

    if (!strcmp(sub, "solve")) {
        (void)s2_bridge_tx_pwr_set(freq_khz, ant, mode, mimo, 0u, (int8_t)llround(req_dbm * 2.0),
                                   0u, 1, &tlm, 2000);
        print_tlm_solve("tx-safe:", freq_khz, ant, req_dbm, &tlm);
        rc = (tlm.reject_mask == 0u) ? 0 : 1;
    } else if (!strcmp(sub, "ant-probe")) {
        rc = run_ant_probe(freq_khz, probe_gain, sweep_all, set_b2, watch_s, six_s);
    } else if (!strcmp(sub, "cal")) {
        uint8_t cal_lane = (cal_lane_opt >= 0) ? (uint8_t)cal_lane_opt
                                               : (uint8_t)(tx_lane_base + (ant & 1u));
        s2_rx_stats rst;
        if (s2_bridge_tune_5g(freq_khz / 1000u, 1u << cal_lane, &rst, 5000) == 0) {
            fpvos_tx_cal_result cres;
            rc = fpvos_tx_cal_run(cal_lane, rx_gain, 1, &cres);
        }
    } else {
        /* Full zero-emission dry-run audit (PA strictly disarmed: 0x5200c814 == 0x00). */
        int errs = 0;
        printf("tx-safe: === ZERO-EMISSION STOCK TX SAFETY AUDIT (region=%u cc=%s cap=%+.1f dBm, PA OFF) ===\n",
               reg_blk, cc, 0.5 * cap_hdb);
        int8_t pa0 = (int8_t)(tlm.temps_word & 0xffu);
        int8_t pa1 = (int8_t)((tlm.temps_word >> 8) & 0xffu);
        int16_t die = (int16_t)((tlm.temps_word >> 16) & 0xffffu);
        int ok1 = (tlm.valid_mask == 0x07u && (tlm.temp_flags & 1u) != 0u && (tlm.temp_flags & 4u) == 0u);
        printf("[audit 1/5] %s blobs=0x%x crc=0x%08x SARADC(PA0=%dC PA1=%dC Die=%.1fC valid=%u)\n",
               ok1 ? "PASS" : "FAIL", tlm.valid_mask, tlm.blob_crc, pa0, pa1, 0.1 * die, tlm.temp_flags & 1u);
        struct fpvos_l1c_temp tmbox;
        if (s2_bridge_read_shm(FPVOS_L1C_TEMP_GLOBAL, &tmbox, sizeof tmbox, 1000) == 0) {
            printf("  mbox: magic=0x%08x seq=(%u,%u,%u) stat=0x%08x ch0..11(raw)=[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u] tsen=[%u,%u,%u,%u]\n",
                   tmbox.magic, tmbox.pa0_seq, tmbox.pa1_seq, tmbox.die_seq, tmbox.saradc_stat,
                   tmbox.adc_raw[0], tmbox.adc_raw[1], tmbox.adc_raw[2], tmbox.adc_raw[3],
                   tmbox.adc_raw[4], tmbox.adc_raw[5], tmbox.adc_raw[6], tmbox.adc_raw[7],
                   tmbox.adc_raw[8], tmbox.adc_raw[9], tmbox.adc_raw[10], tmbox.adc_raw[11],
                   tmbox.tsen_raw[0], tmbox.tsen_raw[1], tmbox.tsen_raw[2], tmbox.tsen_raw[3]);
        }
        if (!ok1) errs++;

        /* Forbidden-channel 0x9c lockout */
        const uint32_t forb[2] = { 5725000u, 5845000u };
        for (int k = 0; k < 2; k++) {
            (void)s2_bridge_tx_pwr_set(forb[k], ant, 2u, 0u, 0u, 20, 0u, 1, &tlm, 2000);
            int ok = (tlm.reject_mask & FPVOS_TX_REJ_FORBIDDEN_CH) != 0u;
            printf("[audit 2/5] %s forbidden f=%u -> rej=0x%x\n", ok ? "PASS" : "FAIL", forb[k], tlm.reject_mask);
            if (!ok) errs++;
        }

        /* RX-only ANT4 & out-of-band 5400 MHz lockout */
        (void)s2_bridge_tx_pwr_set(5800000u, 4u, 2u, 0u, 0u, 20, 0u, 1, &tlm, 2000);
        int ok3a = (tlm.reject_mask & FPVOS_TX_REJ_BAD_ANT) != 0u;
        (void)s2_bridge_tx_pwr_set(5400000u, ant, 2u, 0u, 0u, 20, 0u, 1, &tlm, 2000);
        int ok3b = (tlm.reject_mask & FPVOS_TX_REJ_BAD_FREQ) != 0u;
        printf("[audit 3/5] %s topology/band gates (ANT4=%d OOB=%d)\n",
               (ok3a && ok3b) ? "PASS" : "FAIL", ok3a, ok3b);
        if (!ok3a || !ok3b) errs++;

        /* Per-antenna x 3-channel solver matrix (N3: ANT0..1, G3: ANT0..3) */
        const uint32_t freqs[3] = { 5745000u, 5800000u, 5839000u };
        const uint8_t max_ant = TG_S2DSP_BOARD_N3 ? 2u : 4u;
        for (int fi = 0; fi < 3; fi++) {
            for (uint8_t a = 0u; a < max_ant; a++) {
                (void)s2_bridge_tx_pwr_set(freqs[fi], a, 2u, 0u, 0u, 20, 0u, 1, &tlm, 2000);
                print_tlm_solve("[audit 4/5]", freqs[fi], a, 10.0, &tlm);
                if (tlm.reject_mask != 0u) errs++;
            }
        }

        /* Zero-emission PA-OFF internal TX->RX loopback IQMC + LO-leakage calibration (all TX lanes). */
        for (uint8_t li = 0u; li < tx_lane_cnt; li++) {
            uint8_t ln = (uint8_t)(tx_lane_base + li);
            s2_rx_stats rst;
            fpvos_tx_cal_result cres;
            memset(&cres, 0, sizeof cres);
            int ok5 = (s2_bridge_tune_5g(5839u, 1u << ln, &rst, 5000) == 0 &&
                       fpvos_tx_cal_run(ln, rx_gain, 1, &cres) == 0 &&
                       cres.irr_after_db > 35.0);
            printf("[audit 5/5] %s PA-OFF loopback lane=%u TX cal (IRR %.1f->%.1f dB, LO %.1f->%.1f dBc)\n",
                   ok5 ? "PASS" : "FAIL", (unsigned)ln, cres.irr_before_db, cres.irr_after_db,
                   cres.lo_before_dbc, cres.lo_after_dbc);
            if (!ok5) errs++;
        }

        printf("tx-safe: === AUDIT COMPLETE: %s (errors=%d) ===\n", errs ? "FAIL" : "ALL PASS", errs);
        rc = errs ? 1 : 0;
    }

restore:
    (void)fpvos_radio_stock();
out:
    free(ap);
    free(l1c);
    return rc;
}
