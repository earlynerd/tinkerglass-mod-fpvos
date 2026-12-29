/*
 * fpvos_tx_cal.c — Zero-emission internal RFIC1 TX->RX loopback calibration
 *                  (2-phase TX LO leakage + 1-tap TX IQMC + LO-flip TX/RX separation)
 *                  and `fpvos_view tx-safe` dry-run audit CLI.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include "fpvos_tx_cal.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fpvos_session.h"
#include "fpvos_view_internal.h"
#include "s2_loader.h"
#include "tg_fpvos_contract.h"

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

    /* Single-tone coherent DFT at +f and -f on the TX RFIC's ch0/ch1 slot of the 2-ant 16-bit pair. */
    const int16_t *iq = (const int16_t *)(const void *)rx_buf;
    const uint32_t slot = (lane == (uint8_t)(TG_S2DSP_TXDFE_5G_LANE + 1u)) ? 2u : 0u;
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
    if (lane != (uint8_t)TG_S2DSP_TXDFE_5G_LANE) return -1;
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
    int8_t pa0    = (int8_t)(t->temps_word & 0xffu);
    int8_t pa1    = (int8_t)((t->temps_word >> 8) & 0xffu);
    int16_t die   = (int16_t)((t->temps_word >> 16) & 0xffffu);
    printf("%s f=%u ant=%u req=%+.1f | rej=0x%x(%s) | cap=%+.1f eff=%+.1f off=%+.2f amt=%+.1f calT=%dC tcomp=%+.1f | "
           "idx=%2u rfic=0x%02x dig=0x%02x res=(%02x,%02x) | THERM(PA0=%dC PA1=%dC Die=%.1fC)\n",
           tag, freq_khz, ant, req_dbm, t->reject_mask, rbuf,
           0.5 * regcap, 0.5 * efftgt, 0.25 * antoff, 0.5 * amttrm, calt, 0.5 * tcomp,
           idx, rfic, dgain, res45, res41, pa0, pa1, 0.1 * die);
}

int cmd_tx_safe(int argc, char **argv) {
    const char *sub = (argc > 2 && argv[2][0] != '-') ? argv[2] : "audit";
    const char *reg_str = "auto";
    double cap_dbm = 12.5, req_dbm = 10.0;
    uint32_t freq_khz = 5839000u;
    const uint8_t tx_lane = (uint8_t)TG_S2DSP_TXDFE_5G_LANE;
    const uint8_t tx_ant_def = TG_S2DSP_BOARD_N3 ? 0u : 2u;
    const uint8_t tx_ant_cnt = TG_S2DSP_BOARD_N3 ? 2u : 4u;
    uint8_t ant = tx_ant_def, mode = 2u, mimo = 0u;
    int32_t rx_gain = 0;

    for (int i = 2; i < argc; i++) {
        if (!strncmp(argv[i], "--region=", 9)) reg_str = argv[i] + 9;
        else if (!strncmp(argv[i], "--cap-dbm=", 10)) cap_dbm = atof(argv[i] + 10);
        else if (!strncmp(argv[i], "--pwr-dbm=", 10)) req_dbm = atof(argv[i] + 10);
        else if (!strncmp(argv[i], "--freq=", 7)) freq_khz = (uint32_t)strtoul(argv[i] + 7, NULL, 0);
        else if (!strncmp(argv[i], "--ant=", 6)) ant = (uint8_t)strtoul(argv[i] + 6, NULL, 0);
        else if (!strncmp(argv[i], "--mode=", 7)) mode = (uint8_t)strtoul(argv[i] + 7, NULL, 0);
        else if (!strcmp(argv[i], "--mimo")) mimo = 1u;
        else if (!strncmp(argv[i], "--rx-gain=", 10)) rx_gain = atoi(argv[i] + 10);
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

    /* Stage explicitly requested region if not auto-detected at boot. */
    if (!reg_auto && s2_bridge_tx_pwr_stage_region(reg_blk, 3000) != 0) {
        fprintf(stderr, "tx-safe: failed to stage pwr.bin region=%u\n", reg_blk);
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
    } else if (!strcmp(sub, "cal")) {
        s2_rx_stats rst;
        if (s2_bridge_tune_5g(freq_khz / 1000u, 1u << tx_lane, &rst, 5000) == 0) {
            fpvos_tx_cal_result cres;
            rc = fpvos_tx_cal_run(tx_lane, rx_gain, 1, &cres);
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
            (void)s2_bridge_tx_pwr_set(forb[k], tx_ant_def, 2u, 0u, 0u, 20, 0u, 1, &tlm, 2000);
            int ok = (tlm.reject_mask & FPVOS_TX_REJ_FORBIDDEN_CH) != 0u;
            printf("[audit 2/5] %s forbidden f=%u -> rej=0x%x\n", ok ? "PASS" : "FAIL", forb[k], tlm.reject_mask);
            if (!ok) errs++;
        }

        /* RX-only antenna & out-of-band 5400 MHz lockout */
        (void)s2_bridge_tx_pwr_set(5800000u, tx_ant_cnt, 2u, 0u, 0u, 20, 0u, 1, &tlm, 2000);
        int ok3a = (tlm.reject_mask & FPVOS_TX_REJ_BAD_ANT) != 0u;
        (void)s2_bridge_tx_pwr_set(5400000u, tx_ant_def, 2u, 0u, 0u, 20, 0u, 1, &tlm, 2000);
        int ok3b = (tlm.reject_mask & FPVOS_TX_REJ_BAD_FREQ) != 0u;
        printf("[audit 3/5] %s topology/band gates (ANT%u=%d OOB=%d)\n",
               (ok3a && ok3b) ? "PASS" : "FAIL", (unsigned)tx_ant_cnt, ok3a, ok3b);
        if (!ok3a || !ok3b) errs++;

        /* TX-antenna x 3-channel solver matrix */
        const uint32_t freqs[3] = { 5745000u, 5800000u, 5839000u };
        for (int fi = 0; fi < 3; fi++) {
            for (uint8_t a = 0u; a < tx_ant_cnt; a++) {
                (void)s2_bridge_tx_pwr_set(freqs[fi], a, 2u, 0u, 0u, 20, 0u, 1, &tlm, 2000);
                print_tlm_solve("[audit 4/5]", freqs[fi], a, 10.0, &tlm);
                if (tlm.reject_mask != 0u) errs++;
            }
        }

        /* Zero-emission PA-OFF internal TX->RX loopback IQMC + LO-leakage calibration */
        s2_rx_stats rst;
        fpvos_tx_cal_result cres;
        int ok5 = (s2_bridge_tune_5g(5839u, 1u << tx_lane, &rst, 5000) == 0 &&
                   fpvos_tx_cal_run(tx_lane, rx_gain, 1, &cres) == 0 &&
                   cres.irr_after_db > 35.0);
        printf("[audit 5/5] %s PA-OFF loopback TX cal (IRR %.1f->%.1f dB, LO %.1f->%.1f dBc)\n",
               ok5 ? "PASS" : "FAIL", cres.irr_before_db, cres.irr_after_db,
               cres.lo_before_dbc, cres.lo_after_dbc);
        if (!ok5) errs++;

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
