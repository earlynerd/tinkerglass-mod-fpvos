/*
 * fpvos_cmd_txcal.c — fpvos_view tx-cal: measure the on-air start of a timed Sparrow2 TX burst.
 *
 * Fires single TXDFE2 bursts (Goggles 3 Band-4 minimum gain, RFIC0 5G ch0) through the L1C RFC
 * splice with a chosen leading wait (ar8030_tx.h RFC layout contract) while streaming FIQ1 from
 * RFIC1 RX (default --ant-rx=0, unmuted during RFIC0 TX), finds our own TX leakage in the capture,
 * and prints measured-minus-intended start for each shot plus a linear fit against the wait.
 * The intercept is the correction to add to contract.json s2dsp.rfc_start_latency_ticks; slope ~0.
 *
 *   fpvos_view tx-cal [--live-tx] [--tx-gain=0x80] [--channel=N] [--ant-rx=0] [--shots=5]
 *                     [--latency=TICKS] [--assets=DIR] [--no-lock] [--frames=48]
 *                     [--wait=TICKS] [--burst=SAMPLES] [--gap-ms=300] [--no-txdfe]
 *                     [--wave=FILE (raw complex int16)] [--save=PREFIX (per-shot .fiq + .txt)]
 *
 * Isolation (live stall debugging): --wait forces the leading wait (2..131070 ticks), --burst
 * shortens the TX window (multiple of 1024 samples), --no-txdfe runs the live RFIC/GPIO program
 * without a TXDFE submit. After every shot the L1C counters are read; when stock L1C stops
 * advancing (no IPC / RFC calls) the run prints the state, stops shooting and restores stock.
 *
 * Suggested run plan: dryrun; --live-tx --no-txdfe --wait=2; --live-tx --burst=10240 --wait=2;
 * --live-tx --wait=2; --live-tx (computed waits).
 *
 * Without --live-tx the RFC splice carries a benign SPI no-op (DRYRUN): only the splice
 * execution timestamp is reported, nothing radiates.
 *
 * Capture during TX needs the AP bridge to return from CMD_RFC_SPLICE right after arming when
 * target_sf bit 30 (TXCAL_SPLICE_ASYNC) is set, answering status 2 ("armed"); the result is
 * then read back from the L1C RFC mailbox. A bridge that waits for the fire (status 1) is
 * detected and reported: the FIQ1 capture then starts after the burst.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "ar8030_tx.h"
#include "fpvos_link.h"
#include "fpvos_reply.h"
#include "fpvos_rx.h"
#include "fpvos_session.h"
#include "fpvos_view_internal.h"
#include "open8030_mac.h"
#include "s2_loader.h"
#include "tg_fpvos_contract.h"

#define TXCAL_SPLICE_ASYNC     0x40000000u /* AP flag: arm and return (status 2) */
#define TXCAL_RFC_CMD_BASE     ((uint32_t)TG_S2DSP_L1C_RFC_CMD_BASE)
#define TXCAL_MAX_SHOTS        16
#define TXCAL_BLOCK            16u          /* power blocks of 16 samples (~1.04 us) */
#define TXCAL_TICKS_PER_SAMPLE 8

static void dump_l1c_assert(void) {
    uint32_t flag_w = 0u, info[2] = { 0u, 0u }, irq_sts = 0u, txd2[14] = { 0 };
    int ok_f = (s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_ASSERT_FLAG_SHM, &flag_w, 4u, 1000) == 0);
    int ok_i = (s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_ASSERT_INFO_SHM, info, sizeof info, 1000) == 0);
    int ok_q = (s2_bridge_read_shm((uint32_t)TG_S2DSP_TXDFE_IRQ_STS_MMIO, &irq_sts, 4u, 1000) == 0);
    int ok_d = (s2_bridge_read_shm((uint32_t)TG_S2DSP_TXDFE_5G_MMIO + 0x3cu, txd2, sizeof txd2, 1000) == 0);
    if (ok_f && ok_i) {
        printf("    l1c assert: flag=%u file=0x%x line=0x%x", flag_w & 0xffu, info[0], info[1]);
    } else {
        printf("    l1c assert: unreadable (flag %s, info %s)", ok_f ? "ok" : "refused", ok_i ? "ok" : "refused");
    }
    if (ok_q) printf(" txdfe_irq_sts=0x%08x", irq_sts);
    else printf(" txdfe_irq_sts=unreadable");
    if (ok_d) printf(" txdfe2(fsm=0x%x pend=0x%08x db=%u r68=0x%x sts=%u tag=0x%02x)\n",
                     txd2[0], txd2[2], txd2[10], txd2[11], txd2[12], txd2[13] & 0xffu);
    else printf("\n");
}

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int cmp_dbl(const void *a, const void *b) {
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

static double g_txcal_tone_hz = 250e3;
static double g_txcal_amp = 1800.0;
static const char *g_txcal_wave = NULL; /* --wave=FILE: raw complex int16 samples at FPVOS_REPLY_TX_HZ to play instead */

/* Test waveform: with --assets a reply to address 0, else a +g_txcal_tone_hz tone burst. */
static size_t build_waveform(const char *assets_dir, ar8030_ci16 *out, size_t cap, double *energy_lead_us,
                             const char **what) {
    size_t n = cap < FPVOS_REPLY_OUT_SAMPLES ? cap : FPVOS_REPLY_OUT_SAMPLES;
    n &= ~(size_t)1023u;
    if (g_txcal_wave) {
        FILE *wf = fopen(g_txcal_wave, "rb");
        if (wf) {
            memset(out, 0, n * sizeof *out);
            size_t got = fread(out, sizeof *out, n, wf);
            fclose(wf);
            if (got > 0u) {
                *energy_lead_us = 0.0;
                *what = g_txcal_wave;
                return n;
            }
        }
        fprintf(stderr, "tx-cal: cannot read --wave=%s, using the default waveform\n", g_txcal_wave);
    }
    if (assets_dir && *assets_dir) {
        ar8030_ci16 *full = calloc(FPVOS_REPLY_OUT_SAMPLES, sizeof *full);
        const uint8_t none[4] = { 0 };
        uint8_t seq = 0u, packet[FPVOS_REPLY_PACKET_MAX], ctl[7], bits[FPVOS_REPLY_SYMBOLS * FPVOS_REPLY_TONES];
        fpvos_link link;
        fpvos_link_init(&link, none, 0u, 0, 0u);
        link.have_air = 1;
        const size_t len = fpvos_link_next(&link, &seq, packet, ctl);
        const int ok = full && fpvos_reply_bits(seq, ctl, packet, len, bits) == 0 &&
                       fpvos_reply_wave(0u, bits, -493312.5, 500.0f, full, FPVOS_REPLY_OUT_SAMPLES) != 0u;
        if (ok) memcpy(out, full, n * sizeof *out);
        free(full);
        if (ok) {
            *energy_lead_us = FPVOS_REPLY_LEAD_US;
            *what = "a reply to nobody";
            return n;
        }
    }
    for (size_t i = 0; i < n; i++) {
        double a = 2.0 * 3.14159265358979323846 * g_txcal_tone_hz * (double)i / FPVOS_REPLY_TX_HZ;
        out[i].i = (int16_t)lrint(g_txcal_amp * cos(a));
        out[i].q = (int16_t)lrint(g_txcal_amp * sin(a));
    }
    *energy_lead_us = 0.0;
    *what = "tone";
    return n;
}

typedef struct {
    uint8_t *buf;
    uint32_t frames;
} txcal_cap;

static int g_txcal_env = 0; /* --env: print per-shot power envelope */

/* Leakage onset (linear 122.88 MHz ticks) inside [win_lo, win_hi]; -1 if none. */
static int64_t find_onset(const txcal_cap *cap, int64_t win_lo, int64_t win_hi, double *snr_db,
                          double *all_snr_db, double *all_pk_us, int64_t want_ref) {
    size_t blocks_per_slot = (S2_FIQ_PAYLOAD_BYTES / 4u) / TXCAL_BLOCK;
    size_t nb = (size_t)cap->frames * blocks_per_slot;
    double *pw = calloc(nb, sizeof *pw);
    int64_t *tk = calloc(nb, sizeof *tk);
    double *sorted = calloc(nb, sizeof *sorted);
    int64_t onset = -1;
    if (!pw || !tk || !sorted) goto out;

    int64_t base = -1;
    size_t m = 0;
    for (uint32_t f = 0; f < cap->frames; f++) {
        const uint8_t *slot = cap->buf + (size_t)f * S2_FIQ_SLOT_BYTES;
        if (rd32(slot + 4u) != S2_FIQ_MAGIC) continue;
        /* bb28 stamps the end of the 1.000 ms DMA: sample 0 = bb28 - 122,880 ticks */
        int64_t t_end = (int64_t)ar8030_bb28_to_ticks(rd32(slot + 12u));
        if (base < 0) base = t_end;
        int64_t d = t_end - base; /* unwrap against the first slot */
        int64_t per = (int64_t)AR8030_BB28_PERIOD_TICKS;
        while (d < -per / 2) d += per;
        while (d > per / 2) d -= per;
        int64_t t0 = base + d - (int64_t)AR8030_BB28_TICKS_PER_SF;
        const ar8030_ci16 *iq = (const ar8030_ci16 *)(const void *)(slot + 64u);
        for (size_t b = 0; b < blocks_per_slot; b++) {
            double e = 0;
            for (size_t k = 0; k < TXCAL_BLOCK; k++) {
                double i = iq[b * TXCAL_BLOCK + k].i, q = iq[b * TXCAL_BLOCK + k].q;
                e += i * i + q * q;
            }
            pw[m] = e / TXCAL_BLOCK;
            tk[m] = t0 + (int64_t)(b * TXCAL_BLOCK) * TXCAL_TICKS_PER_SAMPLE;
            m++;
        }
    }
    if (m == 0) goto out;
    /* compare window ticks against the capture's own (possibly wrapped) timeline */
    int64_t per = (int64_t)AR8030_BB28_PERIOD_TICKS;
    int64_t ref = tk[0];
    while (win_lo - ref > per / 2) { win_lo -= per; win_hi -= per; want_ref -= per; }
    while (win_lo - ref < -per / 2) { win_lo += per; win_hi += per; want_ref += per; }

    double all_pk = 0.0;
    int64_t all_tk = ref;
    for (size_t i = 0; i < m; i++) {
        sorted[i] = pw[i];
        if (pw[i] > all_pk) { all_pk = pw[i]; all_tk = tk[i]; }
    }
    qsort(sorted, m, sizeof *sorted, cmp_dbl);
    double all_fl = sorted[m / 5] + 1.0;
    if (all_snr_db) *all_snr_db = 10.0 * log10((all_pk + 1.0) / all_fl);
    if (all_pk_us) *all_pk_us = (double)(all_tk - want_ref) / AR8030_S2_TICKS_PER_US;
    if (g_txcal_env) {
        /* power envelope relative to the capture floor: -100..+1900 us in 100 us bins */
        double bins[20] = { 0 };
        int cnt[20] = { 0 };
        for (size_t i = 0; i < m; i++) {
            double us = (double)(tk[i] - want_ref) / AR8030_S2_TICKS_PER_US;
            int b = (int)floor((us + 100.0) / 100.0);
            if (b < 0 || b >= 20) continue;
            bins[b] += pw[i];
            cnt[b]++;
        }
        /* Coherent tone check (+250 kHz / -250 kHz / DC) + 256-pt AC peak search over [+200..+1500 us]
         * plus a 256-pt AC peak search at [+10..+27 us] to see what the 0..+100 us spike actually is! */
        double dc_i = 0, dc_q = 0, p_i = 0, p_q = 0, m_i = 0, m_q = 0, tot_p = 0;
        double s256_i[256] = { 0 }, s256_q[256] = { 0 };
        double e256_i[256] = { 0 }, e256_q[256] = { 0 };
        double fine[20] = { 0 };
        int fcnt[20] = { 0 };
        size_t nt = 0, ne = 0;
        for (uint32_t f = 0; f < cap->frames; f++) {
            const uint8_t *slot = cap->buf + (size_t)f * S2_FIQ_SLOT_BYTES;
            if (rd32(slot + 4u) != S2_FIQ_MAGIC) continue;
            int64_t t_end = (int64_t)ar8030_bb28_to_ticks(rd32(slot + 12u));
            int64_t d = t_end - base;
            while (d < -per / 2) d += per;
            while (d > per / 2) d -= per;
            int64_t t0 = base + d - (int64_t)AR8030_BB28_TICKS_PER_SF;
            const ar8030_ci16 *iq = (const ar8030_ci16 *)(const void *)(slot + 64u);
            for (size_t k = 0; k < S2_FIQ_PAYLOAD_BYTES / 4u; k++) {
                int64_t ts = t0 + (int64_t)k * TXCAL_TICKS_PER_SAMPLE;
                double us = (double)(ts - want_ref) / AR8030_S2_TICKS_PER_US;
                double si = iq[k].i, sq = iq[k].q;
                if (us >= -50.0 && us < 150.0) {
                    int fb = (int)floor((us + 50.0) / 10.0);
                    if (fb >= 0 && fb < 20) { fine[fb] += si * si + sq * sq; fcnt[fb]++; }
                }
                if (us >= 50.0 && ne < 256u) {
                    e256_i[ne] = si;
                    e256_q[ne] = sq;
                    ne++;
                }
                if (us < 100.0 || us > 750.0) continue;
                double f_chk = (g_txcal_tone_hz > 1.0) ? g_txcal_tone_hz : 1920e3;
                double a = 2.0 * 3.14159265358979323846 * f_chk * (double)nt / 15.36e6;
                double ca = cos(a), sa = sin(a);
                dc_i += si; dc_q += sq;
                p_i += si * ca + sq * sa; p_q += sq * ca - si * sa;
                m_i += si * ca - sq * sa; m_q += sq * ca + si * sa;
                tot_p += si * si + sq * sq;
                if (nt >= 2048u && nt < 2304u) {
                    s256_i[nt - 2048u] = si;
                    s256_q[nt - 2048u] = sq;
                }
                nt++;
            }
        }
        double ac_pk_p = 0.0, e_pk_p = 0.0;
        int ac_pk_bin = 0, e_pk_bin = 0;
        double top_p[4] = { 0, 0, 0, 0 };
        int top_b[4] = { 0, 0, 0, 0 };
        if (nt >= 2304u) {
            for (int bin = 0; bin < 256; bin++) {
                double re = 0.0, im = 0.0;
                for (int n2 = 0; n2 < 256; n2++) {
                    double a = 2.0 * 3.14159265358979323846 * (double)(bin * n2) / 256.0;
                    double ca = cos(a), sa = sin(a);
                    re += s256_i[n2] * ca + s256_q[n2] * sa;
                    im += s256_q[n2] * ca - s256_i[n2] * sa;
                }
                double bp = (re * re + im * im) / (256.0 * 256.0);
                if (bin > 0 && bp > ac_pk_p) { ac_pk_p = bp; ac_pk_bin = bin; }
                for (int r = 0; r < 4; r++) {
                    if (bp > top_p[r]) {
                        for (int k2 = 3; k2 > r; k2--) { top_p[k2] = top_p[k2 - 1]; top_b[k2] = top_b[k2 - 1]; }
                        top_p[r] = bp; top_b[r] = bin;
                        break;
                    }
                }
            }
        }
        if (ne == 256u) {
            for (int bin = 1; bin < 256; bin++) {
                double re = 0.0, im = 0.0;
                for (int n2 = 0; n2 < 256; n2++) {
                    double a = 2.0 * 3.14159265358979323846 * (double)(bin * n2) / 256.0;
                    double ca = cos(a), sa = sin(a);
                    re += e256_i[n2] * ca + e256_q[n2] * sa;
                    im += e256_q[n2] * ca - e256_i[n2] * sa;
                }
                double bp = (re * re + im * im) / (256.0 * 256.0);
                if (bp > e_pk_p) { e_pk_p = bp; e_pk_bin = bin; }
            }
        }
        int ac_s = (ac_pk_bin <= 128) ? ac_pk_bin : (ac_pk_bin - 256);
        int e_s  = (e_pk_bin <= 128)  ? e_pk_bin  : (e_pk_bin - 256);
        double ac_khz = (double)ac_s * (15360.0 / 256.0);
        double e_khz  = (double)e_s  * (15360.0 / 256.0);
        double dc_p = nt ? (dc_i * dc_i + dc_q * dc_q) / ((double)nt * (double)nt) : 0.0;
        double pp   = nt ? (p_i * p_i + p_q * p_q) / ((double)nt * (double)nt) : 0.0;
        double mp   = nt ? (m_i * m_i + m_q * m_q) / ((double)nt * (double)nt) : 0.0;
        double tp   = nt ? tot_p / (double)nt : 0.0;
        printf("    env(fl=%.0f, +f=%.1f -f=%.1f ac=%.1f@%+.0fk e10=%.1f@%+.0fk dc=%.1f tot=%.1f):",
               all_fl,
               10.0 * log10((pp + 1e-6) / all_fl),
               10.0 * log10((mp + 1e-6) / all_fl),
               10.0 * log10((ac_pk_p + 1e-6) / all_fl), ac_khz,
               10.0 * log10((e_pk_p + 1e-6) / all_fl), e_khz,
               10.0 * log10((dc_p + 1e-6) / all_fl),
               10.0 * log10((tp + 1e-6) / all_fl));
        for (int b = 0; b < 20; b++)
            printf(" %+.0f", cnt[b] ? 10.0 * log10((bins[b] / cnt[b] + 1.0) / all_fl) : -99.0);
        printf("\n    fine(-50..+150us @10us):");
        for (int b = 0; b < 20; b++)
            printf(" %+.0f", fcnt[b] ? 10.0 * log10((fine[b] / fcnt[b] + 1.0) / all_fl) : -99.0);
        printf("\n    dft4:");
        for (int r = 0; r < 4; r++) {
            int sb = (top_b[r] <= 128) ? top_b[r] : (top_b[r] - 256);
            printf(" %.1f@%+.0fk", 10.0 * log10((top_p[r] + 1e-6) / all_fl), (double)sb * (15360.0 / 256.0));
        }
        printf(" iq0..7:");
        for (int r = 0; r < 8; r++) printf(" (%d,%d)", (int)s256_i[r], (int)s256_q[r]);
        printf("\n");
    }

    size_t ns = 0;
    double peak = 0;
    for (size_t i = 0; i < m; i++) {
        if (tk[i] < win_lo || tk[i] > win_hi) continue;
        sorted[ns++] = pw[i];
        if (pw[i] > peak) peak = pw[i];
    }
    if (ns < 16) goto out;
    qsort(sorted, ns, sizeof *sorted, cmp_dbl);
    double floor_p = sorted[ns / 5] + 1.0;
    double thr = floor_p * 4.0; /* +6 dB over floor: catches Band-4 min-gain OTA plateau on ant 3 */
    if (peak < floor_p * 6.0) goto out; /* < +7.8 dB: nothing that looks like our burst */
    for (size_t i = 1; i + 2 < m; i++) {
        if (tk[i] < win_lo || tk[i] > win_hi) continue;
        /* require 3 consecutive blocks above threshold, refine to the sample */
        if (pw[i] > thr && pw[i + 1] > thr && pw[i + 2] > thr && pw[i - 1] <= thr) {
            onset = tk[i];
            break;
        }
    }
    if (snr_db) *snr_db = 10.0 * log10(peak / floor_p);
out:
    free(pw);
    free(tk);
    free(sorted);
    return onset;
}

static int parse_rffe_opt(const char *s, ar8030_s2_rfc_tx_fe_opts *fe) {
    unsigned port = 0, usid = 0, txm = 0, rxm = 0;
    if (sscanf(s, "%u:%u:%x:%x", &port, &usid, &txm, &rxm) != 4 ||
        port > 3u || usid > 15u || txm > 0xffu || rxm > 0xffu) {
        return -1;
    }
    fe->rffe_en      = 1u;
    fe->rffe_port    = (uint8_t)port;
    fe->rffe_usid    = (uint8_t)usid;
    fe->rffe_tx_mode = (uint8_t)txm;
    fe->rffe_rx_mode = (uint8_t)rxm;
    return 0;
}

static int parse_strobe_opt(const char *s, ar8030_s2_rfc_tx_fe_opts *fe) {
    unsigned r0 = 0, r1 = 0;
    int n = sscanf(s, "%x,%x", &r0, &r1);
    if (n < 1 || r0 > 0xffu || r1 > 0xffu) return -1;
    fe->tx_strobe_reg[0] = (uint8_t)r0;
    fe->tx_strobe_reg[1] = (uint8_t)((n >= 2) ? r1 : 0u);
    return 0;
}

int cmd_tx_cal(int argc, char **argv) {
    uint8_t ch = (uint8_t)TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
    int live_tx = 0, try_lock = 1, n_shots = 5, no_txdfe = 0, gap_ms = 300;
    long force_wait = -1, burst = 0;
    int dump_prog = 0, prog_variant = 0;
    uint8_t chain_mask = 1u, spi_port = AR8030_S2_TX_5G_SPI_PORT; /* G3: TXDFE2 + AFE_TX2 -> RFIC on SPI1 + Bank1 FEM 0x57 */
    uint8_t tx_gain = AR8030_S2_TX_GAIN_SAFE_MIN;
    uint32_t ant_rx = 3u, n_frames = 48u;
    int32_t latency = AR8030_S2_RFC_START_LATENCY_TICKS;
    const char *lite_env = getenv("FPVOS_L1C_LITE");
    int l1c_lite = (lite_env && atoi(lite_env) != 0);
    int lat_explicit = 0;
    const char *assets_dir = NULL, *save_prefix = NULL;
    ar8030_s2_rfc_tx_fe_opts fe;
    memset(&fe, 0, sizeof fe);
    fe.fem_bank1_en = 1u;
    fe.fem_bank1_tx = 0x57u;
    fe.fem_bank1_rx = 0x4bu;
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--live-tx")) live_tx = 1;
        else if (!strcmp(argv[i], "--no-lock")) try_lock = 0;
        else if (!strcmp(argv[i], "--no-txdfe")) no_txdfe = 1;
        else if (!strcmp(argv[i], "--no-gpio")) fe.no_gpio = 1;
        else if (!strcmp(argv[i], "--afe-gpio")) fe.afe_gpio_en = 1;
        else if (!strcmp(argv[i], "--no-fem")) fe.fem_bank1_en = 0u;
        else if (!strncmp(argv[i], "--fem2=", 7)) {
            unsigned t2 = 0, r2 = 0;
            if (sscanf(argv[i] + 7, "%x:%x", &t2, &r2) == 2 && t2 <= 0xffu && r2 <= 0xffu) {
                fe.fem_bank2_en = 1u; fe.fem_bank2_tx = (uint8_t)t2; fe.fem_bank2_rx = (uint8_t)r2;
            }
        }
        else if (!strcmp(argv[i], "--tx-tank")) fe.tx_bank_init = 1u;
        else if (!strcmp(argv[i], "--tx-bank-init")) fe.tx_bank_init = 2u;
        else if (!strcmp(argv[i], "--tx-wake")) fe.tx_wake = 1u;
        else if (!strcmp(argv[i], "--tx-aux")) fe.tx_aux = 1u;
        else if (!strcmp(argv[i], "--rx-off")) fe.rx_off = 1u;
        else if (!strncmp(argv[i], "--tx-route=", 11)) fe.tx_route = (uint8_t)strtoul(argv[i] + 11, NULL, 16);
        else if (!strcmp(argv[i], "--fem-tx")) { fe.fem_bank1_en = 1; fe.fem_bank1_tx = 0x57u; fe.fem_bank1_rx = 0x4bu; }
        else if (!strncmp(argv[i], "--fem-tx=", 9)) {
            fe.fem_bank1_en = 1;
            fe.fem_bank1_tx = (uint8_t)strtoul(argv[i] + 9, NULL, 16);
            fe.fem_bank1_rx = 0x4bu;
        }
        else if (!strcmp(argv[i], "--env")) g_txcal_env = 1;
        else if (!strcmp(argv[i], "--dump-prog")) dump_prog = 1;
        else if (!strncmp(argv[i], "--chain-mask=", 13)) {
            chain_mask = (uint8_t)strtoul(argv[i] + 13, NULL, 0);
            if (chain_mask < 1u || chain_mask > 3u) { fprintf(stderr, "tx-cal: --chain-mask=1..3\n"); return 2; }
        }
        else if (!strncmp(argv[i], "--spi-port=", 11)) {
            unsigned long p = strtoul(argv[i] + 11, NULL, 0);
            if (p > 1u) { fprintf(stderr, "tx-cal: --spi-port=0|1\n"); return 2; }
            spi_port = (uint8_t)p;
        }
        else if (!strncmp(argv[i], "--prog=", 7)) {
            /* bench isolation of the live program's middle section (header/wait/tail kept):
             * spi = RFIC SPI bursts only, gate = TX gate/trigger + burst wait only, rx = RX-restore SPI only */
            const char *v = argv[i] + 7;
            prog_variant = !strcmp(v, "spi") ? 1 : !strcmp(v, "gate") ? 2 : !strcmp(v, "rx") ? 3
                         : !strcmp(v, "gate-on") ? 4 : !strcmp(v, "gate-off") ? 5 : -1;
            if (prog_variant < 0) { fprintf(stderr, "tx-cal: --prog=spi|gate|rx|gate-on|gate-off\n"); return 2; }
        }
        else if (!strncmp(argv[i], "--wait=", 7)) {
            force_wait = strtol(argv[i] + 7, NULL, 0);
            if (force_wait < (long)AR8030_S2_RFC_WAIT_MIN || force_wait > (long)AR8030_S2_RFC_WAIT_MAX) {
                fprintf(stderr, "tx-cal: --wait must be %u..%u ticks\n",
                        (unsigned)AR8030_S2_RFC_WAIT_MIN, (unsigned)AR8030_S2_RFC_WAIT_MAX);
                return 2;
            }
        } else if (!strncmp(argv[i], "--burst=", 8)) {
            burst = strtol(argv[i] + 8, NULL, 0);
            if (burst < 1024 || burst > (long)AR8030_S2_TXDFE_MAX_SAMPLES || (burst % 1024) != 0) {
                fprintf(stderr, "tx-cal: --burst must be a multiple of 1024 in 1024..%u samples\n",
                        (unsigned)AR8030_S2_TXDFE_MAX_SAMPLES);
                return 2;
            }
        } else if (!strncmp(argv[i], "--gap-ms=", 9)) {
            gap_ms = atoi(argv[i] + 9);
            if (gap_ms < 20) gap_ms = 20;
            if (gap_ms > 5000) gap_ms = 5000;
        }
        else if (!strncmp(argv[i], "--tx-gain=", 10)) {
            unsigned long g = strtoul(argv[i] + 10, NULL, 0);
            if (!ar8030_s2_tx_gain_is_safe((uint8_t)g) || g > 0xffu) {
                fprintf(stderr, "tx-cal: unsafe --tx-gain=0x%lx rejected (allowed 0x%02x..0x%02x)\n",
                        g, AR8030_S2_TX_GAIN_SAFE_MIN, AR8030_S2_TX_GAIN_SAFE_MAX);
                return 2;
            }
            tx_gain = (uint8_t)g;
        } else if (!strncmp(argv[i], "--channel=", 10)) {
            int v = atoi(argv[i] + 10);
            if (v >= 0 && v < (int)OPEN8030_CHANNEL_COUNT) ch = (uint8_t)v;
        } else if (!strncmp(argv[i], "--ant-rx=", 9)) {
            int a = atoi(argv[i] + 9);
            if (a >= 0 && a < 4) {
                ant_rx = (uint32_t)a;
            } else {
                fprintf(stderr, "tx-cal: --ant-rx must be 0..3 (0..1 = RFIC1 unmuted RX)\n");
                return 2;
            }
        } else if (!strncmp(argv[i], "--shots=", 8)) {
            n_shots = atoi(argv[i] + 8);
        } else if (!strncmp(argv[i], "--frames=", 9)) {
            int v = atoi(argv[i] + 9);
            if (v >= 16 && v <= 256) n_frames = (uint32_t)v;
        } else if (!strncmp(argv[i], "--latency=", 10)) {
            latency = (int32_t)strtol(argv[i] + 10, NULL, 0);
            lat_explicit = 1;
        } else if (!strcmp(argv[i], "--l1c-lite")) {
            l1c_lite = 1;
        } else if (!strncmp(argv[i], "--assets=", 9)) {
            assets_dir = argv[i] + 9;
        } else if (!strncmp(argv[i], "--wave=", 7)) {
            g_txcal_wave = argv[i] + 7;
        } else if (!strncmp(argv[i], "--save=", 7)) {
            save_prefix = argv[i] + 7;
        } else if (!strncmp(argv[i], "--rffe=", 7)) {
            if (parse_rffe_opt(argv[i] + 7, &fe) != 0) {
                fprintf(stderr, "tx-cal: bad --rffe=PORT:USID:TXHEX:RXHEX\n");
                return 2;
            }
        } else if (!strncmp(argv[i], "--tx-strobe=", 12)) {
            if (parse_strobe_opt(argv[i] + 12, &fe) != 0) {
                fprintf(stderr, "tx-cal: bad --tx-strobe=R0HEX[,R1HEX]\n");
                return 2;
            }
        }
    }
    if (n_shots < 1) n_shots = 1;
    if (n_shots > TXCAL_MAX_SHOTS) n_shots = TXCAL_MAX_SHOTS;

    if (l1c_lite && !lat_explicit) latency = (int32_t)TG_S2DSP_L1C_LITE_RFC_LATENCY_TICKS;

    size_t ap_len = 0, l1c_len = 0;
    uint8_t *ap_hook  = load_asset_file("fpvos_ap_hook.bin", 24576u, &ap_len);
    uint8_t *l1c_hook = load_asset_file(l1c_lite ? "fpvos_l1c_standalone.bin" : "fpvos_l1c_hook.bin",
                                        l1c_lite ? 65536u : 4096u, &l1c_len);
    if (!ap_hook || !l1c_hook) {
        free(ap_hook);
        free(l1c_hook);
        return 1;
    }
    s2_load_plan plan = {
        .ap_hook            = ap_hook,
        .ap_hook_len        = ap_len,
        .l1c_hook           = l1c_lite ? NULL : l1c_hook,
        .l1c_hook_len       = l1c_lite ? 0u : l1c_len,
        .l1c_standalone     = l1c_lite ? l1c_hook : NULL,
        .l1c_standalone_len = l1c_lite ? l1c_len : 0u,
        .dsp_payload        = NULL,
        .dsp_payload_len    = 0u,
        .widen_5g_band      = l1c_lite ? 0 : 1,
    };

    int rc = 1;
    uint32_t freq_mhz = open8030_channel_freq_khz(ch) / 1000u;
    ar8030_ci16 *wave = calloc(FPVOS_REPLY_OUT_SAMPLES, sizeof *wave);
    txcal_cap cap = { malloc((size_t)n_frames * S2_FIQ_SLOT_BYTES), 0u };
    double err_us[TXCAL_MAX_SHOTS], wait_x[TXCAL_MAX_SHOTS];
    int n_meas = 0;

    if (!wave || !cap.buf) goto done;
    if (fpvos_radio_load(&plan, (const volatile int *)&g_stop) != 0) goto done;

    s2_rx_stats st;
    memset(&st, 0, sizeof st);
    if (s2_bridge_tune_5g(freq_mhz, 0x104u, &st, 5000) != 0) {
        fprintf(stderr, "tx-cal: tune %u MHz failed\n", freq_mhz);
        goto restore;
    }

    /* Optional rhythm lock: if an air unit is up, fire into its DL->UL gap like a real reply. */
    fpvos_rx *rx = NULL;
    const ar8030_rhythm_tracker *rt = NULL;
    if (try_lock) {
        const uint32_t lock_frames = 160u; /* ~28 bursts, same as bind */
        uint8_t *lock_buf = malloc((size_t)lock_frames * S2_FIQ_SLOT_BYTES);
        fpvos_rx_config rcfg;
        memset(&rcfg, 0, sizeof rcfg);
        rcfg.assets_dir = assets_dir;
        rx = fpvos_rx_create(&rcfg);
        uint32_t got = 0;
        if (rx && lock_buf &&
            s2_bridge_stream_fiq(0xffu, lock_frames, lock_buf, (size_t)lock_frames * S2_FIQ_SLOT_BYTES,
                                 &got, (int)(lock_frames * 3u + 3000u)) == 0) {
            for (uint32_t f = 0; f < got && !g_stop; f++) (void)fpvos_rx_push_slot(rx, lock_buf + (size_t)f * S2_FIQ_SLOT_BYTES);
            fpvos_rx_flush(rx);
            rt = fpvos_rx_rhythm(rx);
            if (rt && !rt->locked) rt = NULL;
        }
        free(lock_buf);
    }
    printf("tx-cal: CH %u (%u MHz) %s gain=0x%02x rx_ant=%u latency=%d ticks, %s\n", ch, freq_mhz,
           live_tx ? "LIVE-TX (Band4 min-gain, chain 0)" : "DRYRUN (RF OFF)", tx_gain, ant_rx, latency,
           rt ? "rhythm locked: firing in DL->UL gaps" : "free-running (no air unit lock)");

    double e_lead_us = 0.0;
    const char *what = "";
    /* S2_TX_MAX_SAMPLES (AP staging cap) still limits the window until it is raised to 25,600 */
    size_t n_wave = build_waveform(assets_dir, wave, S2_TX_MAX_SAMPLES < AR8030_S2_TXDFE_MAX_SAMPLES
                                                         ? S2_TX_MAX_SAMPLES : AR8030_S2_TXDFE_MAX_SAMPLES,
                                   &e_lead_us, &what);
    if (burst > 0 && (size_t)burst < n_wave) n_wave = (size_t)burst;
    if (n_wave < 1024u || s2_bridge_tx_stage(wave, n_wave, 4000) != 0) {
        fprintf(stderr, "tx-cal: TX staging failed\n");
        goto unlock;
    }
    ar8030_s2_rfc_tx_prog txprog;
    uint32_t tx_desc[AR8030_S2_TXDFE_DESC_WORDS];
    uint32_t burst_ticks = ar8030_s2_txdfe_burst_ticks_at((uint32_t)n_wave, FPVOS_REPLY_TX_HZ);
    if (burst_ticks == 0u ||
        ar8030_s2_build_rfc_tx_prog_ex(spi_port, chain_mask, tx_gain, 0x20u, burst_ticks, &fe, &txprog) != 0) {
        goto unlock;
    }
    /* When --no-txdfe is used without an explicit --prog=gate / --prog=gate-on override,
     * convert 0x30xxxxxx TXDFE start/stop strobes into tick-identical pure waits (w & 0xffff):
     * firing 0x3005xxxx START while TXDFE has 0 queued descriptors raises TXDFE empty-FIFO
     * IRQ bit 1 (0x5208001c -> fatal L1C assert file 0x400, line 0x46b). */
    const unsigned body_lo = AR8030_S2_RFC_WAIT_IDX + AR8030_S2_RFC_WAIT_WORDS;
    if (no_txdfe && prog_variant != 2 && prog_variant != 4 && prog_variant != 5) {
        for (unsigned k = body_lo; k + 4u < txprog.desc_count; k++) {
            if ((txprog.desc_words[k] >> 24) == 0x30u) {
                txprog.desc_words[k] &= 0xffffu;
                if (txprog.desc_words[k] == 0u) txprog.desc_words[k] = 1u;
            }
        }
    }
    if (prog_variant > 0 && txprog.desc_count > body_lo + 4u) {
        uint32_t keep[AR8030_S2_RFC_MAX_DESC_WORDS];
        unsigned n = 0, last_spi = 0;
        for (unsigned k = body_lo; k + 4u < txprog.desc_count; k++)
            if ((txprog.desc_words[k] >> 28) == 0x9u) last_spi = k;
        for (unsigned k = 0; k < txprog.desc_count; k++) {
            uint32_t w = txprog.desc_words[k];
            int mid = (k >= body_lo && k + 4u < txprog.desc_count);
            int is_spi = ((w >> 28) == 0x9u);
            if (mid && prog_variant == 1 && !is_spi) continue;
            if (mid && prog_variant == 2 && is_spi) continue;
            if (mid && prog_variant == 3 && k != last_spi) continue;
            /* gate-on: 0x3001xxxx start trigger + waits, no 0x3000xxxx stop; gate-off: waits + stop only */
            int is_trig = ((w >> 24) == 0x30u), is_start = is_trig && (w & 0x00010000u);
            if (mid && prog_variant == 4 && (is_spi || (is_trig && !is_start))) continue;
            if (mid && prog_variant == 5 && (is_spi || is_start)) continue;
            keep[n++] = w;
        }
        memcpy(txprog.desc_words, keep, n * sizeof keep[0]);
        txprog.desc_count = (uint16_t)n;
    }
    if (dump_prog) {
        printf("tx-cal: prog spi[%u]:", txprog.spi_count);
        for (unsigned k = 0; k < txprog.spi_count; k++) printf(" %08x", txprog.spi_words[k]);
        printf("\ntx-cal: prog desc[%u]:", txprog.desc_count);
        for (unsigned k = 0; k < txprog.desc_count; k++) printf(" %08x", txprog.desc_words[k]);
        printf("\n");
    }
    printf("tx-cal: staged %zu samples (%.3f ms, %s); energy expected %.1f us after sample 0\n",
           n_wave, (double)n_wave * 1e3 / FPVOS_REPLY_TX_HZ, what, e_lead_us);

    /* DRYRUN program: stock header, the same leading wait, 2-word SPI bank-select no-op, stock tail */
    static const uint32_t k_noop_spi[2] = { 0x0780u, 0x7c00u };
    uint32_t noop_desc[11] = { 0x383c0028u, 0x00000027u, 1u, 1u, 1u, 1u, 0x90000000u,
                               0x0000000au, 0x10000000u, 0x00000001u, 0x00000001u };
    int async_warned = 0;
    {
        uint32_t warm_f = 0u;
        (void)s2_bridge_stream_fiq(ant_rx, 4u, cap.buf, 4u * S2_FIQ_SLOT_BYTES, &warm_f, 1500);
    }
    s2_l1c_stat prev;
    int have_prev = (s2_bridge_l1c_stat(&prev, 1000) == 0);
    for (int s = 0; s < n_shots && !g_stop; s++) {
        s2_tx_info txi;
        if (s2_bridge_tx_info(&txi, 2000) != 0) break;
        /* Target ~20 ms ahead (USB arm + FIQ1 stream start-up), spread across the subframe. */
        uint32_t ul_bb28;
        uint32_t lead = 20u * AR8030_BB28_TICKS_PER_SF;
        if (rt) {
            ar8030_ul_slot slot;
            if (ar8030_rhythm_next_ul_bb28(rt, txi.bb_now, lead, &slot) != 0) break;
            ul_bb28 = slot.ul_bb28;
        } else {
            int64_t t = (int64_t)ar8030_bb28_to_ticks(txi.bb_now) + lead +
                        (int64_t)s * (int64_t)AR8030_BB28_TICKS_PER_SF / n_shots + 7919;
            ul_bb28 = ar8030_ticks_to_bb28(t);
        }
        ar8030_s2_rfc_timing tm;
        if (ar8030_s2_rfc_timing_for_ul(ul_bb28, latency, &tm) != 0) break;
        if (force_wait > 0) {
            /* fixed wait: keep the splice subframe, shift the expected on-air start by the same amount */
            ul_bb28 = ar8030_ticks_to_bb28((int64_t)ar8030_bb28_to_ticks(ul_bb28) + (int64_t)force_wait -
                                           (int64_t)tm.wait_ticks);
            tm.wait_ticks = (uint32_t)force_wait;
        }
        if (ar8030_s2_rfc_set_wait(&txprog, tm.wait_ticks) != 0) break;

        s2_rfc_splice_res sres;
        memset(&sres, 0, sizeof sres);
        int tx_rc;
        if (live_tx && no_txdfe) {
            /* live RFIC/GPIO TX-on/RX-restore program, no TXDFE submit: isolates RFC from TXDFE */
            tx_rc = s2_bridge_rfc_splice(tm.target_sf | TXCAL_SPLICE_ASYNC, txprog.spi_words, txprog.spi_count,
                                         txprog.desc_words, txprog.desc_count, &sres, 2000);
        } else if (live_tx) {
            (void)ar8030_s2_build_txdfe_desc(S2_TX_BUF_BASE, (uint32_t)n_wave, (uint8_t)(0x60u + s), tx_desc);
            (void)ar8030_s2_txdfe_rate(tx_desc, FPVOS_REPLY_TX_HZ);
            tx_rc = s2_bridge_rfc_txdfe_splice(tm.target_sf | TXCAL_SPLICE_ASYNC,
                                               txprog.spi_words, txprog.spi_count,
                                               txprog.desc_words, txprog.desc_count,
                                               tx_desc, &sres, 2000);
        } else {
            /* DRYRUN: same timed program shape, SPI replaced by a benign bank-select no-op */
            uint32_t ww[AR8030_S2_RFC_WAIT_WORDS];
            (void)ar8030_s2_rfc_split_wait(tm.wait_ticks, ww);
            for (unsigned i = 0u; i < AR8030_S2_RFC_WAIT_WORDS; i++)
                noop_desc[AR8030_S2_RFC_WAIT_IDX + i] = ww[i];
            tx_rc = s2_bridge_rfc_splice(tm.target_sf | TXCAL_SPLICE_ASYNC, k_noop_spi, 2u,
                                         noop_desc, 11u, &sres, 2000);
        }
        int armed_async = (sres.status == 2u);
        if (tx_rc != 0 && !armed_async) {
            printf("  shot %d: splice failed rc=%d status=0x%08x\n", s, tx_rc, sres.status);
            continue;
        }
        if (!armed_async && !async_warned) {
            printf("  note: AP bridge waited for the fire (no async splice): the FIQ1 capture starts after\n"
                   "        the burst, so no leakage can be measured. Only exec_bb28 is reported.\n");
            async_warned = 1;
        }

        cap.frames = 0u;
        (void)s2_bridge_stream_fiq(ant_rx, n_frames, cap.buf, (size_t)n_frames * S2_FIQ_SLOT_BYTES,
                                   &cap.frames, (int)(n_frames * 3u + 2000u));

        uint32_t mbox[8] = { 0 };
        uint32_t req_bb28 = 0u;
        uint32_t exec_bb28 = sres.exec_bb28;
        if (armed_async && s2_bridge_read_shm(TXCAL_RFC_CMD_BASE, mbox, sizeof mbox, 1000) == 0) {
            exec_bb28 = mbox[5];
            (void)s2_bridge_read_shm(TXCAL_RFC_CMD_BASE + 0x1a4u, &req_bb28, 4u, 1000);
            if (mbox[0] != 0u)
                printf("  shot %d: splice still armed after capture (status=0x%08x txdfe_en=%u)\n", s, mbox[4], mbox[6]);
        }
        uint32_t exec_sf = (exec_bb28 >> 20) & 0x3ffu;

        if (armed_async && mbox[4] == 0xe0000018u) {
            printf("  shot %d: ul=%u:%06u splice_sf=%u wait=%u missed 2-sf idle window (cur_sf=%u)\n",
                   s, ul_bb28 >> 20, ul_bb28 & 0xfffffu, tm.splice_sf, tm.wait_ticks, exec_sf);
        } else {
            int64_t want = (int64_t)ar8030_bb28_to_ticks(ul_bb28) + (int64_t)llround(e_lead_us * AR8030_S2_TICKS_PER_US);
            if (save_prefix && cap.frames > 0u) { /* raw FIQ slots + the intended start (linear ticks) */
                char sp[512];
                snprintf(sp, sizeof sp, "%s.%d.fiq", save_prefix, s);
                FILE *sf = fopen(sp, "wb");
                if (sf) {
                    (void)fwrite(cap.buf, S2_FIQ_SLOT_BYTES, cap.frames, sf);
                    fclose(sf);
                }
                snprintf(sp, sizeof sp, "%s.%d.txt", save_prefix, s);
                sf = fopen(sp, "w");
                if (sf) {
                    fprintf(sf, "want_ticks=%lld frames=%u\n", (long long)want, cap.frames);
                    fclose(sf);
                }
            }
            double snr = 0.0, all_snr = 0.0, all_us = 0.0;
            int64_t onset = (live_tx && cap.frames > 0u && mbox[0] == 0u)
                                ? find_onset(&cap, want - 400 * 123, want + 1200 * 123, &snr,
                                             &all_snr, &all_us, want)
                                : -1;
            printf("  shot %d: ul=%u:%06u splice_sf=%u wait=%u exec_sf=%u%s req=%u:%06u", s,
                   ul_bb28 >> 20, ul_bb28 & 0xfffffu, tm.splice_sf, tm.wait_ticks, exec_sf,
                   exec_sf == tm.splice_sf ? "" : " (LATE SF)", req_bb28 >> 20, req_bb28 & 0xfffffu);
            if (onset >= 0) {
                int64_t d = onset - want;
                int64_t per = (int64_t)AR8030_BB28_PERIOD_TICKS;
                while (d > per / 2) d -= per;
                while (d < -per / 2) d += per;
                double us = (double)d / AR8030_S2_TICKS_PER_US;
                printf(" onset err=%+lld ticks (%+.2f us) snr=%.1f dB\n", (long long)d, us, snr);
                if (exec_sf == tm.splice_sf) {
                    err_us[n_meas] = us;
                    wait_x[n_meas] = (double)tm.wait_ticks;
                    n_meas++;
                }
            } else if (live_tx) {
                printf(" no leakage onset (frames=%u, cap_pk=%.1f dB @ %+.1f us)\n",
                       cap.frames, all_snr, all_us);
            } else {
                printf(" (dryrun, frames=%u)\n", cap.frames);
            }
        }

        /* L1C liveness: stock must keep calling IPC (1 kHz) and the RFC commit hook */
        s2_l1c_stat cur;
        if (have_prev && s2_bridge_l1c_stat(&cur, 1000) == 0) {
            uint32_t d_ipc = cur.ipc_calls - prev.ipc_calls, d_rfc = cur.rfc_calls - prev.rfc_calls;
            uint32_t stock_mid = 0u, txd2[14] = { 0 }, rxcnt[4] = { 0 };
            (void)s2_bridge_read_shm(TXCAL_RFC_CMD_BASE + 0x1a0u, &stock_mid, 4u, 1000);
            int ok_d = (s2_bridge_read_shm((uint32_t)TG_S2DSP_TXDFE_5G_MMIO + 0x3cu, txd2, sizeof txd2, 1000) == 0);
            int ok_r = (s2_bridge_read_shm(0x712007f4u, rxcnt, sizeof rxcnt, 1000) == 0);
            printf("    l1c: d_ipc=%u d_rfc=%u d_idle=%u d_iq=%u splices ok=%u err=%u last_dcnt=%u mbox status=0x%08x txdfe_en=%u stock_mid=%u",
                   d_ipc, d_rfc, cur.rfc_idle_slots - prev.rfc_idle_slots, cur.iq_frames - prev.iq_frames,
                   cur.rfc_splices_ok, cur.rfc_splices_err, cur.rfc_last_dcnt, mbox[4], mbox[6], stock_mid);
            if (ok_d) printf(" txd2(fsm=%08x pend=%08x r68=%x tag=%02x)", txd2[0], txd2[2], txd2[11], txd2[13] & 0xffu);
            if (ok_r) printf(" rxpend=%d/%d", (int)(rxcnt[0] - rxcnt[2]), (int)(rxcnt[1] - rxcnt[3]));
            printf("\n");
            if (d_ipc == 0u || d_rfc == 0u) {
                printf("  STALL after shot %d: stock L1C stopped (ipc %s, rfc %s); re-reading 3x over 300 ms\n", s,
                       d_ipc ? "alive" : "DEAD", d_rfc ? "alive" : "DEAD");
                dump_l1c_assert();
                for (int k = 0; k < 3; k++) {
                    usleep(100000);
                    s2_l1c_stat r;
                    uint32_t mb[8] = { 0 };
                    if (s2_bridge_l1c_stat(&r, 1000) != 0) { printf("    stat read failed\n"); break; }
                    (void)s2_bridge_read_shm(TXCAL_RFC_CMD_BASE, mb, sizeof mb, 1000);
                    printf("    +%dms ipc=%u rfc=%u idle=%u iq=%u last_bb28=%08x rfc_last_bb28=%08x mbox=%08x/%08x/%08x/%u\n",
                           (k + 1) * 100, r.ipc_calls, r.rfc_calls, r.rfc_idle_slots, r.iq_frames, r.last_bb28,
                           r.rfc_last_bb28, mb[0], mb[4], mb[5], mb[6]);
                }
                break;
            }
            prev = cur;
        } else {
            printf("    l1c: stat read failed\n");
        }
        usleep((useconds_t)gap_ms * 1000u);
    }

    if (n_meas >= 2) {
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int i = 0; i < n_meas; i++) {
            sx += wait_x[i]; sy += err_us[i]; sxx += wait_x[i] * wait_x[i]; sxy += wait_x[i] * err_us[i];
        }
        double den = n_meas * sxx - sx * sx;
        double slope = den != 0.0 ? (n_meas * sxy - sx * sy) / den : 0.0; /* us per wait tick */
        double icpt = (sy - slope * sx) / n_meas;
        double mean = sy / n_meas, var = 0;
        for (int i = 0; i < n_meas; i++) var += (err_us[i] - mean) * (err_us[i] - mean);
        printf("tx-cal: %d shots: mean err %+.2f us (sd %.2f us), fit err = %+.3f us + %.6f us/wait-tick\n",
               n_meas, mean, sqrt(var / n_meas), icpt, slope);
        printf("tx-cal: set contract.json s2dsp.rfc_start_latency_ticks = %d (now %d)\n",
               (int)lrint(latency + mean * AR8030_S2_TICKS_PER_US), latency);
        rc = 0;
    } else if (n_meas == 1) {
        printf("tx-cal: one shot: set rfc_start_latency_ticks = %d (now %d)\n",
               (int)lrint(latency + err_us[0] * AR8030_S2_TICKS_PER_US), latency);
        rc = 0;
    } else if (!live_tx) {
        rc = 0;
    }

unlock:
    if (rx) fpvos_rx_destroy(rx);
restore:
    fprintf(stderr, "fpvos_view: restoring stock O4 radio...\n");
    (void)fpvos_radio_stock();
    fprintf(stderr, "fpvos_view: stock O4 radio restored\n");
done:
    free(wave);
    free(cap.buf);
    free(ap_hook);
    free(l1c_hook);
    return rc;
}
