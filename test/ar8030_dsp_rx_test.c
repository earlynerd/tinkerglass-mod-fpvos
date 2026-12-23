/*
 * ar8030_dsp_rx_test.c — end-to-end host verification of:
 *   1. Sparrow2 15.36 MS/s -> 5.6 MS/s (35/96) Q15 polyphase resampler
 *   2. 4-antenna OFDM burst synthesis (512-pt IFFT + 32-CP + CFO + multipath)
 *      -> CP sync/CFO -> 512-pt FFT -> 4-antenna MRC equalize -> 100% QPSK bit recovery
 *   3. Direct 512-pt IFFT uplink burst synthesis (14 x 216 tones)
 *   4. CEVA-XC DSP record-chain build & walk
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_dsp_rx.h"
#include "ar8030_tx.h"
#include "fpvos_rx.h"
#include "s2_loader.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI_D 3.14159265358979323846

static uint32_t g_rng = 0x13579bdfu;
static uint32_t xorshift32(void) {
    uint32_t x = g_rng;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return g_rng = x;
}
static float rand_uniform(void) {
    return (float)(xorshift32() & 0xffffu) / 32768.0f - 1.0f;
}

/* Upsample a 5.6 MS/s float burst to Sparrow2's 15.36 MS/s (96/35) with Q15 taps. */
static size_t upsample_5m6_to_15m36(const ar8030_cf *in, size_t in_len,
                                    ar8030_ci16 *out, size_t out_cap, float gain) {
    ar8030_resampler up;
    assert(ar8030_resampler_init(&up, 96, 35, 16) == 0);
    size_t got = ar8030_resample_cf_to_ci16(&up, in, in_len, out, out_cap, gain);
    ar8030_resampler_free(&up);
    return got;
}

static void test_4ant_15m36_rx_chain(void) {
    const int n_ant = 4;
    const size_t lead_5m = 300;
    const size_t tail_5m = 300;
    const size_t burst_5m = lead_5m + AR8030_DL_SYMBOLS * AR8030_SYM_5M + tail_5m;

    /* Ground-truth symbols: sym 0..2 BPSK, sym 3..26 QPSK */
    ar8030_cf tx_syms[AR8030_DL_SYMBOLS * AR8030_TONES_5M];
    for (int s = 0; s < (int)AR8030_DL_SYMBOLS; s++) {
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            if (s < 3) {
                float b = (xorshift32() & 1u) ? 1.0f : -1.0f;
                tx_syms[s * (int)AR8030_TONES_5M + i] = (ar8030_cf){ b, 0.0f };
            } else {
                float bi = (xorshift32() & 1u) ? 1.0f : -1.0f;
                float bq = (xorshift32() & 1u) ? 1.0f : -1.0f;
                tx_syms[s * (int)AR8030_TONES_5M + i] = (ar8030_cf){ bi * 0.70710678f, bq * 0.70710678f };
            }
        }
    }

    /* Build clean 5.6 MS/s time-domain burst */
    ar8030_cf *base_5m = calloc(burst_5m, sizeof(ar8030_cf));
    assert(base_5m != NULL);
    for (int s = 0; s < (int)AR8030_DL_SYMBOLS; s++) {
        ar8030_cf freq[AR8030_FFT_5M];
        memset(freq, 0, sizeof freq);
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            int bin = (ar8030_tone_5m(i) + (int)AR8030_FFT_5M) & (int)(AR8030_FFT_5M - 1u);
            freq[bin] = tx_syms[s * (int)AR8030_TONES_5M + i];
        }
        ar8030_ifft(freq, (int)AR8030_FFT_5M);
        ar8030_cf *dst = base_5m + lead_5m + (size_t)s * AR8030_SYM_5M;
        memcpy(dst, freq + (AR8030_FFT_5M - AR8030_CP_5M), AR8030_CP_5M * sizeof(ar8030_cf));
        memcpy(dst + AR8030_CP_5M, freq, AR8030_FFT_5M * sizeof(ar8030_cf));
    }

    /* Apply CFO = +0.18 subcarriers and upsample to Sparrow2 15.36 MS/s across 4 antennas
     * with different gains, carrier phases, and noise floors. */
    const double true_eps = 0.18;
    const float ant_gain[4]  = { 90000.0f, 65000.0f, 110000.0f, 45000.0f };
    const double ant_phi[4]  = { 0.4, -1.7, 2.5, -0.8 };
    const float ant_noise[4] = { 12.0f, 18.0f, 10.0f, 25.0f };

    size_t len_15m = (burst_5m * 96u) / 35u + 64u;
    ar8030_resampler down;
    assert(ar8030_resampler_init(&down, 35, 96, 16) == 0);

    ar8030_cf *rx_5m[AR8030_MAX_ANT] = { 0 };
    const ar8030_cf *rx_5m_c[AR8030_MAX_ANT] = { 0 };
    size_t rx_len = 0;

    ar8030_cf *cfo_buf = malloc(burst_5m * sizeof(ar8030_cf));
    ar8030_ci16 *iq_15m = malloc(len_15m * sizeof(ar8030_ci16));
    assert(cfo_buf && iq_15m);

    for (int a = 0; a < n_ant; a++) {
        for (size_t n = 0; n < burst_5m; n++) {
            double phi = ant_phi[a] + 2.0 * PI_D * true_eps * (double)n / (double)AR8030_FFT_5M;
            float cr = (float)cos(phi), ci = (float)sin(phi);
            cfo_buf[n].re = base_5m[n].re * cr - base_5m[n].im * ci;
            cfo_buf[n].im = base_5m[n].re * ci + base_5m[n].im * cr;
        }
        size_t got15 = upsample_5m6_to_15m36(cfo_buf, burst_5m, iq_15m, len_15m, ant_gain[a]);
        for (size_t n = 0; n < got15; n++) {
            int32_t ni = (int32_t)iq_15m[n].i + (int32_t)(rand_uniform() * ant_noise[a]);
            int32_t nq = (int32_t)iq_15m[n].q + (int32_t)(rand_uniform() * ant_noise[a]);
            if (ni > 32767) ni = 32767;
            if (ni < -32768) ni = -32768;
            if (nq > 32767) nq = 32767;
            if (nq < -32768) nq = -32768;
            iq_15m[n].i = (int16_t)ni;
            iq_15m[n].q = (int16_t)nq;
        }
        rx_5m[a] = calloc(burst_5m + 64u, sizeof(ar8030_cf));
        assert(rx_5m[a] != NULL);
        rx_len = ar8030_resample_ci16_to_cf(&down, iq_15m, got15, rx_5m[a], burst_5m + 64u);
        rx_5m_c[a] = rx_5m[a];
    }

    /* Run CP sync + CFO estimation across all 4 antennas */
    int found_off = 0;
    float found_eps = 0.0f;
    assert(ar8030_cp_sync_5m(rx_5m_c, n_ant, rx_len, (int)lead_5m - 40, 80, &found_off, &found_eps) == 0);
    assert(abs(found_off - (int)lead_5m) <= 2);
    assert(fabsf(found_eps - (float)true_eps) < 0.015f);

    /* Extract 27 x 432 symbols per antenna and run 4-antenna MRC equalization */
    ar8030_cf *syms[AR8030_MAX_ANT];
    const ar8030_cf *syms_c[AR8030_MAX_ANT];
    float noise[AR8030_MAX_ANT];
    for (int a = 0; a < n_ant; a++) {
        syms[a] = calloc(AR8030_DL_SYMBOLS * AR8030_TONES_5M, sizeof(ar8030_cf));
        assert(syms[a] != NULL);
        syms_c[a] = syms[a];
    }
    assert(ar8030_extract_symbols_5m(rx_5m_c, n_ant, rx_len, found_off, found_eps, syms, noise) == 0);

    ar8030_cf *eq = calloc(AR8030_DL_SYMBOLS * AR8030_TONES_5M, sizeof(ar8030_cf));
    float sure[AR8030_TONES_5M];
    assert(eq != NULL);
    ar8030_mrc_equalize_5m(syms_c, noise, n_ant, eq, sure);

    /* Resolve global +/-1 BPSK sign ambiguity from symbol 0 (as ar8030::Phy does) */
    double ref_dot = 0.0;
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        ref_dot += (double)(tx_syms[i].re * eq[i].re + tx_syms[i].im * eq[i].im);
    }
    float global_sign = (ref_dot < 0.0) ? -1.0f : 1.0f;

    /* Verify QPSK bit recovery across all 24 data symbols x 432 tones (20,736 bits!). */
    int total_bits = 0, bit_errs = 0;
    for (int s = 3; s < (int)AR8030_DL_SYMBOLS; s++) {
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            ar8030_cf want = tx_syms[s * (int)AR8030_TONES_5M + i];
            ar8030_cf got  = eq[s * (int)AR8030_TONES_5M + i];
            got.re *= global_sign;
            got.im *= global_sign;
            if ((got.re >= 0.0f) != (want.re >= 0.0f)) bit_errs++;
            if ((got.im >= 0.0f) != (want.im >= 0.0f)) bit_errs++;
            total_bits += 2;
        }
    }
    printf("ar8030_dsp_rx_test: 4-ant 15.36->5.6 MS/s sync off=%d (true=%zu) eps=%.4f (true=%.4f) errs=%d/%d\n",
           found_off, lead_5m, found_eps, true_eps, bit_errs, total_bits);
    assert(bit_errs == 0);

    free(eq);
    for (int a = 0; a < n_ant; a++) { free(syms[a]); free(rx_5m[a]); }
    free(iq_15m);
    free(cfo_buf);
    free(base_5m);
    ar8030_resampler_free(&down);
}

static void test_uplink_ifft_synthesis(void) {
    int16_t bins[AR8030_UL_TONES];
    for (int j = 0; j < (int)AR8030_UL_TONES; j++) {
        bins[j] = (int16_t)((j < 108) ? (j - 108) : (j - 107));
    }
    ar8030_cf syms[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES];
    for (int i = 0; i < (int)(AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES); i++) {
        syms[i] = (ar8030_cf){ (xorshift32() & 1u) ? 1.0f : -1.0f, 0.0f };
    }
    ar8030_cf *td = calloc(AR8030_UL_DATA_SYMBOLS * AR8030_SYM_5M, sizeof(ar8030_cf));
    assert(td != NULL);
    ar8030_synth_uplink_symbols(bins, syms, td);

    /* FFT back each symbol (skipping 32-sample CP) and verify exact tone recovery */
    for (int s = 0; s < (int)AR8030_UL_DATA_SYMBOLS; s++) {
        ar8030_cf x[AR8030_FFT_5M];
        memcpy(x, td + (size_t)s * AR8030_SYM_5M + AR8030_CP_5M, AR8030_FFT_5M * sizeof(ar8030_cf));
        ar8030_fft(x, (int)AR8030_FFT_5M);
        for (int j = 0; j < (int)AR8030_UL_TONES; j++) {
            int bin = ((int)bins[j] + (int)AR8030_FFT_5M) & (int)(AR8030_FFT_5M - 1u);
            ar8030_cf want = syms[s * (int)AR8030_UL_TONES + j];
            assert(fabsf(x[bin].re - want.re) < 1e-4f);
            assert(fabsf(x[bin].im - want.im) < 1e-4f);
        }
    }
    free(td);
}

/* The DSP's slot resampler against the floating-point down-converter, on a tone 700 kHz above the mixer's 480 kHz below
 * the centre, and with an interferer the filter must remove */
static void test_slot_resampler(void) {
    static ar8030_ci16 in[AR8030_SLOT_HIST + 2 * AR8030_SLOT_IN], out[AR8030_SLOT_OUT];
    static ar8030_slot_ddc d;
    for (int n = 0; n < AR8030_SLOT_HIST + 2 * AR8030_SLOT_IN; n++) {
        double t = (double)(n - AR8030_SLOT_HIST) / 11.2e6, a = 2.0 * PI_D * 220e3 * t, b = 2.0 * PI_D * 4.5e6 * t;
        in[n].i = (int16_t)lround(900.0 * cos(a) + 900.0 * cos(b));
        in[n].q = (int16_t)lround(900.0 * sin(a) + 900.0 * sin(b));
    }
    ar8030_slot_ddc_init(&d);
    double worst = 0.0;
    for (int slot = 0; slot < 2; slot++) {
        ar8030_slot_ddc_run(&d, in + AR8030_SLOT_HIST + slot * AR8030_SLOT_IN, out);
        for (int t = 0; t < 10; t++) {
            for (int p = 0; p < AR8030_SLOT_PHASES; p++) {
                for (int n = 0; n < AR8030_SLOT_LANES; n++) {
                    ar8030_ci16 v = out[(t * AR8030_SLOT_PHASES + p) * AR8030_SLOT_LANES + n];
                    int m = t * AR8030_SLOT_PHASES * AR8030_SLOT_LANES + p + n * AR8030_SLOT_PHASES;
                    double re = (v.i * d.rot_re[p] - v.q * d.rot_im[p]) / AR8030_SLOT_DDC_GAIN;
                    double im = (v.i * d.rot_im[p] + v.q * d.rot_re[p]) / AR8030_SLOT_DDC_GAIN;
                    /* sample time on the input's clock, less the delay; the mixer's phase starts with each slot */
                    double at = (double)m * 2.0 - 17.5;
                    double ph = 2.0 * PI_D * (220e3 * (at + slot * AR8030_SLOT_IN) + 480e3 * at) / 11.2e6;
                    double e = hypot(re - 900.0 * cos(ph), im - 900.0 * sin(ph));
                    if (e > worst) worst = e;
                }
            }
        }
    }
    printf("slot resampler: largest error %.1f of 900\n", worst);
    assert(worst < 9.0);
}

/* The bridge's schedule: every symbol once and in its place, whatever block its window ends in. */
static void test_bins_schedule(void) {
    const int32_t period = 129229504; /* 5633.96 us */
    const double first = 9000.4;    /* symbol 0's window of burst 0, in samples from block 100 */
    fpvos_bins_sched s;
    memset(&s, 0, sizeof s);
    fpvos_bins_order(&s, 100u, (int32_t)(first * 4096.0), period);
    int seen = 0, bursts = 0, lost = 0;
    for (uint32_t seq = 103u; seq < 1500u; seq++) {
        fpvos_bins_step o;
        if (seq == 400u || seq == 401u) { lost++; continue; }                    /* the bridge skipped blocks */
        if (seq % 64u == 0u) {                                                   /* ordered anew, some blocks late */
            double k = ceil(((double)(seq - 105u) * 5600.0 - first) * 4096.0 / period);
            fpvos_bins_order(&s, seq - 5u, (int32_t)((first - (double)(seq - 105u) * 5600.0) * 4096.0 + k * period), period);
        }
        if (!fpvos_bins_next(&s, seq, &o)) { assert(seq < 110u); continue; }
        const double at = (double)(seq - 100u) * 5600.0 + o.pos;                 /* symbol 0, on the whole time line */
        const double n = (at - first) * 4096.0 / period;
        assert(fabs(n - floor(n + 0.5)) * period / 4096.0 < 1.5);
        assert(o.first == o.pos + (int32_t)o.k * 544 && o.count <= FPVOS_BINS_MAX && o.k + o.count <= 27u);
        assert(!o.count || (o.first >= -FPVOS_BINS_HIST && o.first + (int32_t)(o.count - 1u) * 544 + 512 <= 5600));
        assert((int)o.place == ((o.first % 35) + 35) % 35);
        if (seq > 110u && (seq < 399u || seq > 412u) && o.count) {
            assert((int)o.k == seen % 27);
            seen += (int)o.count;
            bursts += o.k + o.count == 27u;
        } else if (o.count) {
            seen = (int)(o.k + o.count) % 27;
        }
    }
    assert(bursts > 235 && lost == 2);
    fpvos_bins_order(&s, 0u, 0, 0);
    fpvos_bins_step o;
    assert(!fpvos_bins_next(&s, 1500u, &o));
}

/* The DSP's symbols against ar8030_symbol_bins_5m() on the same samples. */
static void test_slot_bins(void) {
    static ar8030_slot_ddc d;
    static ar8030_ci16 packed[AR8030_SLOT_OUT], keep[FPVOS_BINS_HIST + AR8030_SLOT_OUT], bins[FPVOS_BINS_MAX * 512];
    static ar8030_cf x[2 * AR8030_SLOT_OUT], ref[512];
    static uint32_t tab[FPVOS_TAB_WORDS];
    const float eps = -0.47f;
    ar8030_slot_ddc_init(&d);
    ar8030_slot_table((int32_t)lround((double)eps * FPVOS_STEP_TONE), tab);
    uint32_t rng = 5u;
    double sig = 0.0, err = 0.0;
    for (int slot = 0; slot < 2; slot++) {
        for (int k = 0; k < AR8030_SLOT_OUT; k++) {
            rng = rng * 1664525u + 1013904223u;
            packed[k].i = (int16_t)((int)(rng >> 18) - 8192);
            packed[k].q = (int16_t)((int)((rng >> 4) & 0x3fffu) - 8192);
        }
        const int first = slot ? -300 : 0, count = slot ? 10 : 0, place = ((first % 35) + 35) % 35;
        ar8030_slot_bins(tab, keep, packed, first, count, place, 0, bins);
        for (int k = 0; k < AR8030_SLOT_OUT; k++) { /* time order, turned, scale 1 */
            const ar8030_ci16 v = packed[k / 560 * 560 + k % 35 * 16 + k / 35 % 16];
            const float r = d.rot_re[k % 35] / 8.0f, i = d.rot_im[k % 35] / 8.0f;
            x[slot * AR8030_SLOT_OUT + k].re = (float)v.i * r - (float)v.q * i;
            x[slot * AR8030_SLOT_OUT + k].im = (float)v.i * i + (float)v.q * r;
        }
        for (int s = 0; s < count; s++) {
            const int at = first + s * 544, pl = ((at % 35) + 35) % 35;
            ar8030_symbol_bins_5m(x + AR8030_SLOT_OUT + at - 16, 0, 1, eps, ref);
            const double a = -2.0 * PI_D * (double)eps * (16 - pl) / 512.0; /* counted from another sample */
            for (int k = 0; k < 512; k++) {
                const double re = 4.0 * bins[s * 512 + k].i, im = 4.0 * bins[s * 512 + k].q;
                const double dr = re * cos(a) - im * sin(a) - (double)ref[k].re, di = re * sin(a) + im * cos(a) - (double)ref[k].im;
                sig += (double)(ref[k].re * ref[k].re + ref[k].im * ref[k].im);
                err += dr * dr + di * di;
            }
        }
    }
    assert(sig > 0.0 && err < sig * 1e-3); /* what is left is the block's mean, taken off by the DSP */
}

/* A burst's symbols as bins, over a channel that turns and tilts and fades away, to soft values: every tone right. */
static void test_slot_soft(double size, int up, int other_first) {
    enum { N = AR8030_TONES_5M };
    static uint32_t tab[FPVOS_TAB_WORDS];
    static ar8030_ci16 bins[11 * 512];
    static uint8_t out[FPVOS_WORDS_END];
    static ar8030_soft_state st;
    static fpvos_burst burst;
    uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS], sym0[N], sent[11][N][2];
    const float eps = -1.3f;
    uint32_t rng = 9u;
    ar8030_gen_pilots_5m(pilots, signs, NULL);
    for (int t = 0; t < N; t++) sym0[t] = (int8_t)(t % 2 ? ((rng = rng * 1664525u + 1013904223u) >> 31 ? 1 : -1) : 0);
    const int32_t step = (int32_t)lround((double)eps * FPVOS_STEP_TONE);
    ar8030_slot_table(step, tab);
    for (int i = 0; i < 2; i++) { /* one of them is another transmitter's, or for another state */
        int8_t other[N];
        for (int t = 0; t < N; t++) other[t] = (int8_t)(t % 2 ? ((rng = rng * 1664525u + 1013904223u) >> 31 ? 1 : -1) : 0);
        ar8030_sym0_words(i == other_first ? sym0 : other, &tab[FPVOS_TAB_SYM0 + i * N]);
    }
    memset(&st, 0, sizeof st);
    int place = 7;
    for (int k = 0, count = 5; k < 27; k += count, count = 11) {
        for (int n = 0; n < count; n++) {
            const int s = k + n, r = (place + n * 544) % 35;
            const double turn = 2.0 * PI_D * ((double)eps + 0.002) * (s * 544 - r) / 512.0, fade = 1.0 - 0.02 * s;
            for (int t = 0; t < N; t++) {
                double re, im = 0.0;
                rng = rng * 1664525u + 1013904223u;
                sent[n][t][0] = rng >> 31 ? 1 : -1;
                sent[n][t][1] = (int8_t)((rng >> 30) & 1u ? 1 : -1);
                for (int j = 0; s >= 3 && j < AR8030_WIDE_PILOTS; j++) {
                    if (pilots[(s - 3) * AR8030_WIDE_PILOTS + j] == t) sent[n][t][0] = signs[(s - 3) * AR8030_WIDE_PILOTS + j], sent[n][t][1] = 0;
                }
                if (s == 0) re = 1.414 * sym0[t];
                else if (s < 3 || !sent[n][t][1]) re = sent[n][t][0];
                else re = 0.707 * sent[n][t][0], im = 0.707 * sent[n][t][1];
                const double a = turn + 0.6 + 0.01 * t, g = size * fade * (1.0 + 0.4 * cos(t / 70.0));
                ar8030_ci16 *b = &bins[n * 512 + (t < N / 2 ? 512 - N / 2 + t : t - N / 2 + 1)];
                b->i = (int16_t)lround(g * (re * cos(a) - im * sin(a)));
                b->q = (int16_t)lround(g * (re * sin(a) + im * cos(a)));
            }
        }
        ar8030_slot_soft(&st, tab, NULL, bins, k, count, place, out);
        uint32_t num[FPVOS_NUM_BYTES / 4];
        memcpy(num, out, sizeof num);
        fpvos_burst_add(&burst, num, (uint32_t)k, (uint32_t)count, (uint32_t)place);
        for (int n = 0; n < count; n++) {
            const int s = k + n;
            if (s < 3) continue;
            const ar8030_ci16 *z = st.kept[(s - 3) % AR8030_HALF_SYMS];
            for (int t = 0; t < N; t++) {
                assert((z[t].i > 0) == (sent[n][t][0] > 0));
                if (sent[n][t][1]) assert((z[t].q > 0) == (sent[n][t][1] > 0));
                else assert(abs(z[t].q) * 8 < abs(z[t].i));
            }
        }
        if (k == 0) {
            const ar8030_ci16 *z = st.said[0];
            assert(num[FPVOS_NUM_SIGNS] == (uint32_t)other_first);
            for (int t = 0; t < 3 * N; t++) {
                if (t < N) assert(sym0[t] ? z[t].i > 0 : z[t].i <= 0 && z[t].i > -3);
                else assert((z[t].i > 0) == (sent[t / N][t % N][0] > 0));
            }
        }
        place = (place + count * 544) % 35;
    }
    assert(st.up == up);
    const fpvos_burst_found f = fpvos_burst_end(&burst, step);
    assert(f.whole && f.ours);
    printf("burst: %.3f samples late, tilted by %.3f\n", (double)f.late / FPVOS_BINS_ONE, -0.01 * 512.0 / (2.0 * PI_D));
    assert(fabs((double)f.late / FPVOS_BINS_ONE + 0.01 * 512.0 / (2.0 * PI_D)) < 0.12); /* (products rounded down) */
    assert(fabs((double)f.step / FPVOS_STEP_TONE - 0.002) < 0.0001);
}

/* The bridge's arithmetic, and what it makes of the bursts: a transmitter whose clock and carrier are off and drift, whose
 * bursts begin at whole samples of its own and are missing now and then. */
static void test_track(void) {
    for (uint32_t i = 0u; i < 4000u; i++) {
        const uint32_t p = i * 1073807u * 4u;
        int32_t c, s;
        fpvos_turn(p, &c, &s);
        const double a = 2.0 * PI_D * p / 4294967296.0;
        assert(fabs(c / 1073741824.0 - cos(a)) < 5e-7 && fabs(s / 1073741824.0 - sin(a)) < 5e-7);
        const double size = i % 3 ? 3e5 : 4e13;
        const int32_t d = (int32_t)((uint32_t)fpvos_angle((int64_t)(size * cos(a)), (int64_t)(size * sin(a))) - p);
        assert(abs(d) < 60000);
    }
    for (int32_t t = -5000; t <= 129229504; t += 997331) assert(fabs(fpvos_track_ticks(t) - t * 48.0 / 35.0) < 2.0);

    fpvos_bins_sched s;
    fpvos_track tr;
    memset(&s, 0, sizeof s);
    memset(&tr, 0, sizeof tr);
    double period = 31550.17, at = 9000.4, eps = -1.45; /* samples; tones */
    fpvos_bins_order(&s, 1u, (int32_t)(at * FPVOS_BINS_ONE), (int32_t)(31550.0 * FPVOS_BINS_ONE));
    fpvos_track_start(&tr, (int32_t)(-1.46 * FPVOS_STEP_TONE));
    tr.table = tr.step;
    double worst = 0.0, worst_eps = 0.0;
    int tables = 0, bursts = 0;
    for (uint32_t seq = 2u; seq < 6000u; seq++) {
        fpvos_bins_step o;
        at += seq == 2u ? period - 5600.0 : 0.0; /* it begins with one after the order */
        if (s.k == 0u && fpvos_track_retune(&tr)) tr.table = tr.step, tables++;
        const int run = fpvos_bins_next(&s, seq, &o);
        if (run && o.count) {
            uint32_t num[FPVOS_NUM_BYTES / 4] = { 0 };
            const double late = floor(at + 0.5) - o.pos, left = eps - (double)tr.table / FPVOS_STEP_TONE;
            const int lost = o.burst % 50u > 45u;
            for (uint32_t n = 0u; n < o.count; n++) {
                const uint32_t sy = o.k + n, place = (o.place + n * 544u) % 35u;
                const double a = 2.0 * PI_D * (left * sy * 544.0 + (double)tr.table / FPVOS_STEP_TONE * (sy * 544.0 - place)) / 512.0 + 0.2;
                num[3u * n] = (uint32_t)(int32_t)(lost ? (int)(xorshift32() % 60000u) - 30000 : 200000.0 * cos(a));
                num[3u * n + 1u] = (uint32_t)(int32_t)(lost ? (int)(xorshift32() % 60000u) - 30000 : 200000.0 * sin(a));
            }
            num[FPVOS_NUM_SLOPE] = (uint32_t)(int32_t)(400000.0 * cos(-2.0 * PI_D * late / 512.0));
            num[FPVOS_NUM_SLOPE + 1] = (uint32_t)(int32_t)(400000.0 * sin(-2.0 * PI_D * late / 512.0));
            num[FPVOS_NUM_ALONG] = 90000u;
            num[FPVOS_NUM_ALL] = 100000u;
            fpvos_burst_add(&tr.b, num, o.k, o.count, o.place);
            if (o.k + o.count == 27u) {
                if (++bursts > 60) {
                    if (fabs(late) > worst) worst = fabs(late);
                    if (fabs(left) > worst_eps) worst_eps = fabs(left);
                }
                fpvos_track_burst(&tr, &s);
                assert((tr.missed != 0u) == lost);
                period += 1e-4;
                eps += 2e-5;
                at += period;
            }
        }
        at -= 5600.0;
    }
    /* Replies: one 3600 us after a burst, also across the timer's end; then the one nearest to any time */
    for (uint32_t i = 0u; i < 400u; i++) {
        const uint32_t block = (uint32_t)((uint64_t)i * 40000003u % FPVOS_SCHED_WRAP), k = i * 7u % 80u;
        const double cycle = fpvos_track_ticks(s.period) / 256.0, first = block + fpvos_track_ticks(s.pos) / 256.0 + 3600.0 * 122.88;
        const double tx = fmod(first + (k - 40.0) * cycle + FPVOS_SCHED_WRAP, FPVOS_SCHED_WRAP);
        const int32_t after = fpvos_track_reply_after(&s, block, (uint32_t)tx, (uint32_t)((tx - floor(tx)) * 256.0));
        assert(fabs(after / 256.0 - 3600.0 * 122.88) < 0.5);
        uint32_t frac;
        const double near = fmod(tx + (i % 2u ? 0.45 : -0.45) * cycle + FPVOS_SCHED_WRAP, FPVOS_SCHED_WRAP);
        const double got = fpvos_track_reply(&s, block, after, (uint32_t)near, &frac) + frac / 256.0;
        assert(got < FPVOS_SCHED_WRAP && fabs(remainder(got - tx, FPVOS_SCHED_WRAP)) < 0.5);
    }
    printf("tracking: %d bursts, up to %.2f samples and %.4f tones off, %d tables\n", bursts, worst, worst_eps, tables);
    assert(bursts > 1000 && worst < 2.0 && worst_eps < 0.006 && tables > 3 && tables < 12);
}

/* The start without the host: an air unit that comes, goes and comes back, over noise, as the bridge and the DSP find it. `eps`:
 * its carrier, in tones; `stranger`: it is not the one looked for. Bursts are 1 (rms), the noise is `noise` in the same band. */
static void test_seek(double eps, double noise, int stranger) {
    enum { N = AR8030_TONES_5M, LONG = FPVOS_SEEK_LEAD + 27 * 544, BLOCKS = 900 };
    static double wave[LONG][2];
    static ar8030_ci16 packed[AR8030_SLOT_OUT], time[FPVOS_BINS_HIST + AR8030_SLOT_OUT], bins[11 * 512];
    static uint32_t tab[FPVOS_TAB_WORDS];
    static uint8_t out[FPVOS_WORDS_END];
    static ar8030_soft_state st;
    static fpvos_seek seek;
    static fpvos_track track;
    static fpvos_bins_sched sched;
    uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS], sym0[2][N];
    double turn[512][2], last[N][2]; /* the last symbol's tones */
    ar8030_gen_pilots_5m(pilots, signs, NULL);
    for (int i = 0; i < 512; i++) {
        turn[i][0] = cos(2.0 * PI_D * i / 512.0);
        turn[i][1] = sin(2.0 * PI_D * i / 512.0);
    }
    memset(&st, 0, sizeof st);
    memset(&seek, 0, sizeof seek);
    memset(&track, 0, sizeof track);
    memset(&sched, 0, sizeof sched);
    memset(time, 0, sizeof time);
    memset(tab, 0, sizeof tab);
    for (int i = 0; i < 2; i++) {
        for (int t = 0; t < N; t++) sym0[i][t] = (int8_t)(t % 2 ? (xorshift32() >> 31 ? 1 : -1) : 0);
        ar8030_sym0_words(sym0[i], &tab[FPVOS_TAB_SYM0 + i * N]);
    }
    if (stranger) for (int t = 1; t < N; t += 2) sym0[1][t] = (int8_t)(xorshift32() >> 31 ? 1 : -1);
    for (int s = 0; s < 27; s++) {
        double tone[N][2];
        for (int t = 0; t < N; t++) {
            tone[t][0] = s ? (xorshift32() >> 31 ? 0.707 : -0.707) : 1.414 * sym0[1][t];
            tone[t][1] = s > 2 ? (xorshift32() >> 31 ? 0.707 : -0.707) : 0.0;
            if (s == 1 || s == 2) tone[t][0] *= 1.414;
        }
        for (int j = 0; s > 2 && j < AR8030_WIDE_PILOTS; j++) {
            const int k = (s - 3) * AR8030_WIDE_PILOTS + j;
            tone[pilots[k]][0] = signs[k], tone[pilots[k]][1] = 0.0;
        }
        memcpy(last, tone, sizeof last);
        for (int n = 0; n < 512; n++) {
            double re = 0.0, im = 0.0;
            for (int t = 0; t < N; t++) {
                const double *w = turn[(t < N / 2 ? 512 - N / 2 + t : t - N / 2 + 1) * n % 512];
                re += tone[t][0] * w[0] - tone[t][1] * w[1];
                im += tone[t][0] * w[1] + tone[t][1] * w[0];
            }
            double *to = wave[FPVOS_SEEK_LEAD + s * 544 + 32 + n];
            to[0] = re / sqrt((double)N), to[1] = im / sqrt((double)N);
        }
        memcpy(wave[FPVOS_SEEK_LEAD + s * 544], wave[FPVOS_SEEK_LEAD + s * 544 + 512], 32 * sizeof *wave);
    }
    for (int n = 0; n < FPVOS_SEEK_LEAD; n++) memcpy(wave[n], wave[FPVOS_SEEK_LEAD + 1 + n * 3 % 9000], sizeof *wave);

    const double size = noise > 1.0 ? 2500.0 / noise : 2500.0, period = 31550.2;
    double at = 5600.0 * 40.0 + 1234.0; /* the first burst; from block 300 to 500 it is away, and then it is elsewhere */
    int got = -1, again = -1, lost = -1, wrong = 0, bursts = 0;
    for (int b = 0; b < BLOCKS; b++) {
        const uint32_t seq = 77u + (uint32_t)b;
        fpvos_bins_step q = { 0, 0u, 0u, 0u, 0, 0u };
        if (b == 500) at += 9876.0;
        for (int n = 0; n < AR8030_SLOT_OUT; n++) {
            const double now = b * 5600.0 + n;
            if (now >= floor(at) + LONG) at += period;
            const int on = now >= floor(at) && (b < 300 || b >= 500), i = (int)(now - floor(at));
            const double g = size * noise * sqrt(-log((xorshift32() + 1.0) / 4294967297.0)), h = 2.0 * PI_D * rand_uniform();
            const double a = 2.0 * PI_D * (eps * fmod(now, 512.0 * 100000.0) / 512.0 - 3.0 * (n % 35) / 35.0), c = cos(a), s = sin(a);
            const double re = on ? size * wave[i][0] : 0.0, im = on ? size * wave[i][1] : 0.0;
            const int part = n % 560;
            ar8030_ci16 *p = &packed[n - part + part % 35 * 16 + part / 35];
            p->i = (int16_t)fmax(-24000.0, fmin(24000.0, re * c - im * s + g * cos(h)));
            p->q = (int16_t)fmax(-24000.0, fmin(24000.0, re * s + im * c + g * sin(h)));
        }
        if (seek.state != FPVOS_SEEK_ING && sched.k == 0u && fpvos_track_retune(&track)) {
            for (uint32_t i = 0u; i < FPVOS_TAB_MAPS; i++) tab[i] = fpvos_tab_word(track.step, i);
            track.table = track.step;
        }
        const int ing = seek.state == FPVOS_SEEK_ING;
        if (!ing) (void)fpvos_bins_next(&sched, seq, &q);
        ar8030_slot_bins(tab, time, packed, q.first, (int)q.count, (int)q.place, 1, bins);
        if (ing) {
            uint32_t num[FPVOS_SEEK_WORDS];
            ar8030_slot_seek(time, num);
            if (fpvos_seek_block(&seek, seq, num)) fpvos_seek_try(&seek, seq, &sched, &track);
        } else if (q.count) {
            uint32_t num[FPVOS_NUM_BYTES / 4];
            ar8030_slot_soft(&st, tab, NULL, bins, (int)q.k, (int)q.count, (int)q.place, out);
            memcpy(num, out, sizeof num);
            fpvos_burst_add(&track.b, num, q.k, q.count, q.place);
            if (q.k + q.count < 27u) continue;
            fpvos_track_burst(&track, &sched);
            int same = 0; /* no code words here: they come out right if the points do, and not at all with wrong signs */
            for (int t = 0; t < N; t++) same += (st.kept[11][t].i > 0) == (last[t][0] > 0.0);
            if (fpvos_seek_burst(&seek, seq, &sched, &track, same > N * 3 / 4)) lost = b;
            if (seek.state != FPVOS_SEEK_HAS) continue;
            if (got < 0) got = b;
            if (b >= 500 && again < 0) again = b;
            if (b > 306 && b < 500 && track.missed == 0u) wrong++;
            bursts += track.missed == 0u;
        }
    }
    printf("search: carrier %.2f, noise %.2f: found after %d ms, lost after %d, found again after %d, %d bursts, %d wrong\n",
           eps, noise, got < 0 ? -1 : got - 40, lost < 0 ? -1 : lost - 300, again < 0 ? -1 : again - 500, bursts, wrong);
    assert(wrong == 0);
    if (stranger) {
        assert(got < 0);
        return;
    }
    const int most = eps < -0.8 && eps > -1.7 ? 25 : 120; /* else some tones are tried in vain first */
    assert(got >= 40 && got < 40 + most && lost > 300 && lost < 300 + 85 && again >= 500 && again < 500 + 25);
    assert(bursts > (BLOCKS - 240 - 2 * most) * 10 / 57);
    assert(fabs((double)track.step / FPVOS_STEP_TONE - eps) < 0.01);
}

/* Half a burst of points, some of them hit by interference, back to its code words' bits. */
static void test_soft_words(int bits, int half) {
    enum { N = AR8030_TONES_5M, S = AR8030_HALF_SYMS, D = AR8030_WIDE_DATA_TONES, L = AR8030_LDPC_N, W = 2 * AR8030_PAIRS_MAX };
    const int each = bits > 1 ? bits / 2 : 1;   /* bits on an axis: its sign, then its size */
    static uint16_t pilots[24 * AR8030_WIDE_PILOTS], data[24 * D], map[W * L];
    static int8_t signs[24 * AR8030_WIDE_PILOTS];
    static uint8_t in_phase[24 * D], quadrature[24 * D], sent[W][L], air[S][N][6];
    static ar8030_ci16 z[S][N], h[N];
    static int16_t llr[W][L];
    static ar8030_words_tab tab;
    ar8030_gen_pilots_5m(pilots, signs, data);
    ar8030_tone_signs(data, D, in_phase, quadrature);
    const int words = S * D * bits / L, all = words * L;
    for (int i = 0; i < all / 2; i++) {     /* the first half of the words has either of two places six symbols apart */
        const int j = (int)(xorshift32() % (uint32_t)(i + 1));
        map[i] = map[j];
        map[j] = (uint16_t)i;
    }
    for (int i = 0; i < all / 2; i++) {
        map[i] = (uint16_t)(map[i] + (int)(xorshift32() >> 31) * all / 2);
        map[i + all / 2] = (uint16_t)((map[i] + all / 2) % all);
    }
    assert(ar8030_words_table(&tab, map, words, AR8030_LDPC_R12, bits) == 0 && !tab.twice && tab.pairs == words / 2);

    ar8030_ci16 by[S];
    int twice[S];
    for (int t = 0; t < N; t++) h[t] = (ar8030_ci16){ (int16_t)(3000 + 5 * t), (int16_t)(1000 - 3 * t) };
    memset(z, 0, sizeof z);
    double mean = 0.0;
    for (int t = 0; t < N; t++) mean += (h[t].i * h[t].i + h[t].q * h[t].q) / 32768.0 / N;
    for (int s = 0; s < S; s++) {           /* by = what the pilots add up to, 24 of them / 16, doubled */
        twice[s] = s % 3;
        by[s] = (ar8030_ci16){ (int16_t)(2500 * (1 << twice[s])), (int16_t)(-1500 * (1 << twice[s])) };
    }
    const int k = AR8030_LDPC_N / 2;
    for (int w = 0; w < words; w++) {
        for (int i = 0; i < L; i++) {
            const int at = map[w * L + i], s = at / (D * bits), j = at % (D * bits) / bits, b = at % bits;
            const int bit = sent[w][i] = (uint8_t)(xorshift32() >> 31);
            air[s][j][b] = (uint8_t)(bit ^ (i < k));
        }
    }
    for (int s = 0; s < S; s++) {
        for (int j = 0; j < D * (bits > 1 ? 2 : 1); j++) {
            const int at = (half * S + s) * D + j % D, t = data[at], q = j / D;
            const uint8_t *b = &air[s][j % D][q * each];
            const double level = bits == 6 ? (4 + (b[1] ? -1 : 1) * (b[2] ? 1 : 3)) / sqrt(42.0) : bits == 4 ? (b[1] ? 1 : 3) / sqrt(10.0) : sqrt(1.0 / bits);
            /* A point is |by| * a pilot's size: that is |by| * 16 / 24, not doubled, scaled by the tone's power */
            const double pilot = hypot(by[s].i, by[s].q) / (1 << twice[s]) * 16.0 / 24.0;
            const int size = (int)lround(level * pilot * hypot(by[s].i, by[s].q) / 32768.0 * (h[t].i * h[t].i + h[t].q * h[t].q) / 32768.0 / mean);
            *(q ? &z[s][t].q : &z[s][t].i) = (int16_t)(b[0] != (q ? quadrature : in_phase)[at] ? size : -size);
        }
    }
    ar8030_soft_words(&tab, half, (const ar8030_ci16 (*)[N])z, by, twice, h, llr);
    int least = 1 << 20, most = 0;
    for (int w = 0; w < words; w++) {
        for (int i = 0; i < L; i++) {
            assert((llr[w][i] > 0) == !sent[w][i]);
            least = abs(llr[w][i]) < least ? abs(llr[w][i]) : least;
            most = abs(llr[w][i]) > most ? abs(llr[w][i]) : most;
        }
    }
    assert(least > 10 && most <= AR8030_SOFT_LIMIT);

    ar8030_ci16 *hit = &z[5][data[5 * D + 100]];
    hit->i = 32767;                         /* one tone of interference: no bit counts more than the limit */
    ar8030_soft_words(&tab, half, (const ar8030_ci16 (*)[N])z, by, twice, h, llr);
    for (int w = 0; w < words; w++) for (int i = 0; i < L; i++) assert(abs(llr[w][i]) <= AR8030_SOFT_LIMIT);

    /* The data bits' way back from the DSP: each vector of 16 lanes shifts its row's words and sets their highest bits */
    for (int rate = 0; rate < 3; rate++) {
        static const int k_rows[3] = { 5, 7, 6 };
        const int n = L - ar8030_ldpc_checks((ar8030_ldpc_rate)rate), rows = k_rows[rate], pairs = rate == AR8030_LDPC_R34 ? 2 : words / 2;
        static uint16_t packed[AR8030_PAIRS_MAX * 7][32];
        static uint8_t back[W * L];
        memset(packed, 0, sizeof packed);
        for (int i = 0; i < pairs * n; i++) {
            for (int half2 = 0; half2 < 2; half2++) {
                uint16_t *v = &packed[i / n * rows + i % n / 16 % rows][2 * (i % 16) + half2];
                *v = (uint16_t)(*v >> 1 | sent[i / n + half2 * pairs][i % n] << 15);
            }
        }
        ar8030_words_bits((const uint8_t *)packed, rate, pairs, back);
        for (int i = 0; i < 2 * pairs * n; i++) assert(back[i] == sent[i / n][i % n]);
    }

    map[3] ^= 1;                            /* a map without the property is refused */
    assert(ar8030_words_table(&tab, map, words, AR8030_LDPC_R12, bits) == -1);
}

/* The base rates: found by what is on I and by the tones' halves, whatever the header names, also in noise; then corrected.
 * And a faster rate stays what the header names. */
static void test_slot_words_base(int mcs, double noise) {
    enum { N = AR8030_TONES_5M, S = AR8030_HALF_SYMS, D = AR8030_WIDE_DATA_TONES, P = AR8030_WIDE_PILOTS, L = AR8030_LDPC_N, PAIR = AR8030_PAIR_IDX };
    static uint16_t pilots[24 * P], data[24 * D], map[2][2 * L];
    static int8_t signs[24 * P];
    static uint8_t in_phase[24 * D], quadrature[24 * D], word[2][L], got[2 * L];
    static uint32_t tab[FPVOS_TAB_WORDS], maps[FPVOS_MAPS_WORDS];
    static uint8_t out[FPVOS_WORDS_END];
    static ar8030_words_tab w;
    static ar8030_soft_state st;
    ar8030_gen_pilots_5m(pilots, signs, data);
    ar8030_tone_signs(data, D, in_phase, quadrature);
    tab[FPVOS_TAB_MAPS] = 1u;
    for (int slow = 0; slow < 2; slow++) {
        for (int i = 0; i < L; i++) {
            const int j = (int)(xorshift32() % (uint32_t)(i + 1));
            map[slow][i] = map[slow][j];
            map[slow][j] = (uint16_t)i;
        }
        for (int i = 0; i < L; i++) map[slow][i + L] = (uint16_t)((map[slow][i] + L) % (2 * L));
        assert(ar8030_words_table(&w, map[slow], slow ? 1 : 2, AR8030_LDPC_R12, 1) == 0 && w.pairs == 1 && w.twice == slow);
        memcpy(maps + (18 + slow) * PAIR, w.idx, (size_t)(1 + slow) * PAIR * 4u);
    }
    memset(&st, 0, sizeof st);
    st.rate = 3;
    for (int t = 0; t < N; t++) st.h[t] = (ar8030_ci16){ 4000, 0 };
    const int half = 1, words = mcs < 0 ? 1 : 2, used = D * words / 2;
    const double size = 2500.0 * 2500.0 / 32768.0 * 16.0 / 24.0;
    for (int v = 0; v < 2; v++) {
        uint8_t info[L / 2];
        for (int i = 0; i < L / 2; i++) info[i] = (uint8_t)(xorshift32() >> 31);
        ar8030_ldpc_encode_word(info, word[v]);
    }
    int sent[S][D];
    for (int v = 0; v < words; v++) for (int i = 0; i < L; i++) sent[map[mcs < 0][v * L + i] / used][map[mcs < 0][v * L + i] % used] = word[v][i] ^ (i < L / 2);
    for (int k = 15; k < 27; k++) {
        const int s = k - 3, row = s - half * S;
        ar8030_ci16 *z = st.kept[row];
        const ar8030_ci16 by = { 2500 * 4, 0 }; /* doubled until it is over 8191 */
        double x[N][2] = { { 0.0 } };
        for (int j = 0; j < P; j++) x[pilots[s * P + j]][0] = 1.0;
        for (int j = 0; j < D; j++) {
            const int at = s * D + j;
            if (mcs > 0) x[data[at]][0] = xorshift32() >> 31 ? sqrt(0.5) : -sqrt(0.5), x[data[at]][1] = xorshift32() >> 31 ? sqrt(0.5) : -sqrt(0.5);
            else x[data[at]][0] = sent[row][j % used] != in_phase[at] ? 1.0 : -1.0;
        }
        for (int t = 0; t < N; t++) {
            double g[2];
            for (int a = 0; a < 2; a++) {
                g[a] = -6.0;
                for (int i = 0; i < 12; i++) g[a] += xorshift32() / 4294967296.0;
            }
            z[t] = (ar8030_ci16){ (int16_t)lround(4.0 * size * (x[t][0] + noise * g[0])), (int16_t)lround(4.0 * size * (x[t][1] + noise * g[1])) };
        }
        st.by[row] = by;
        st.twice[row] = 2;
        ar8030_slot_words(&st, tab, maps, k, out);
    }
    uint32_t head[5];
    memcpy(head, out + FPVOS_WORDS_AT, sizeof head);
    assert(head[0] == (mcs > 0 ? 3u : mcs ? 7u : 6u) && head[1] == (uint32_t)half && head[2] == (mcs > 0 ? 4u : 1u));
    if (mcs > 0) return;
    assert(head[4] == 0u);
    ar8030_words_bits(out + FPVOS_WORDS_AT + FPVOS_WORDS_HEAD, AR8030_LDPC_R12, 1, got);
    for (int i = 0; i < L; i++) assert(got[i] == word[mcs < 0 ? 0 : i / (L / 2)][i % (L / 2)]);
}

static void test_nco_and_2m5_resampler(void) {
    /* Generate a complex tone at -240 kHz sampled at 15.36 MS/s, mix by +240 kHz to DC,
     * and resample 35/192 -> 2.8 MS/s (exact 2.5 MHz bind mode rate). */
    const size_t n_in = 15360; /* 1.0 ms */
    ar8030_ci16 *iq = calloc(n_in, sizeof(ar8030_ci16));
    assert(iq != NULL);
    for (size_t n = 0; n < n_in; n++) {
        double phi = -2.0 * PI_D * 240000.0 * (double)n / 15.36e6;
        iq[n].i = (int16_t)lround(12000.0 * cos(phi));
        iq[n].q = (int16_t)lround(12000.0 * sin(phi));
    }
    ar8030_nco_shift_ci16(iq, n_in, +240000.0, 15.36e6);

    ar8030_resampler rs;
    assert(ar8030_resampler_init(&rs, 35, 192, 16) == 0);
    ar8030_cf *out = calloc(3000, sizeof(ar8030_cf));
    assert(out != NULL);
    size_t got = ar8030_resample_ci16_to_cf(&rs, iq, n_in, out, 3000);
    assert(got == 2800);

    /* Steady-state middle samples should sit tightly at (12000, 0). */
    double err_re = 0.0, err_im = 0.0;
    for (size_t i = 200; i < 2600; i++) {
        double dr = fabs((double)out[i].re - 12000.0);
        double di = fabs((double)out[i].im);
        if (dr > err_re) err_re = dr;
        if (di > err_im) err_im = di;
    }
    printf("ar8030_dsp_rx_test: NCO+2.5MHz (35/192) got=%zu max_err=(%.2f, %.2f)\n", got, err_re, err_im);
    assert(err_re < 8.0 && err_im < 8.0);

    free(out);
    free(iq);
    ar8030_resampler_free(&rs);
}

static void test_universal_pilots_and_pilot_mrc(void) {
    uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t   signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    uint16_t data[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES];
    ar8030_gen_pilots_5m(pilots, signs, data);

    /* Check exact comb structure on sym 0 and sym 1 and disjointness from data tones. */
    assert(ar8030_tone_5m(pilots[0]) == -205);
    assert(ar8030_tone_5m(pilots[AR8030_WIDE_PILOTS - 1]) == 209);
    assert(ar8030_tone_5m(pilots[AR8030_WIDE_PILOTS]) == -214);
    for (int s = 0; s < (int)AR8030_DL_DATA_SYMBOLS; s++) {
        uint8_t seen[AR8030_TONES_5M] = { 0 };
        for (int j = 0; j < AR8030_WIDE_PILOTS; j++) {
            uint16_t idx = pilots[s * AR8030_WIDE_PILOTS + j];
            assert(idx < AR8030_TONES_5M && !seen[idx]);
            seen[idx] = 1;
            assert(signs[s * AR8030_WIDE_PILOTS + j] == 1 || signs[s * AR8030_WIDE_PILOTS + j] == -1);
            if (j > 0) assert(ar8030_tone_5m(idx) - ar8030_tone_5m(pilots[s * AR8030_WIDE_PILOTS + j - 1]) == 18);
        }
        for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
            uint16_t idx = data[s * AR8030_WIDE_DATA_TONES + j];
            assert(idx < AR8030_TONES_5M && !seen[idx]);
            seen[idx] = 2;
        }
    }

    /* Build a partial 16-symbol burst starting at data symbol 6 (ds_off = 6) with
     * smooth frequency-selective channels on 2 antennas and verify pilot lock + pilot-MRC recovery. */
    const int avail = 16;
    const int true_dsoff = 6;
    ar8030_cf *s0 = calloc((size_t)avail * AR8030_TONES_5M, sizeof(ar8030_cf));
    ar8030_cf *s1 = calloc((size_t)avail * AR8030_TONES_5M, sizeof(ar8030_cf));
    ar8030_cf *tx = calloc((size_t)avail * AR8030_TONES_5M, sizeof(ar8030_cf));
    assert(s0 && s1 && tx);

    for (int s = 0; s < avail; s++) {
        int ds = s + true_dsoff;
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            float bi = (xorshift32() & 1u) ? 0.70710678f : -0.70710678f;
            float bq = (xorshift32() & 1u) ? 0.70710678f : -0.70710678f;
            tx[s * (int)AR8030_TONES_5M + i] = (ar8030_cf){ bi, bq };
        }
        for (int j = 0; j < AR8030_WIDE_PILOTS; j++) {
            uint16_t idx = pilots[ds * AR8030_WIDE_PILOTS + j];
            tx[s * (int)AR8030_TONES_5M + idx] = (ar8030_cf){ (float)signs[ds * AR8030_WIDE_PILOTS + j], 0.0f };
        }
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            double t = (double)ar8030_tone_5m(i);
            /* Smooth per-antenna channel with linear delay slope + slow phase + CPE per symbol */
            double ph0 = 0.7 + 0.004 * t + 0.15 * (double)s;
            double ph1 = -1.2 - 0.003 * t + 0.15 * (double)s;
            double g0 = 1.4 + 0.1 * cos(0.01 * t);
            double g1 = 0.9 + 0.1 * sin(0.01 * t);
            ar8030_cf x = tx[s * (int)AR8030_TONES_5M + i];
            s0[s * (int)AR8030_TONES_5M + i] = (ar8030_cf){
                (float)(g0 * (x.re * cos(ph0) - x.im * sin(ph0))),
                (float)(g0 * (x.re * sin(ph0) + x.im * cos(ph0)))
            };
            s1[s * (int)AR8030_TONES_5M + i] = (ar8030_cf){
                (float)(g1 * (x.re * cos(ph1) - x.im * sin(ph1))),
                (float)(g1 * (x.re * sin(ph1) + x.im * cos(ph1)))
            };
        }
    }

    int found_dsoff = -99;
    float coh = ar8030_find_pilot_lock_5m(s0, avail, pilots, signs, 0, &found_dsoff);
    printf("ar8030_dsp_rx_test: universal pilot lock coh=%.4f ds_off=%d (true=%d)\n",
           (double)coh, found_dsoff, true_dsoff);
    assert(coh > 0.99f && found_dsoff == true_dsoff);

    int errs = 0, total = 0;
    for (int s = 0; s < avail; s++) {
        int ds = s + found_dsoff;
        const ar8030_cf *in_a[AR8030_MAX_ANT] = {
            s0 + (size_t)s * AR8030_TONES_5M,
            s1 + (size_t)s * AR8030_TONES_5M,
            NULL, NULL
        };
        ar8030_cf eq[AR8030_TONES_5M];
        ar8030_pilot_equalize_symbol_5m(in_a, 2,
                                        pilots + ds * AR8030_WIDE_PILOTS,
                                        signs + ds * AR8030_WIDE_PILOTS,
                                        0, eq);
        for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
            uint16_t idx = data[ds * AR8030_WIDE_DATA_TONES + j];
            ar8030_cf want = tx[s * (int)AR8030_TONES_5M + idx];
            if ((eq[idx].re > 0.0f) != (want.re > 0.0f)) errs++;
            if ((eq[idx].im > 0.0f) != (want.im > 0.0f)) errs++;
            total += 2;
        }
    }
    assert(errs == 0 && total == avail * AR8030_WIDE_DATA_TONES * 2);

    free(tx); free(s1); free(s0);
}

static void test_demod_wide_qpsk_and_16qam(void) {
    uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t   signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    uint16_t data[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES];
    ar8030_gen_pilots_5m(pilots, signs, data);

    float sure[AR8030_TONES_5M];
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) sure[i] = 10.0f;

    for (int bpt = 2; bpt <= 4; bpt += 2) {
        const int four = (bpt == 4);
        const float inner = four ? (float)(1.0 / sqrt(10.0)) : (float)(1.0 / sqrt(2.0));
        const size_t blk_tones = (AR8030_DL_DATA_SYMBOLS / 2u) * AR8030_WIDE_DATA_TONES;
        const size_t blk_bits = blk_tones * (size_t)bpt;
        const size_t blk_bytes = blk_bits / 8u;

        ar8030_cf *Y = calloc(AR8030_DL_SYMBOLS * AR8030_TONES_5M, sizeof(ar8030_cf));
        uint8_t *want[2] = { calloc(blk_bytes, 1), calloc(blk_bytes, 1) };
        uint8_t *got[2]  = { calloc(blk_bytes, 1), calloc(blk_bytes, 1) };
        int8_t  *soft[2] = { calloc(blk_bits, 1),  calloc(blk_bits, 1) };
        assert(Y && want[0] && want[1] && got[0] && got[1] && soft[0] && soft[1]);

        for (int s = 0; s < (int)AR8030_DL_DATA_SYMBOLS; s++) {
            int h = s / 12;
            size_t base_k = (size_t)(s % 12) * AR8030_WIDE_DATA_TONES;
            double ph = 0.35 - 0.04 * (double)s;
            double sl = 0.0025 * ((s & 1) ? 1.0 : -1.0);
            ar8030_cf *y = Y + (size_t)(s + 3) * AR8030_TONES_5M;

            for (int j = 0; j < AR8030_WIDE_PILOTS; j++) {
                uint16_t idx = pilots[s * AR8030_WIDE_PILOTS + j];
                double a = ph + sl * (double)ar8030_tone_5m(idx);
                float sg = (float)signs[s * AR8030_WIDE_PILOTS + j];
                y[idx] = (ar8030_cf){ (float)(sg * cos(a)), (float)(sg * sin(a)) };
            }
            for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
                uint16_t idx = data[s * AR8030_WIDE_DATA_TONES + j];
                size_t nb = (base_k + (size_t)j) * (size_t)bpt;
                int b0 = (int)(xorshift32() & 1u);
                int b1 = four ? (int)(xorshift32() & 1u) : 1;
                int b2 = (int)(xorshift32() & 1u);
                int b3 = four ? (int)(xorshift32() & 1u) : 1;
                if (b0) want[h][nb >> 3] |= (uint8_t)(0x80u >> (nb & 7));
                nb++;
                if (four) {
                    if (b1) want[h][nb >> 3] |= (uint8_t)(0x80u >> (nb & 7));
                    nb++;
                }
                if (b2) want[h][nb >> 3] |= (uint8_t)(0x80u >> (nb & 7));
                nb++;
                if (four) {
                    if (b3) want[h][nb >> 3] |= (uint8_t)(0x80u >> (nb & 7));
                    nb++;
                }
                float re = (b0 ? 1.0f : -1.0f) * (b1 ? inner : 3.0f * inner);
                float im = (b2 ? 1.0f : -1.0f) * (b3 ? inner : 3.0f * inner);
                double a = ph + sl * (double)ar8030_tone_5m(idx);
                float c = (float)cos(a), sn = (float)sin(a);
                y[idx] = (ar8030_cf){ re * c - im * sn, re * sn + im * c };
            }
        }

        int bad[2] = { -1, -1 };
        ar8030_demod_wide_5m(Y, sure, data, pilots, signs, bpt, got, soft, bad);
        printf("ar8030_dsp_rx_test: demod_wide (%s) bad=[%d,%d]\n",
               four ? "16-QAM" : "QPSK", bad[0], bad[1]);
        assert(bad[0] == 0 && bad[1] == 0);
        assert(memcmp(got[0], want[0], blk_bytes) == 0);
        assert(memcmp(got[1], want[1], blk_bytes) == 0);
        for (int h = 0; h < 2; h++) {
            for (size_t i = 0; i < blk_bits; i++) {
                int wbit = (want[h][i >> 3] >> (7 - (i & 7))) & 1;
                assert((soft[h][i] > 0) == (wbit == 1));
            }
        }
        free(Y);
        free(want[0]); free(want[1]);
        free(got[0]); free(got[1]);
        free(soft[0]); free(soft[1]);
    }
}

static void test_rhythm_tracker_and_burst_onset(void) {
    /* 1. Multi-burst OLS lock across 32-bit 122.88 MHz tick wrap + +25 ppm drift + missed bursts + outliers */
    ar8030_rhythm_tracker rt;
    ar8030_rhythm_init(&rt, 0.0, 0.0, 0.0);

    const double true_cycle_us = AR8030_TDD_CYCLE_5M_US * (1.0 + 25e-6);
    const double true_cycle_ticks = true_cycle_us * AR8030_S2_TICKS_PER_US;
    const int64_t t0 = (int64_t)0xffff0000u; /* forces 32-bit wrap after first burst */

    static const int k_seq[] = { 0, 1, 2, 4, 5, 6, 9, 10, 15, 16, 17, 18, 20, 21 };
    for (size_t i = 0; i < sizeof(k_seq) / sizeof(k_seq[0]); i++) {
        double jitter_ticks = (double)rand_uniform() * (0.7 * AR8030_S2_TICKS_PER_US);
        int64_t obs = t0 + (int64_t)llround((double)k_seq[i] * true_cycle_ticks + jitter_ticks);
        int ok = ar8030_rhythm_observe_u32(&rt, (uint32_t)obs);
        assert(ok == 1);

        /* Inject a single-burst glitch outlier mid-sequence (must be rejected cleanly). */
        if (i == 6) {
            uint32_t bad = (uint32_t)(obs + (int64_t)(420.0 * AR8030_S2_TICKS_PER_US));
            assert(ar8030_rhythm_observe_u32(&rt, bad) == 0);
        }
    }

    assert(rt.locked == 1);
    assert(rt.rms_us < 1.0);
    double est_cycle_us = rt.cycle_ticks / AR8030_S2_TICKS_PER_US;
    assert(fabs(est_cycle_us - true_cycle_us) < 0.15);

    /* Predict future UL TX slot at k = 25 and verify hardware turnaround offsets. */
    int64_t now64 = t0 + (int64_t)llround(24.2 * true_cycle_ticks);
    ar8030_ul_slot slot;
    assert(ar8030_rhythm_next_ul_u32(&rt, (uint32_t)now64, 12288u, &slot) == 0);
    int64_t true_dl_24 = t0 + (int64_t)llround(24.0 * true_cycle_ticks);
    int64_t true_ul_24 = true_dl_24 + (int64_t)llround(AR8030_UL_OFFSET_5M_US * AR8030_S2_TICKS_PER_US);
    int64_t true_dl = (slot.cycle_k == 24) ? true_dl_24 : (t0 + (int64_t)llround((double)slot.cycle_k * true_cycle_ticks));
    int64_t true_ul = true_dl + (int64_t)llround(AR8030_UL_OFFSET_5M_US * AR8030_S2_TICKS_PER_US);
    (void)true_ul_24;
    double ul_err_us = fabs((double)(slot.ul_tick64 - true_ul)) / AR8030_S2_TICKS_PER_US;
    assert(ul_err_us < 1.0);
    assert(slot.ul_tick64 - slot.pre_slot_tick64 == (int64_t)AR8030_S2_PRE_SLOT_ADVANCE);
    assert(slot.ul_tick64 - slot.txdfe_tick64 == (int64_t)AR8030_S2_TXDFE_ADVANCE);
    assert(slot.tx_off_tick64 - slot.ul_tick64 <= (int64_t)llround(AR8030_S2_MAX_TX_BURST_US * AR8030_S2_TICKS_PER_US));
    assert(slot.pre_slot_tick64 >= now64 + 12288);

    printf("ar8030_dsp_rx_test: rhythm lock T=%.4f us (true=%.4f) rms=%.3f us ul_err=%.3f us\n",
           est_cycle_us, true_cycle_us, rt.rms_us, ul_err_us);

    /* 2. Burst onset detection from simulated DSP OP 3 64 B blocks */
    int64_t energies[64];
    const size_t spb = 128; /* 128 samples @ 15.36 MS/s = 8.333 us / block */
    const int64_t cap_arm = 10000000;
    for (size_t b = 0; b < 64; b++) {
        uint32_t dot_z[16];
        int16_t per_lane = (b < 18) ? 3 : 180;
        for (int l = 0; l < 16; l++) {
            dot_z[l] = (uint32_t)(uint16_t)(per_lane + (l & 1));
        }
        energies[b] = ar8030_iq_dot_block_energy(dot_z);
    }
    int64_t onset_tick = 0;
    double onset_samp = 0.0;
    assert(ar8030_detect_burst_onset_ticks(cap_arm, energies, 64, spb, 15.36e6, &onset_tick, &onset_samp) == 0);
    double true_samp = 17.65 * (double)spb;
    double onset_err_us = fabs((onset_samp - true_samp) / 15.36);
    assert(onset_err_us < 5.0);
    assert(llabs((onset_tick - cap_arm) - (int64_t)llround(onset_samp * 8.0)) <= 1);

    /* 3. Three consecutive phase jumps must re-anchor automatically. */
    int64_t shifted = rt.last_tick64 + (int64_t)llround(2.35 * true_cycle_ticks);
    assert(ar8030_rhythm_observe_u64(&rt, shifted) == 0);
    assert(ar8030_rhythm_observe_u64(&rt, shifted + (int64_t)llround(true_cycle_ticks)) == 0);
    assert(ar8030_rhythm_observe_u64(&rt, shifted + (int64_t)llround(2.0 * true_cycle_ticks)) == 1);
    assert(rt.ring_count == 1 && rt.locked == 0);
}

static void test_uplink_synth_and_dev_roundtrip(void) {
    /* Encode a realistic Open8030 DEV pairing report + port-0 payload */
    open8030_dev_report rep = {
        .state = 1,
        .slot = OPEN8030_SLOT_UNASSIGNED,
        .pairing = 1,
        .rx_channel = 15,
        .slot_value = 0,
        .status_bits = 0x40,
        .local_id = { 0xde, 0xad, 0xbe, 0xef },
    };
    static const uint8_t k_pay[6] = { 0xfe, 0xa5, 0x01, 0x02, 0x03, 0x04 };
    ar8030_cf tx_syms[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES];
    int wire_len = ar8030_ul_build_dev_frame(7, &rep, 0, k_pay, sizeof k_pay, tx_syms);
    assert(wire_len > 24);

    int16_t bins[AR8030_UL_TONES];
    ar8030_ul_default_tones(bins);

    /* Verify both 5 MHz (96/35, -480,062.5 Hz) and 2.5 MHz bind (192/35, -240,000 Hz) modes */
    for (int m = 0; m < 2; m++) {
        ar8030_ul_mode mode = (m == 0) ? AR8030_UL_MODE_5M : AR8030_UL_MODE_2M5;
        size_t cap15 = (mode == AR8030_UL_MODE_2M5) ? 44000u : 22000u;
        ar8030_ci16 *tx15 = calloc(cap15, sizeof(ar8030_ci16));
        ar8030_ci16 *tx15_dsp = calloc(cap15, sizeof(ar8030_ci16));
        ar8030_ci16 *nco_conj = calloc(cap15, sizeof(ar8030_ci16));
        assert(tx15 && tx15_dsp && nco_conj);

        int16_t pk = 0;
        size_t n15 = ar8030_ul_synth_to_15m36(bins, tx_syms, mode, 12000.0f, 1, tx15, cap15, &pk);
        size_t n15_raw = ar8030_ul_synth_to_15m36(bins, tx_syms, mode, 12000.0f, 0, tx15_dsp, cap15, NULL);
        assert(n15 > 20000u && n15 == n15_raw);
        assert(pk > 8000 && pk <= 18000);

        /* Verify pre-conjugated Q15 NCO table matches DSP OP 2 (X * conj(Y) >> 15) within <= 2 LSB */
        double tx_nco_hz = (mode == AR8030_UL_MODE_2M5) ? AR8030_TX_NCO_2M5_HZ : AR8030_TX_NCO_5M_HZ;
        ar8030_ul_gen_nco_q15(nco_conj, n15, tx_nco_hz, 15.36e6);
        int max_nco_diff = 0;
        for (size_t i = 0; i < n15; i++) {
            int64_t xr = tx15_dsp[i].i, xi = tx15_dsp[i].q;
            int64_t yr = nco_conj[i].i, yi = nco_conj[i].q;
            int64_t re = xr * yr + xi * yi;
            int64_t im = xi * yr - xr * yi;
            int32_t dr = (int32_t)((re >= 0) ? (re >> 15) : -(((-re) + 32767) >> 15));
            int32_t di = (int32_t)((im >= 0) ? (im >> 15) : -(((-im) + 32767) >> 15));
            int er = abs(dr - (int)tx15[i].i);
            int ei = abs(di - (int)tx15[i].q);
            if (er > max_nco_diff) max_nco_diff = er;
            if (ei > max_nco_diff) max_nco_diff = ei;
            tx15_dsp[i].i = (int16_t)dr;
            tx15_dsp[i].q = (int16_t)di;
        }
        assert(max_nco_diff <= 2);

        /* Apply arbitrary RF carrier phase + AWGN, then run RX NCO -> downsample -> FFT -> LDPC -> MAC */
        const double rx_phi = (m == 0) ? 1.15 : -2.30;
        const double cphi = cos(rx_phi), sphi = sin(rx_phi);
        for (size_t i = 0; i < n15; i++) {
            double xr = tx15_dsp[i].i, xi = tx15_dsp[i].q;
            long yr = lround(xr * cphi - xi * sphi + rand_uniform() * 45.0);
            long yi = lround(xr * sphi + xi * cphi + rand_uniform() * 45.0);
            if (yr > 32767) yr = 32767;
            if (yr < -32768) yr = -32768;
            if (yi > 32767) yi = 32767;
            if (yi < -32768) yi = -32768;
            tx15_dsp[i].i = (int16_t)yr;
            tx15_dsp[i].q = (int16_t)yi;
        }

        ar8030_nco_shift_ci16(tx15_dsp, n15, -tx_nco_hz, 15.36e6);

        ar8030_resampler down;
        int d_down = (mode == AR8030_UL_MODE_2M5) ? 192 : 96;
        assert(ar8030_resampler_init(&down, 35, d_down, 16) == 0);
        size_t want_td = AR8030_UL_DATA_SYMBOLS * AR8030_SYM_5M;
        ar8030_cf *rx_td = calloc(want_td + 64u, sizeof(ar8030_cf));
        assert(rx_td != NULL);
        size_t got_td = ar8030_resample_ci16_to_cf(&down, tx15_dsp, n15, rx_td, want_td + 64u);
        ar8030_resampler_free(&down);
        assert(got_td >= want_td - 2u);

        ar8030_cf rx_syms[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES];
        for (int s = 0; s < (int)AR8030_UL_DATA_SYMBOLS; s++) {
            ar8030_cf x[AR8030_FFT_5M];
            size_t base = (size_t)s * AR8030_SYM_5M + AR8030_CP_5M;
            for (size_t i = 0; i < AR8030_FFT_5M; i++) {
                x[i] = (base + i < got_td) ? rx_td[base + i] : (ar8030_cf){ 0.0f, 0.0f };
            }
            ar8030_fft(x, (int)AR8030_FFT_5M);
            for (int j = 0; j < (int)AR8030_UL_TONES; j++) {
                int bin = ((int)bins[j] + (int)AR8030_FFT_5M) & (int)(AR8030_FFT_5M - 1u);
                rx_syms[s * (int)AR8030_UL_TONES + j] = x[bin];
            }
        }

        uint8_t dec_mac[AR8030_LDPC_K / 8];
        open8030_mac_packet pkt;
        int flips = -1;
        assert(ar8030_ul_demod_dev_frame(rx_syms, dec_mac, &pkt, &flips) == 0);
        assert(pkt.seq == 7);
        assert(pkt.outband_len == 16);
        assert((pkt.outband[4] & 0x40u) != 0u); /* pairing bit set */
        assert(memcmp(pkt.outband + 8, rep.local_id, 4) == 0);
        assert(pkt.payload_count == 1 && pkt.payloads[0].length == sizeof k_pay);
        assert(memcmp(pkt.payloads[0].data, k_pay, sizeof k_pay) == 0);

        printf("ar8030_dsp_rx_test: UL %s synth+DSP-NCO+LDPC+MAC round-trip OK (n15=%zu pk=%d nco_diff=%d flips=%d)\n",
               (mode == AR8030_UL_MODE_2M5) ? "2.5MHz" : "5MHz", n15, pk, max_nco_diff, flips);

        free(rx_td);
        free(nco_conj);
        free(tx15_dsp);
        free(tx15);
    }
}

static void test_bb28_and_rfc_tx_builders(void) {
    /* 1. Exact 0x52000028 (subframe[31:20], tick[19:0]) wrap-around math */
    uint32_t b0 = (1023u << 20) | 122800u;
    uint32_t b1 = (0u << 20) | 20u;
    assert(ar8030_bb28_diff_ticks(b1, b0) == 100);
    assert(ar8030_bb28_diff_ticks(b0, b1) == -100);
    assert(ar8030_ticks_to_bb28((int64_t)ar8030_bb28_to_ticks(b0) + 100) == b1);
    assert(ar8030_ticks_to_bb28(-80) == ((1023u << 20) | 122800u));

    /* 2. Multi-burst rhythm lock crossing the 1.024 s (1024-subframe) bb28 rollover */
    ar8030_rhythm_tracker rt;
    ar8030_rhythm_init(&rt, 0.0, 0.0, 0.0);
    const double true_T = 5633.96 * AR8030_S2_TICKS_PER_US;
    int64_t base_t = (int64_t)1000 * (int64_t)AR8030_BB28_TICKS_PER_SF + 50000;
    const int ks[] = { 0, 1, 2, 4, 7, 12, 18, 25 };
    for (size_t i = 0; i < sizeof(ks) / sizeof(ks[0]); i++) {
        int64_t t = base_t + (int64_t)llround(true_T * (double)ks[i]) + ((i & 1u) ? 24 : -18);
        assert(ar8030_rhythm_observe_bb28(&rt, ar8030_ticks_to_bb28(t)) == 1);
    }
    assert(rt.locked == 1 && rt.rms_us < 0.3);

    int64_t now_t = base_t + (int64_t)llround(true_T * 26.2);
    ar8030_ul_slot slot;
    assert(ar8030_rhythm_next_ul_bb28(&rt, ar8030_ticks_to_bb28(now_t), 20000u, &slot) == 0);
    assert(slot.cycle_k == 26 || slot.cycle_k == 27);
    assert(ar8030_bb28_diff_ticks(slot.ul_bb28, slot.pre_slot_bb28) == (int32_t)AR8030_S2_PRE_SLOT_ADVANCE);
    assert(ar8030_bb28_diff_ticks(slot.ul_bb28, slot.txdfe_bb28) == (int32_t)AR8030_S2_TXDFE_ADVANCE);
    int32_t dur_tk = ar8030_bb28_diff_ticks(slot.tx_off_bb28, slot.ul_bb28);
    assert(dur_tk > 200000 && dur_tk <= (int32_t)AR8030_S2_MAX_TX_BURST_TICKS);

    /* 3. Band-4 TX SPI & RFC slot builder safety clamps */
    assert(ar8030_s2_tx_gain_is_safe(0x00u) == 1);
    assert(ar8030_s2_tx_gain_is_safe(0x15u) == 1);
    assert(ar8030_s2_tx_gain_is_safe(0x16u) == 0);
    assert(ar8030_s2_tx_gain_is_safe(0x41u) == 0); /* PA-state-0 high-power table part MUST be rejected */
    assert(ar8030_s2_tx_gain_is_safe(0xedu) == 0); /* table maximum */
    assert(ar8030_s2_tx_gain_is_safe(0x80u) == 0); /* an RX gain code, not TX */

    uint16_t spi[32];
    assert(ar8030_s2_build_tx_on_spi(1u, 0x41u, 0x20u, spi, 32u) == 0u);
    size_t n_on = ar8030_s2_build_tx_on_spi(1u, 0x04u, 0x20u, spi, 32u);
    assert(n_on == 6u && spi[0] == 0x0780u && spi[1] == 0x7c00u && spi[2] == 0x1704u &&
           spi[3] == 0x160fu && spi[4] == 0x1007u && spi[5] == 0x166bu);
    n_on = ar8030_s2_build_tx_on_spi(3u, 0x04u, 0x20u, spi, 32u);
    assert(n_on == 10u && spi[6] == 0x3f04u && spi[7] == 0x3e0fu && spi[8] == 0x3807u && spi[9] == 0x3e6bu);
    for (size_t i = 0; i < n_on; i++) { /* RX chain registers are never written */
        uint8_t r = (uint8_t)(spi[i] >> 8);
        assert(r != 0x20u && r != 0x21u && r != 0x25u && r != 0x28u && r != 0x29u && r != 0x2du);
    }

    size_t n_rx = ar8030_s2_build_tx_off_spi(spi, 32u);
    assert(n_rx == 6u && spi[0] == 0x0780u && spi[1] == 0x7c00u && spi[2] == 0x1000u &&
           spi[3] == 0x160fu && spi[4] == 0x3800u && spi[5] == 0x3e0fu);

    ar8030_s2_rfc_tx_prog prog;
    assert(ar8030_s2_build_rfc_tx_prog(0u, 1u, 0x16u, 0x20u, 205824u, &prog) < 0); /* bad gain */
    assert(ar8030_s2_build_rfc_tx_prog(0u, 1u, 0x00u, 0x20u, AR8030_S2_MAX_TX_BURST_TICKS + 1u, &prog) < 0); /* >2ms */
    assert(ar8030_s2_build_rfc_tx_prog(0u, 1u, 0x00u, 0x20u, 205824u, &prog) == 0);
    /* 205824 ticks = 3 * 65535 + 9219 -> default omits AFE GPIO (4 leading waits + 3 split 0xffff waits + 12 fixed = 19 words) */
    assert(prog.spi_count == 12u && prog.desc_count == 19u);
    assert(prog.desc_words[0] == 0x383c0028u && prog.desc_words[1] == 0x00000027u);
    assert(AR8030_S2_RFC_WAIT_IDX == 2u && AR8030_S2_RFC_WAIT_WORDS == 4u); /* L1C contract */
    assert(prog.desc_words[2] == 1u && prog.desc_words[3] == 1u &&
           prog.desc_words[4] == 1u && prog.desc_words[5] == 1u); /* default minimum pre-slot wait */
    assert((prog.desc_words[6] & 0xf8000000u) == 0x90000000u);    /* TX-on SPI0 cmd */
    assert(prog.desc_words[7] == 0x38900001u);                    /* TXDFE2 direction gate TX (5.8 GHz lane 2) */
    assert(prog.desc_words[8] == 0x30110a8cu);                    /* TXDFE2 START strobe */
    assert(prog.desc_words[9] == 0x0000ffffu && prog.desc_words[10] == 0x0000ffffu &&
           prog.desc_words[11] == 0x0000ffffu);                   /* 16-bit pure waits */
    assert(prog.desc_words[12] == (0x38900000u | 9219u));         /* remainder on the lane-2 TX gate */
    assert(prog.desc_words[13] == 0x301001eau);                   /* TXDFE2 STOP strobe */
    assert((prog.desc_words[14] & 0xf8000000u) == 0x90000000u);   /* unconditional TX-off SPI0 cmd */

    /* Opt-in internal AFE lane strobes target 0x3e/0x3f for TXDFE2/3 (omitted by default) */
    {
        ar8030_s2_rfc_tx_fe_opts gfe;
        memset(&gfe, 0, sizeof gfe);
        gfe.afe_gpio_en = 1u;
        ar8030_s2_rfc_tx_prog gp;
        assert(ar8030_s2_build_rfc_tx_prog_ex(0u, 1u, 0x00u, 0x20u, 205824u, &gfe, &gp) == 0);
        assert(gp.desc_count == 22u);
        assert(gp.desc_words[7] == 0x238d0001u);                  /* pin 0x3e = 1 */
        assert(gp.desc_words[15] == 0x238c0001u);                 /* pin 0x3e = 0 */
        assert(gp.desc_words[16] == 0x238e0001u);                 /* pin 0x3f = 0 */
    }

    /* Extended front-end opts: MIPI RFFE FEM switch + Bank-1 FEM + optional RFIC bank-0 TX strobe */
    {
        ar8030_s2_rfc_tx_fe_opts fe;
        memset(&fe, 0, sizeof fe);
        fe.tx_strobe_reg[0] = 0x26u;
        fe.rffe_en = 1u;
        fe.rffe_port = 1u;
        fe.rffe_usid = 0xau;
        fe.rffe_tx_mode = 0x03u;
        fe.rffe_rx_mode = 0x01u;
        fe.fem_bank1_en = 1u;
        fe.fem_bank1_tx = 0x57u;
        fe.fem_bank1_rx = 0x4bu;
        ar8030_s2_rfc_tx_prog pfe;
        assert(ar8030_s2_build_rfc_tx_prog_ex(0u, 1u, 0x00u, 0x20u, 204800u, &fe, &pfe) == 0);
        assert(pfe.spi_count == 20u); /* 6 TX-on SPI + 6 TX-off SPI + 8 RFFE FIFO words (strobe ignored) */
        assert(pfe.desc_count <= AR8030_S2_RFC_MAX_DESC_WORDS);
        assert(pfe.desc_words[7] == ar8030_s2_rfc_rffe_cmd(1u, 2u, 12u));
        assert(pfe.desc_words[8] == 0x29570001u);
        assert(pfe.spi_words[12] == 0x01a00001u && pfe.spi_words[13] == 0x03u);
        assert(pfe.spi_words[14] == 0x01a0001cu && pfe.spi_words[15] == 0x07u);
        assert(pfe.spi_words[16] == 0x01a00001u && pfe.spi_words[17] == 0x01u);
        assert(pfe.spi_words[18] == 0x01a0001cu && pfe.spi_words[19] == 0x07u);
    }

    /* Leading wait split / patch */
    uint32_t ww[AR8030_S2_RFC_WAIT_WORDS];
    assert(ar8030_s2_rfc_split_wait(3u, ww) < 0);
    assert(ar8030_s2_rfc_split_wait(AR8030_S2_RFC_WAIT_MAX + 1u, ww) < 0);
    assert(ar8030_s2_rfc_split_wait(4u, ww) == 0 &&
           ww[0] == 1u && ww[1] == 1u && ww[2] == 1u && ww[3] == 1u);
    assert(ar8030_s2_rfc_split_wait(100000u, ww) == 0 &&
           ww[0] == 0xffffu && ww[1] == 100000u - 0xffffu - 2u && ww[2] == 1u && ww[3] == 1u);
    assert(ar8030_s2_rfc_split_wait(AR8030_S2_RFC_WAIT_MAX, ww) == 0 &&
           ww[0] == 0xffffu && ww[1] == 0xffffu && ww[2] == 0xffffu && ww[3] == 0xffffu);
    assert(ar8030_s2_rfc_set_wait(&prog, 50000u) == 0);
    assert(prog.desc_words[2] + prog.desc_words[3] + prog.desc_words[4] + prog.desc_words[5] == 50000u &&
           prog.desc_words[2] >= 1u && prog.desc_words[3] >= 1u &&
           prog.desc_words[4] >= 1u && prog.desc_words[5] >= 1u);

    /* fpvDROID reply window: 25,600 samples + d1 flush + 1-symbol (8,192-tick) drain tail <= 2.0 ms */
    assert(ar8030_s2_txdfe_burst_ticks(0u) == 0u);
    assert(ar8030_s2_txdfe_burst_ticks(AR8030_S2_TXDFE_MAX_SAMPLES + 1u) == 0u);
    assert(ar8030_s2_txdfe_burst_ticks(1024u) == 3u * 8192u);
    assert(ar8030_s2_txdfe_burst_ticks(20864u) == 23u * 8192u);
    uint32_t max_bt = ar8030_s2_txdfe_burst_ticks(AR8030_S2_TXDFE_MAX_SAMPLES);
    assert(max_bt == 27u * 8192u && max_bt <= AR8030_S2_MAX_TX_BURST_TICKS);
    assert(ar8030_s2_build_rfc_tx_prog(0u, 1u, 0x00u, 0x20u, max_bt, &prog) == 0);
    assert(prog.desc_count <= AR8030_S2_RFC_MAX_DESC_WORDS);
    assert(ar8030_s2_build_rfc_tx_prog(0u, 1u, 0x00u, 0x20u, AR8030_S2_MAX_TX_BURST_TICKS, &prog) == 0);
    assert(prog.desc_count <= AR8030_S2_RFC_MAX_DESC_WORDS);

    /* Timing model: on_air = sf_start(splice) + latency + wait + PRE_SLOT_ADVANCE, exact for all ticks */
    {
        const int32_t lats[3] = { 0, 4000, -9000 };
        const uint32_t sfs[4] = { 0u, 1u, 517u, 1023u };
        const uint32_t ticks[6] = { 0u, 1u, 5281u, 61440u, 122000u, 122879u };
        for (int li = 0; li < 3; li++)
            for (int si = 0; si < 4; si++)
                for (int ti = 0; ti < 6; ti++) {
                    uint32_t ul = (sfs[si] << 20) | ticks[ti];
                    ar8030_s2_rfc_timing tm;
                    assert(ar8030_s2_rfc_timing_for_ul(ul, lats[li], &tm) == 0);
                    assert(tm.target_sf == (0x80000000u | tm.splice_sf) && tm.splice_sf < 1024u);
                    assert(tm.wait_ticks >= AR8030_S2_RFC_WAIT_MIN &&
                           tm.wait_ticks < AR8030_S2_RFC_WAIT_MIN + AR8030_BB28_TICKS_PER_SF);
                    int64_t got = (int64_t)tm.splice_sf * AR8030_BB28_TICKS_PER_SF + lats[li] +
                                  tm.wait_ticks + AR8030_S2_PRE_SLOT_ADVANCE;
                    int64_t want = ar8030_bb28_to_ticks(ul);
                    int64_t d = (got - want) % (int64_t)AR8030_BB28_PERIOD_TICKS;
                    if (d < 0) d += AR8030_BB28_PERIOD_TICKS;
                    assert(d == 0);
                    assert(ar8030_bb28_diff_ticks(ul, tm.pre_slot_bb28) == (int32_t)AR8030_S2_PRE_SLOT_ADVANCE);
                    /* firing in the planned subframe reproduces the wait */
                    uint32_t w2 = 0u;
                    assert(ar8030_s2_rfc_wait_in_sf(ul, tm.splice_sf, lats[li], &w2) == 0 && w2 == tm.wait_ticks);
                    /* one subframe late: still reachable only if the wait had > 1 sf of slack */
                    int late = ar8030_s2_rfc_wait_in_sf(ul, (tm.splice_sf + 1u) & 1023u, lats[li], &w2);
                    if (tm.wait_ticks >= AR8030_BB28_TICKS_PER_SF + AR8030_S2_RFC_WAIT_MIN)
                        assert(late == 0 && w2 == tm.wait_ticks - AR8030_BB28_TICKS_PER_SF);
                    else
                        assert(late < 0);
                    /* one subframe early: wait grows by one subframe (if it still fits two words) */
                    int early = ar8030_s2_rfc_wait_in_sf(ul, (tm.splice_sf + 1023u) & 1023u, lats[li], &w2);
                    if (tm.wait_ticks + AR8030_BB28_TICKS_PER_SF <= AR8030_S2_RFC_WAIT_MAX)
                        assert(early == 0 && w2 == tm.wait_ticks + AR8030_BB28_TICKS_PER_SF);
                    else
                        assert(early < 0);
                }
        ar8030_s2_rfc_timing tm;
        assert(ar8030_s2_rfc_timing_for_ul((5u << 20) | 122880u, 0, &tm) < 0); /* invalid tick */
    }

    /* Verify 144 B TXDFE2 SHARERAM DMA descriptor builder & bounds checks */
    uint32_t tx_desc[AR8030_S2_TXDFE_DESC_WORDS];
    assert(ar8030_s2_build_txdfe_desc(0x732e0000u, 1024u, 0x5au, tx_desc) < 0); /* outside 0x73100000..0x731fffff DMA bank */
    assert(ar8030_s2_build_txdfe_desc(0x730fff00u, 1024u, 0x5au, tx_desc) < 0); /* below 0x73100000 */
    assert(ar8030_s2_build_txdfe_desc(0x73100004u, 1024u, 0x5au, tx_desc) < 0); /* unaligned qword */
    assert(ar8030_s2_build_txdfe_desc(0x73100000u, 25601u, 0x5au, tx_desc) < 0);/* > 25*1024 samples */
    assert(ar8030_s2_build_txdfe_desc(0x7311e000u, 25600u, 0x5au, tx_desc) == 0);/* full fpvDROID reply */
    assert(tx_desc[12] == 0x20000000u);
    assert(ar8030_s2_txdfe_rate(tx_desc, 11.2e6) == 0 && tx_desc[12] == 0x17375883u);
    assert(ar8030_s2_txdfe_rate(tx_desc, 5.6e6) == 0 && tx_desc[12] == 0x0b9bac42u);
    assert(ar8030_s2_txdfe_rate(tx_desc, 3.84e6) == -1 && ar8030_s2_txdfe_rate(tx_desc, 15.5e6) == -1);
    assert(ar8030_s2_txdfe_rate(tx_desc, 247.0e6 / 16.0) == 0 && tx_desc[12] == 0x20000000u);
    assert(ar8030_s2_txdfe_burst_ticks_at(18432u, 11.2e6) == 221653u);
    assert(((tx_desc[1] >> 14) & 0x3ffu) == 25u && (tx_desc[35] & 0x3ffffu) == 25600u);
    assert(ar8030_s2_build_txdfe_desc(0x73100000u, 0u, 0x5au, tx_desc) < 0);    /* zero samples */
    assert(ar8030_s2_build_txdfe_desc(0x7311e000u, 20889u, 0x5au, tx_desc) == 0);
    assert(tx_desc[0] == ((1u << 31) | (1u << 30)));
    assert(((tx_desc[1] >> 28) & 0xfu) == 6u && ((tx_desc[1] >> 24) & 0xfu) == 4u);
    assert(((tx_desc[1] >> 14) & 0x3ffu) == 21u);              /* ceil(20889/1024) = 21 syms */
    assert(((tx_desc[16] >> 16) & 0xffu) == 0x0fu && (tx_desc[16] & 0x1ffu) == 0x80u);
    assert(tx_desc[2] == 0u && tx_desc[4] == 0u);              /* seg1/seg2 disabled */
    assert((tx_desc[7] & ((1u << 24) | (1u << 23))) == ((1u << 24) | (1u << 23))); /* burst_start=1, burst_end=1 */
    assert(((tx_desc[11] >> 12) & 0xfffu) == 0x16u);            /* end-of-burst tail=0x16 */
    assert(tx_desc[12] == 0x20000000u);                         /* Q29 resampler ratio 1.0 */
    assert((tx_desc[28] & (1u << 28)) == 0u);                   /* report_en=0 so 8-slot status ring never overflows */
    assert(tx_desc[33] == ((0x7311e000u - 0x73100000u) >> 3));
    assert(tx_desc[35] == ((0x5au << 24) | (21u * 1024u)));

    printf("ar8030_dsp_rx_test: bb28 rollover lock (rms=%.3f us, ul=%u:%u) + RFC/TXDFE safety clamps OK\n",
           rt.rms_us, slot.ul_bb28 >> 20, slot.ul_bb28 & 0xfffffu);
}

typedef struct {
    int bursts;
    int last_locked;
} fiq_test_cb_ctx;

static void fiq_test_on_burst(const fpvos_rx_burst_info *info, void *ctx) {
    fiq_test_cb_ctx *c = (fiq_test_cb_ctx *)ctx;
    c->bursts++;
    if (info->rhythm_locked) c->last_locked = 1;
}

static void test_fpvos_rx_fiq_stream(void) {
    /* Synthesize a single 5 MHz downlink OFDM burst (24 data symbols with universal pilots in L1 frame
     * tone_shift=-1 + QPSK data) at 5.6 MS/s -> upsample 96/35 -> 15.36 MS/s -> shift by -480,062.5 Hz. */
    uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t   signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    ar8030_gen_pilots_5m(pilots, signs, NULL);

    const size_t n_td56 = AR8030_DL_DATA_SYMBOLS * AR8030_SYM_5M;
    ar8030_cf *td56 = calloc(n_td56, sizeof(ar8030_cf));
    assert(td56 != NULL);

    uint32_t prng = 0x12345678u;
    for (int ds = 0; ds < (int)AR8030_DL_DATA_SYMBOLS; ds++) {
        ar8030_cf freq[AR8030_FFT_5M];
        memset(freq, 0, sizeof freq);
        /* Fill all 432 active subcarriers with uncorrelated QPSK data */
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            int t = ar8030_tone_5m(i);
            int bin = (t + 512) & 511;
            prng ^= prng << 13;
            prng ^= prng >> 17;
            prng ^= prng << 5;
            freq[bin].re = (prng & 1u) ? 0.7071f : -0.7071f;
            freq[bin].im = (prng & 2u) ? 0.7071f : -0.7071f;
        }
        /* Stamp universal pilot PRBS at tone_shift = -1 (L1 frame) */
        for (int p = 0; p < AR8030_WIDE_PILOTS; p++) {
            int t = ar8030_tone_5m((int)pilots[ds * AR8030_WIDE_PILOTS + p]) - 1;
            if (t == 0 || t < -216 || t > 216) continue;
            int bin = (t + 512) & 511;
            freq[bin].re = (float)signs[ds * AR8030_WIDE_PILOTS + p] * 1.4f;
            freq[bin].im = 0.0f;
        }
        ar8030_ifft(freq, (int)AR8030_FFT_5M);
        ar8030_cf *dst = td56 + (size_t)ds * AR8030_SYM_5M;
        memcpy(dst, freq + (AR8030_FFT_5M - AR8030_CP_5M), AR8030_CP_5M * sizeof(ar8030_cf));
        memcpy(dst + AR8030_CP_5M, freq, AR8030_FFT_5M * sizeof(ar8030_cf));
    }

    ar8030_resampler up96;
    assert(ar8030_resampler_init(&up96, 96, 35, 16) == 0);
    const size_t burst15_cap = 40000u;
    ar8030_ci16 *burst15 = calloc(burst15_cap, sizeof(ar8030_ci16));
    assert(burst15 != NULL);
    /* Find peak to scale cleanly to ~8000 LSB */
    float pk = 1e-6f;
    for (size_t i = 0; i < n_td56; i++) {
        float ar = fabsf(td56[i].re), ai = fabsf(td56[i].im);
        if (ar > pk) pk = ar;
        if (ai > pk) pk = ai;
    }
    size_t n15 = ar8030_resample_cf_to_ci16(&up96, td56, n_td56, burst15, burst15_cap, 8000.0f / pk);
    ar8030_resampler_free(&up96);
    free(td56);
    assert(n15 > 35000u && n15 < 37000u);
    /* Shift burst by -480,062.5 Hz so RX NCO (+480,062.5 Hz) brings it cleanly to DC */
    ar8030_nco_shift_ci16(burst15, n15, -480062.5, 15.36e6);

    /* Place 6 bursts spaced by exact T_cycle = 5633.95 us across 40 consecutive 1.000 ms FIQ1 slots,
     * crossing Sparrow2's 1024-subframe bb28 rollover (sf = 1020..1023 -> 0..35). */
    const size_t n_slots = 40u;
    const size_t sps = S2_FIQ_PAYLOAD_BYTES / 4u; /* 15,360 samples/ms */
    const size_t total_smp = n_slots * sps;
    ar8030_ci16 *stream = calloc(total_smp, sizeof(ar8030_ci16));
    assert(stream != NULL);
    for (size_t i = 0; i < total_smp; i++) {
        stream[i].i = (int16_t)lround(rand_uniform() * 14.0);
        stream[i].q = (int16_t)lround(rand_uniform() * 14.0);
    }
    const double t_cycle_smp = 5633.95 * 15.36;
    const double start_smp = 22000.0; /* ~1.43 ms into stream (crosses slot 1->2->3->4) */
    for (int k = 0; k < 6; k++) {
        size_t pos = (size_t)llround(start_smp + (double)k * t_cycle_smp);
        assert(pos + n15 < total_smp - 4000u);
        for (size_t j = 0; j < n15; j++) {
            int32_t ii = (int32_t)stream[pos + j].i + (int32_t)burst15[j].i;
            int32_t qq = (int32_t)stream[pos + j].q + (int32_t)burst15[j].q;
            stream[pos + j].i = (int16_t)(ii > 32767 ? 32767 : (ii < -32768 ? -32768 : ii));
            stream[pos + j].q = (int16_t)(qq > 32767 ? 32767 : (qq < -32768 ? -32768 : qq));
        }
    }
    free(burst15);

    fiq_test_cb_ctx cb_ctx = { 0, 0 };
    fpvos_rx_config cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_burst = fiq_test_on_burst;
    cfg.cb_ctx   = &cb_ctx;
    fpvos_rx *rx = fpvos_rx_create(&cfg);
    assert(rx != NULL);

    uint8_t *slot = malloc(S2_FIQ_SLOT_BYTES);
    assert(slot != NULL);
    int64_t bb_base = (int64_t)1020 * (int64_t)AR8030_BB28_TICKS_PER_SF + 12345;
    for (size_t s = 0; s < n_slots; s++) {
        uint32_t bb28 = ar8030_ticks_to_bb28(bb_base + (int64_t)(s + 1u) * (int64_t)AR8030_BB28_TICKS_PER_SF);
        fpvos_rx_pack_slot(slot, (uint32_t)(s + 1u), bb28, 0u, stream + s * sps);
        assert(fpvos_rx_push_slot(rx, slot) == 0);
    }
    fpvos_rx_flush(rx);

    fpvos_rx_stats st;
    fpvos_rx_get_stats(rx, &st);
    assert(st.slots_ok == n_slots && st.slots_bad == 0u && st.slots_dropped == 0u);
    assert(st.bb_dt_count == n_slots - 1u);
    assert(fabs(st.bb_dt_sum_us / (double)st.bb_dt_count - 1000.0) < 0.01);
    assert(st.bursts_detected == 6u && st.bursts_locked == 6u);
    assert(cb_ctx.bursts == 6 && cb_ctx.last_locked == 1);
    assert(st.rhythm_locked == 1);
    assert(fabs(st.cycle_us - 5633.95) < 0.35);
    assert(st.rms_us < 1.0);

    /* Verify drop accounting, stale-bank detection, and corrupt slot rejection */
    uint32_t bb_drop = ar8030_ticks_to_bb28(bb_base + (int64_t)(n_slots + 3u) * (int64_t)AR8030_BB28_TICKS_PER_SF);
    fpvos_rx_pack_slot(slot, (uint32_t)(n_slots + 3u), bb_drop, 0u, stream);
    assert(fpvos_rx_push_slot(rx, slot) == 0);
    /* Re-push identical payload with next seq: must NOT increment slots_fresh */
    uint32_t bb_stale = ar8030_ticks_to_bb28(bb_base + (int64_t)(n_slots + 4u) * (int64_t)AR8030_BB28_TICKS_PER_SF);
    fpvos_rx_pack_slot(slot, (uint32_t)(n_slots + 4u), bb_stale, 0u, stream);
    assert(fpvos_rx_push_slot(rx, slot) == 0);
    slot[4] ^= 0xffu; /* corrupt FIQ1 magic */
    assert(fpvos_rx_push_slot(rx, slot) < 0);
    fpvos_rx_get_stats(rx, &st);
    assert(st.slots_dropped == 2u && st.slots_bad == 1u);
    assert(st.slots_fresh == n_slots + 1u); /* 40 unique + 1 fresh + 1 stale */

    printf("ar8030_dsp_rx_test: FIQ1 40-slot stream -> 6/6 bursts locked (T=%.4f us rms=%.3f us, fresh/drop/bad checks OK)\n",
           st.cycle_us, st.rms_us);

    free(slot);
    free(stream);
    fpvos_rx_destroy(rx);
}

/* The 122.88 MHz baseband timer wraps every 1.024 s, which is not a whole number of TDD cycles: one
 * miscounted wrap moves the predicted reply by 1381 us, into the air unit's own burst. */
static void test_unwrap_after_pause(void) {
    const int64_t P = (int64_t)AR8030_BB28_PERIOD_TICKS;
    const double cyc = 5633.96 * 122.88;
    const int64_t last = 3 * P + 1234567; /* last burst seen */
    for (int ms = 0; ms <= 5000; ms += 50) {
        int64_t t = last + (int64_t)ms * 122880;
        for (int err_ms = -400; err_ms <= 400; err_ms += 100) { /* host clock vs slot arrival */
            int64_t got = ar8030_unwrap_lin((uint32_t)(t % P), last, (int64_t)(ms + err_ms) * 122880);
            assert(got == t);
        }
        /* without the elapsed time, pauses over 0.5 s miscount by whole wraps */
        int64_t blind = ar8030_unwrap_lin((uint32_t)(t % P), last, 0);
        assert((blind - t) % P == 0);
        if (ms > 520) assert(blind != t);
    }
    double slip = fmod((double)P, cyc) - cyc;
    assert(fabs(slip / 122.88 + 1380.7) < 1.0);
}

/* The rate comes from the marks in the header's soft values, also with some of them wrong */
static void test_slot_words_rate(void) {
    static const uint8_t neg[FPVOS_MARKS] = { 0, 25, 10, 19, 12, 21, 6, 15, 9, 26, 5, 22 }; /* bit i: negative at rate i + 1 */
    static uint32_t tab[FPVOS_TAB_WORDS];
    static uint8_t out[FPVOS_WORDS_END];
    static ar8030_soft_state st;
    for (int m = 0; m < FPVOS_MARKS; m++) tab[FPVOS_TAB_MARKS + m] = (uint32_t)(4 * (71 * m + 5)) | (uint32_t)neg[m] << 16;
    for (int rate = 1; rate <= FPVOS_WORDS_WIDE; rate++) {
        for (int wrong = -1; wrong < FPVOS_MARKS; wrong++) {
            for (int m = 0; m < FPVOS_MARKS; m++) {
                const int at = (int)(tab[FPVOS_TAB_MARKS + m] & 0xffffu) / 4;
                st.said[1 + at / AR8030_TONES_5M][at % AR8030_TONES_5M].i = (neg[m] >> (rate - 1) & 1) != (m == wrong) ? -900 : 900;
            }
            st.rate = 0;
            for (int k = 0; k < 2; k++) ar8030_slot_words(&st, tab, NULL, k, out);
            assert(st.rate == 0); /* symbol 2 is still to come */
            ar8030_slot_words(&st, tab, NULL, 2, out);
            assert(st.rate == rate);
            ar8030_slot_words(&st, tab, NULL, 0, out);
            assert(st.rate == 0); /* a new burst */
        }
    }
}

int main(void) {
    test_unwrap_after_pause();
    test_4ant_15m36_rx_chain();
    test_uplink_ifft_synthesis();
    test_slot_resampler();
    test_bins_schedule();
    test_slot_bins();
    test_track();
    test_seek(-1.45, 0.1, 0);
    test_seek(-1.3, 1.0, 0);  /* SNR 0 dB */
    test_seek(-1.0, 1.26, 0); /* -2 dB */
    test_seek(-2.4, 0.3, 0);
    test_seek(-0.2, 0.3, 0);
    for (int k = 0; k < 4; k++) test_seek(-1.45, 0.1, 1);
    test_slot_soft(500.0, 3, 0); /* symbol 0 peaks at 990 */
    test_slot_soft(60.0, 6, 0);
    test_slot_soft(9000.0, -2, 0);
    test_slot_soft(500.0, 3, 1);
    for (int k = 0; k < 8; k++) test_soft_words(k < 6 ? 1 << k / 2 : 6, k & 1);
    test_slot_words_base(0, 0.1);
    test_slot_words_base(0, 0.75);   /* SNR -0.5 dB */
    test_slot_words_base(-1, 0.1);
    test_slot_words_base(-1, 1.05);  /* -3.4 dB */
    test_slot_words_base(3, 0.03);
    test_slot_words_base(3, 1.0);
    test_slot_words_rate();
    test_nco_and_2m5_resampler();
    test_universal_pilots_and_pilot_mrc();
    test_demod_wide_qpsk_and_16qam();
    test_rhythm_tracker_and_burst_onset();
    test_uplink_synth_and_dev_roundtrip();
    test_bb28_and_rfc_tx_builders();
    test_fpvos_rx_fiq_stream();
    printf("ar8030_dsp_rx_test: all tests passed\n");
    return 0;
}
