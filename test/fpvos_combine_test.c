/* Combining two (16-bit) or four (4x8-bit) antennas (include/fpvos_combine.h) on made-up bursts:
 * how much of the signal over noise that is there comes out, judged as the receiver does it,
 * with one channel for a whole burst. */
#include "fpvos_combine.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define IN 11200
static uint64_t g_rnd = 1;
static double uni(void) {
    g_rnd ^= g_rnd << 13, g_rnd ^= g_rnd >> 7, g_rnd ^= g_rnd << 17;
    return (double)(g_rnd >> 11) / 9007199254740992.0;
}
static double gauss(void) { return sqrt(-2.0 * log(uni() + 1e-300)) * cos(6.283185307179586 * uni()); }

typedef struct {
    uint32_t n;        /* 2 (16-bit) or 4 (4x8-bit packed) */
    double   snr;      /* of an average antenna, dB, in the signal's band */
    double   noise;    /* counts a part (12-bit scale; 8-bit mode quantizes by floor(x / 16)) */
    double   doppler;  /* Hz */
    double   level[4]; /* dB: antennas are not alike */
    double   nf[4];    /* dB: nor is their noise */
    double   dc;       /* counts (12-bit scale) */
    double   wander;   /* counts more, others in every block */
    int      known;    /* where the bursts are */
    int      muted;    /* our reply, after which the receivers read next to nothing for a while */
    double   gain;     /* dB more of odd antennas, noise and all, from the middle on */
    uint32_t clip_mask;/* antennas to overdrive into hard clipping (ignored in clean ideal baseline) */
} scene;

typedef struct {
    double   best, avg1, ideal, got;
    int      bursts;
    uint32_t worst_size, last_excl;
} result;

static int clamp_round(double v, int least, int most) {
    v = floor(v + 0.5);
    return v < least ? least : v > most ? most : (int)v;
}

static int clamp_floor(double v, int least, int most) {
    v = floor(v);
    return v < least ? least : v > most ? most : (int)v;
}

static result run(const scene *sc, int blocks) {
    enum { NT = 31, PATHS = 12 };
    static double sig[IN][2];
    static int16_t ring2[IN][4];
    static int8_t  ring4[IN][8];
    double tap[NT], tail[NT][2] = { { 0 } };
    for (int i = 0; i < NT; i++) { /* 5 MHz of 11.2 */
        const double t = i - NT / 2, x = 3.14159265358979 * t * 5.0 / 11.2;
        tap[i] = (t == 0 ? 1.0 : sin(x) / x) * 5.0 / 11.2 * (0.54 + 0.46 * cos(6.283185307 * t / NT));
    }
    const uint32_t n = sc->n;
    double fd[4][PATHS], ph[4][PATHS], amp[4], ns[4], power = 0;
    for (int i = 0; i < NT; i++) power += tap[i] * tap[i];
    for (uint32_t a = 0; a < 4; a++) {
        ns[a] = sc->noise * pow(10, sc->nf[a] / 20);
        /* the noise in the signal's band is less than half of all of it */
        amp[a] = pow(10, (sc->snr + sc->level[a]) / 20) * sc->noise * sqrt(5.0 / 11.2) / sqrt(power);
        for (int p = 0; p < PATHS; p++) fd[a][p] = cos(6.283185307 * uni()), ph[a][p] = uni();
    }
    fpvos_comb c;
    fpvos_comb_init_n(&c, n, 1u);
    /* per burst: the sums for a fit with one channel, of each antenna, of the best sum there could be, of ours */
    double xy[6][2] = { { 0 } }, yy[6] = { 0 }, xx = 0, mean[2] = { 0 }, count = 0;
    result res = { 0, 0, 0, 0, 0, 0, 0 };
    const double cycle = 5.634 * IN, len = 27 * 544 * 2;
    double due = 9000;
    for (int b = 0; b < blocks; b++) {
        const double t0 = (double)b * IN;
        static double hs[IN / 64][4][2], bb[IN][5][2];
        double dc[4][2];
        for (uint32_t a = 0; a < n; a++) {
            for (int i = 0; i < 2; i++)
                dc[a][i] = (i ? -sc->dc : sc->dc * (1.0 + a)) + sc->wander * (2.0 * (sc->wander != 0 ? uni() : 0.0) - 1.0);
        }
        for (int k = 0; k < IN / 64; k++) for (uint32_t a = 0; a < 4; a++) {
            hs[k][a][0] = hs[k][a][1] = 0;
            for (int p = 0; p < PATHS; p++) {
                const double f = 6.283185307 * (ph[a][p] + fd[a][p] * sc->doppler * (t0 + 64 * k) / 11.2e6);
                hs[k][a][0] += cos(f) / sqrt(PATHS), hs[k][a][1] += sin(f) / sqrt(PATHS);
            }
        }
        for (int k = 0; k < IN; k++) {
            memmove(tail, tail[1], sizeof tail - sizeof tail[0]);
            const int on = t0 + k >= due && t0 + k < due + len;
            tail[NT - 1][0] = on ? gauss() : 0, tail[NT - 1][1] = on ? gauss() : 0;
            sig[k][0] = sig[k][1] = 0;
            for (int i = 0; i < NT; i++) sig[k][0] += tap[i] * tail[i][0], sig[k][1] += tap[i] * tail[i][1];
            double sum[2] = { 0, 0 };
            for (uint32_t a = 0; a < n; a++) {
                const double *h = hs[k / 64][a], g = amp[a];
                const double nr = ns[a] * gauss(), ni = ns[a] * gauss();
                const double re = g * (h[0] * sig[k][0] - h[1] * sig[k][1]) + nr, im = g * (h[0] * sig[k][1] + h[1] * sig[k][0]) + ni;
                if (!(sc->clip_mask >> a & 1u)) {
                    const double w = g / (ns[a] * ns[a]);
                    sum[0] += w * (h[0] * re + h[1] * im), sum[1] += w * (h[0] * im - h[1] * re);
                }
                bb[k][a][0] = re, bb[k][a][1] = im;
                const double since = fmod(t0 + k - due + 10 * cycle - len, cycle);
                const double more = (a & 1u) && b >= blocks / 2 ? pow(10, sc->gain / 20) : 1.0;
                const double open = sc->muted && since > 5000 && since < 20000 ? 0.0 : more;
                if (n == 2u) {
                    ring2[k][2 * a]     = (int16_t)clamp_round((re + dc[a][0]) * open + 0.3 * gauss(), -2048, 2047);
                    ring2[k][2 * a + 1] = (int16_t)clamp_round((im + dc[a][1]) * open + 0.3 * gauss(), -2048, 2047);
                } else {
                    /* Hardware RXDFE 4x8-bit: int8_t = floor(int12 / 16) (models -0.5 LSB truncation bias too!) */
                    ring4[k][2 * a]     = (int8_t)clamp_floor(((re + dc[a][0]) * open + 0.3 * gauss()) / 16.0, -128, 127);
                    ring4[k][2 * a + 1] = (int8_t)clamp_floor(((im + dc[a][1]) * open + 0.3 * gauss()) / 16.0, -128, 127);
                }
            }
            bb[k][4][0] = sum[0], bb[k][4][1] = sum[1];
        }
        fpvos_comb_cov r[4];
        int32_t w[4][FPVOS_COMB_MAX][2], less[4][2];
        int32_t raw2[4][FPVOS_COMB_RAW_WORDS], raw4[4][FPVOS_COMB_RAW4_WORDS];
        uint32_t deaf = 0u;
        for (uint32_t k = 0u; k < 4u; k++) {
            if (n == 2u) {
                fpvos_comb_measure((const int16_t (*)[4])ring2 + k * FPVOS_COMB_IN, raw2[k]);
                fpvos_comb_read(raw2[k], &r[k]);
            } else {
                fpvos_comb_measure4((const int8_t (*)[8])ring4 + k * FPVOS_COMB_IN, raw4[k]);
                fpvos_comb_read_n(raw4[k], 4u, &r[k]);
            }
            const double a = fmod(t0 + k * 2800 - due + 10 * cycle - len, cycle);
            if (sc->muted && a > 2200 && a < 20000) deaf |= 1u << k;
        }
        if (sc->gain != 0 && b == blocks / 2) fpvos_comb_forget(&c);
        int32_t from = 1, to = 0;
        if (sc->known) from = (int32_t)((due - t0) / 2), to = from + 27 * 544;
        if (sc->known && from >= 5600) from = to = 6000;
        fpvos_comb_block(&c, r, from, to, deaf, w);
        if (n == 2u) {
            fpvos_comb_offset_n(&raw2[0][0], FPVOS_COMB_RAW_WORDS, 2u, deaf, (const int32_t (*)[FPVOS_COMB_MAX][2])w, less);
        } else {
            fpvos_comb_offset_n(&raw4[0][0], FPVOS_COMB_RAW4_WORDS, 4u, deaf, (const int32_t (*)[FPVOS_COMB_MAX][2])w, less);
        }
        for (int k = 0; k < 4; k++) {
            const uint32_t size = (uint32_t)fpvos_comb_size_n((const int32_t (*)[2])w[k], n);
            if (size > res.worst_size) res.worst_size = size;
        }
        if (c.in_burst) res.last_excl = c.excl;
        for (int k = 0; k < IN; k++) {
            if (t0 + k < due || t0 + k >= due + len) continue;
            int16_t y[2];
            if (n == 2u) fpvos_comb_add(ring2[k], (const int32_t (*)[2])w[k / 2800], less[k / 2800], y);
            else         fpvos_comb_add4(ring4[k], (const int32_t (*)[2])w[k / 2800], less[k / 2800], y);
            const double sr = sig[k][0], si = sig[k][1];
            mean[0] += y[0], mean[1] += y[1], count++; /* the receiver takes DC off */
            xx += sr * sr + si * si;
            for (uint32_t a = 0; a < 6; a++) {
                const double vr = a < 5 ? bb[k][a][0] : y[0], vi = a < 5 ? bb[k][a][1] : y[1];
                if (a < 4 && a >= n) continue;
                xy[a][0] += vr * sr + vi * si, xy[a][1] += vi * sr - vr * si, yy[a] += vr * vr + vi * vi;
            }
        }
        if (t0 + IN >= due + len) {
            double snr[6], best = 0, avg1 = 0;
            int n_clean = 0;
            if (count > 0) yy[5] -= (mean[0] * mean[0] + mean[1] * mean[1]) / count;
            for (uint32_t a = 0; a < 6; a++) {
                const double s = xx > 0 ? (xy[a][0] * xy[a][0] + xy[a][1] * xy[a][1]) / xx : 0;
                snr[a] = yy[a] > s ? s / (yy[a] - s) * 11.2 / 5 : 0; /* in the band */
                if (a < n && !(sc->clip_mask >> a & 1u)) {
                    if (snr[a] > best) best = snr[a];
                    avg1 += 10 * log10(snr[a] + 1e-9);
                    n_clean++;
                }
            }
            if (b > 20) {
                res.best += 10 * log10(best + 1e-9);
                res.avg1 += n_clean ? avg1 / n_clean : 0;
                res.ideal += 10 * log10(snr[4] + 1e-9);
                res.got += 10 * log10(snr[5] + 1e-9);
                res.bursts++;
            }
            memset(xy, 0, sizeof xy), memset(yy, 0, sizeof yy), xx = mean[0] = mean[1] = count = 0;
            due += cycle;
        }
    }
    res.best /= res.bursts, res.avg1 /= res.bursts, res.ideal /= res.bursts, res.got /= res.bursts;
    return res;
}

static int g_bad, g_only = -1, g_case; /* an argument: only that case */
static result check(const char *name, scene sc, double lose, double win) {
    result tot = { 0, 0, 0, 0, 0, 0, 0 };
    if (g_only >= 0 && g_case++ != g_only) return tot;
    enum { RUNS = 6 };
    for (int i = 0; i < RUNS; i++) {
        g_rnd = 88172645463325252ull + 977ull * (uint64_t)i;
        const result r = run(&sc, 200);
        tot.best += r.best / RUNS, tot.avg1 += r.avg1 / RUNS, tot.ideal += r.ideal / RUNS, tot.got += r.got / RUNS;
        if (r.worst_size > tot.worst_size) tot.worst_size = r.worst_size;
        tot.last_excl = r.last_excl;
    }
    const int ok = tot.got >= tot.ideal - lose && tot.got >= tot.best + win && tot.worst_size < 32768u &&
                   (sc.clip_mask == 0u || (tot.last_excl & sc.clip_mask) == sc.clip_mask);
    printf("%-38s avg1 %5.1f best %5.1f ideal %5.1f ours %5.1f (gain %+4.1f, sz %u, excl 0x%x)%s\n",
           name, tot.avg1, tot.best, tot.ideal, tot.got, tot.got - tot.avg1, tot.worst_size, tot.last_excl,
           ok ? "" : "  BAD");
    g_bad |= !ok;
    return tot;
}

static void test_clip_hysteresis(void) {
    fpvos_comb_cov r;
    memset(&r, 0, sizeof r);
    for (uint32_t i = 0u; i < 4u; i++) r.p[i] = 10000;
    /* Clean -> no exclusions */
    uint32_t m = fpvos_comb_clip_mask(0u, &r, 4u, 1);
    assert(m == 0u);
    /* ANT0 hits CLIP_HI -> excluded */
    r.clip[0] = FPVOS_COMB_CLIP_HI;
    m = fpvos_comb_clip_mask(m, &r, 4u, 1);
    assert(m == 0x1u);
    /* Drops into hysteresis dead-band [CLIP_LO, CLIP_HI) -> stays excluded */
    r.clip[0] = (FPVOS_COMB_CLIP_LO + FPVOS_COMB_CLIP_HI) / 2u;
    m = fpvos_comb_clip_mask(m, &r, 4u, 1);
    assert(m == 0x1u);
    /* Partial edge quarter (readmit=0) with 0 clips -> stays excluded */
    r.clip[0] = 0u;
    m = fpvos_comb_clip_mask(m, &r, 4u, 0);
    assert(m == 0x1u);
    /* Full interior quarter (readmit=1) below CLIP_LO -> re-admitted */
    r.clip[0] = FPVOS_COMB_CLIP_LO - 1u;
    m = fpvos_comb_clip_mask(m, &r, 4u, 1);
    assert(m == 0u);
    /* All 4 clip -> safety guard keeps the least-clipped antenna (ANT2) */
    r.clip[0] = 500u; r.clip[1] = 400u; r.clip[2] = 200u; r.clip[3] = 600u;
    m = fpvos_comb_clip_mask(0u, &r, 4u, 1);
    assert(m == 0xbu); /* 0, 1, 3 excluded; 2 kept */
    /* Only ANT0 has signal (>= 1/1024 of max_p) and clips -> safety guard keeps ANT0 */
    r.p[0] = 640000; r.p[1] = 100; r.p[2] = 100; r.p[3] = 100;
    r.clip[0] = 300u; r.clip[1] = 0u; r.clip[2] = 0u; r.clip[3] = 0u;
    m = fpvos_comb_clip_mask(0u, &r, 4u, 1);
    assert(m == 0u);
    printf("clip hysteresis & safety guard: OK\n");
}

int main(int argc, char **argv) {
    if (argc > 1) g_only = atoi(argv[1]);
    test_clip_hysteresis();

    /* ---- 2-antenna 16-bit suite (regression) ---- */
    const scene two = { 2u, 5, 8, 40, { 0 }, { 0 }, 0, 0, 1, 1, 0, 0u };
    scene s;
    check("2-ant 5 dB", two, 1.0, 0.5);
    s = two, s.snr = 0; check("2-ant 0 dB", s, 1.2, 0.5);
    s = two, s.snr = 15; check("2-ant 15 dB", s, 1.0, 1.0);
    s = two, s.noise = 1.3; check("2-ant noise of 1.3 counts", s, 1.0, 0.5);
    s = two, s.noise = 60; check("2-ant noise of 60 counts", s, 1.0, 0.5);
    s = two, s.known = 0; check("2-ant bursts not known", s, 1.2, 0.3);
    s = two, s.doppler = 0; check("2-ant still", s, 1.0, 0.5);
    s = two, s.doppler = 400; check("2-ant 20 m/s", s, 6.5, 3.0);
    s = two, s.level[1] = -10; check("2-ant one 10 dB weaker", s, 1.0, 0.0);
    s = two, s.level[0] = -25; check("2-ant one next to dead", s, 1.0, -0.3);
    s = two, s.nf[0] = 12; check("2-ant one with 12 dB more noise", s, 1.0, 0.0);
    s = two, s.dc = 5; check("2-ant DC offset", s, 1.5, 0.3);
    s = two, s.noise = 1.3, s.wander = 18; check("2-ant DC offsets that wander", s, 1.0, 0.5);
    s.snr = 15, s.level[1] = -11; check("2-ant wander 15 dB, one -11 dB", s, 1.2, -0.2);
    s = two, s.gain = 8; check("2-ant one 8 dB more gain halfway", s, 1.0, 0.5);

    /* ---- 4-antenna 8-bit packed suite (target ~24-32 LSB RMS in 8-bit -> ~400 counts in 12-bit) ---- */
    const scene four = { 4u, 5, 80, 40, { 0 }, { 0 }, 0, 0, 1, 1, 0, 0u };
    const result r4_5 = check("4-ant 5 dB (8-bit)", four, 1.2, 2.0);
    if (g_only < 0 && r4_5.got - r4_5.avg1 < 5.2) {
        printf("4-ant 5 dB gain over 1-ant avg too low: %.2f dB (want >= 5.2 dB)\n", r4_5.got - r4_5.avg1);
        g_bad = 1;
    }
    /* A/B check vs 2-ant at identical noise/SNR: 4-ant must beat 2-ant by ~+2.5..3.0 dB */
    s = four, s.n = 2u;
    const result r2_5 = check("2-ant 5 dB (A/B baseline)", s, 1.0, 0.5);
    if (g_only < 0) {
        const double diff42 = r4_5.got - r2_5.got;
        printf("A/B 4-ant vs 2-ant gain: %+.2f dB (4-ant vs 1-ant avg: %+.2f dB)\n", diff42, r4_5.got - r4_5.avg1);
        if (diff42 < 2.3) {
            printf("4-ant vs 2-ant gain too low: %.2f dB (want >= 2.3 dB)\n", diff42);
            g_bad = 1;
        }
    }
    s = four, s.snr = 0; check("4-ant 0 dB (8-bit)", s, 1.4, 2.0);
    s = four, s.snr = 15, s.noise = 50; check("4-ant 15 dB (8-bit)", s, 1.2, 2.5);
    s = four, s.noise = 32; check("4-ant faint (noise 2 LSB 8-bit)", s, 1.5, 2.0);
    s = four, s.known = 0; check("4-ant bursts not known", s, 1.5, 1.8);
    s = four, s.doppler = 0; check("4-ant still", s, 1.2, 2.0);
    s = four, s.doppler = 400; check("4-ant 20 m/s", s, 7.5, 4.0);
    s = four, s.level[2] = -10, s.level[3] = -10; check("4-ant two 10 dB weaker", s, 1.2, 0.8);
    s = four, s.level[0] = -25, s.level[2] = -25; check("4-ant two next to dead", s, 1.2, 0.4);
    s = four, s.nf[0] = 12, s.nf[2] = 12; check("4-ant two with +12 dB noise", s, 1.2, 0.6);
    s = four, s.dc = 80; check("4-ant DC offset (5 LSB 8-bit)", s, 1.5, 2.0);
    s = four, s.noise = 40, s.wander = 120; check("4-ant wandering DC offsets", s, 1.5, 2.0);
    s = four, s.gain = 8, s.noise = 40; check("4-ant +8 dB gain step halfway", s, 1.3, 2.0);
    /* Near-field clipping exclusion tests: ANT0 (and ANT0+ANT2) heavily saturated into +/-127 rail
     * at 15 dB SNR (without exclusion, a hard-clipped antenna limits combined SNR to ~8-9 dB!) */
    s = four, s.snr = 15, s.noise = 50, s.level[0] = 28, s.clip_mask = 0x1u;
    check("4-ant ANT0 clipped (+28 dB)", s, 1.2, 1.0);
    s = four, s.snr = 15, s.noise = 50, s.level[0] = 28, s.level[2] = 28, s.clip_mask = 0x5u;
    check("4-ant ANT0+ANT2 clipped (+28 dB)", s, 1.2, 0.0);

    return g_bad;
}
