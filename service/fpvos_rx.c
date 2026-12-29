/*
 * fpvos_rx.c — Continuous 1 kHz FIQ1 streaming receiver & AR8030 burst decoder.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include "fpvos_rx.h"
#include "ar8030_fastmath.h"
#include "fpvos_order.h"
#include "open8030_dev.h"

#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#ifdef __linux__
#include <sys/resource.h>
#endif
#include <string.h>
#include <time.h>

#define FIQ_SAMPLES_PER_SLOT  (S2_FIQ_PAYLOAD_BYTES / 4u) /* 15,360 samples = 1.000 ms */
#define FIQ_SUBBLK_SAMPLES    1536u                       /* 100 us @ 15.36 MS/s */
#define FIQ_SUBBLKS_PER_SLOT  10u
#define FIQ_MAX_BURST_SAMPLES (122880u)                   /* 8.000 ms max window */
#define FIQ_PI                3.14159265358979323846

#define AR8030_PORT_VIDEO     0x04u
#define AR8030_PORT_OSD       0x03u

#define FPVOS_WIDE_RATE_COUNT 5u     /* MCS 3, 5, 6, 8, 10: as ar8030_header_rate() counts them */
#define FPVOS_LDPC_HOPELESS   230    /* failing checks above which a codeword is pure noise */
#define FPVOS_LDPC_HOPELESS23 330    /* at rate 2/3; noise fails 384 of its 768. With 230 MCS 10 needed 2 dB more */

/* Once the rhythm is locked, bursts are cut out where they are due instead of by their energy: while we
 * transmit, the receiver never goes quiet between the air unit's burst and our own, louder one. */
#define FPVOS_GATE_LEAD_US    40.0   /* window start ahead of the expected onset */
#define FPVOS_GATE_WINDOW_US  2900u  /* 2803 us burst + lead + tail */
#define GRID_SLOT             122880 /* ticks in a slot */
#define GATE_TICKS            ((int64_t)FPVOS_GATE_WINDOW_US * GRID_SLOT / 1000)
#define FPVOS_GATE_SYNC       64     /* timing search, +/- samples at 5.6 MS/s (11 us) */
/* Symbol 0 in a window */
#define FPVOS_GATE_SYM0       ((int)AR8030_DL_DS0_FROM_ONSET_5M - (int)(AR8030_DL_HDR_SYMBOLS * AR8030_SYM_5M) + \
                               (int)(FPVOS_GATE_LEAD_US * 5.6))
#define FPVOS_BINS_CFO_BURSTS 8u     /* bursts that tell the carrier offset before the DSP takes over */
#define FPVOS_BINS_REORDER    64u    /* slots between two orders of the position */
#define FPVOS_WORDS_LOST      8u     /* bursts in a row that made no sense to the DSP: look at the symbols again */
#define FPVOS_BINS_SILENT     16u    /* slots of samples in a row: the DSP does not do it (any more) */
#define FPVOS_GATE_MISSES     12u    /* consecutive misses that hand back to the energy detector */
#define FPVOS_BASE_CODED      (12 * AR8030_WIDE_DATA_TONES) /* code bits in a base-rate block: 2 words */
#define FPVOS_BURST_SYMS      32
#define FPVOS_SYM0_MATCH      0.5    /* coherence: ~0.99 for the right symbol, < 0.2 for another */
#define FPVOS_JOBS            6u     /* bursts in flight (one filling, the rest being demodulated) */
#define FPVOS_MAX_WORKERS     3

/* Error correction: the faster rates in the same order, then the base rate and half of it (each bit on two tones) */
enum { FPVOS_LDPC_BASE = FPVOS_WIDE_RATE_COUNT, FPVOS_LDPC_SLOW, FPVOS_LDPC_SETS };
static const int k_ldpc_mcs[FPVOS_LDPC_SETS] = { 3, 5, 6, 8, 10, 0, -1 };
static const ar8030_ldpc_rate k_ldpc_code[FPVOS_LDPC_SETS] = {
    AR8030_LDPC_R12, AR8030_LDPC_R34, AR8030_LDPC_R12, AR8030_LDPC_R34, AR8030_LDPC_R23, AR8030_LDPC_R12, AR8030_LDPC_R12 };
/* (the DSP counts them alike, from 1) */
_Static_assert(FPVOS_LDPC_SETS == FPVOS_WORDS_RATES && FPVOS_WIDE_RATE_COUNT == FPVOS_WORDS_WIDE, "the DSP's rates");
#define FPVOS_PART_HEADER     5u     /* a block's parts (two at MCS 6, three at MCS 10, else one): this, contents, CRC-16 */
#define FPVOS_PART_CRC        2u
#define FPVOS_DATA_MAX        (12 * AR8030_LDPC_N * 2 / 3) /* data bits in a block, MCS 10 */
#define FPVOS_WIDE_DATA_MAX   (2 * FPVOS_BURST_PAIRS * AR8030_LDPC_N * 2 / 3) /* of a wide link, MCS 10 at 20 and 40 MHz */

static inline uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void wr_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

static int shift_tone_idx(uint16_t idx, int shift) {
    int t = ar8030_tone_5m((int)idx) + shift;
    if (t == 0 || t < -216 || t > 216) return -1;
    return (t < 0) ? (t + 216) : (t + 215);
}

/* One burst on its way through the demodulator: its samples, scratch and result. The demodulation
 * (burst_demod) touches nothing else that changes, so bursts can be demodulated in parallel;
 * everything with a memory (rhythm, the video stream) follows in burst_finish, in order. */
typedef struct {
    /* in */
    ar8030_ci16 *iq;
    size_t       n_in;
    int          gated;
    int64_t      tick;      /* of the first sample */
    int          resampled; /* iq is at 5.6 MS/s already (ar8030_slot_ddc), not yet turned */
    int          rot0;      /* the first sample's turn */
    uint32_t     seq;
    double       nco_hz;
    int          kcfo;      /* integer carrier offset to try first */
    int          try_alt;   /* may probe the alternative down-converter offset */

    /* scratch */
    ar8030_ddc   ddc;
    size_t       cf_cap;
    ar8030_cf   *cf_buf;
    double      *pw_buf;
    double      *cp_sum;    /* [3 * cf_cap] prefix correlation and energy by start */
    ar8030_cf   *bins;      /* [FPVOS_BURST_SYMS * 512] */
    ar8030_cf   *S_tmp, *S_best, *S_eq, *Y_eq, *Y_l1;

    int          from_bins; /* bins[] came from the DSP: eps_in is taken out of them, symbol 0 is where it was ordered */
    float        eps_in;
    int          from_words; /* the DSP has done the rest too: this is what it measured, and the bits */
    fpvos_burst  nums;
    int32_t      step;      /* the offset in its table */
    struct {
        uint32_t rate;                      /* 1 + its index, 0: nothing came */
        uint32_t failing[AR8030_PAIRS_MAX]; /* checks, a pair's later word << 16 */
        uint8_t  bits[FPVOS_WORDS_BYTES - FPVOS_WORDS_HEAD];
    }            dsp_words[2];              /* each half's, corrected on the DSP */
    ar8030_cf    sym0[2][AR8030_TONES_5M]; /* fpvos_rx's when the burst was cut out */
    int          sym0_ok[2];

    /* out */
    float        delay, drift; /* from_bins: how late the burst was (samples), carrier offset left (tones) */
    int          settled;   /* the sign is known from symbol 0 */
    int          detected, locked, used_alt;
    int          avail, dsoff, best_o, full;
    float        eps, pcoh;
    double       cp_coh;
    int          kind;      /* JOB_* */
    int          n_ds;      /* data symbols */
    int          have[2];   /* base rate: this half is all there */
    int          turned;    /* base rate: the two copies' relation is inverted */
    size_t       rate;      /* index into k_ldpc_mcs[] */
    uint8_t     *bb[2];     /* hard bits */
    int8_t      *ss[2];     /* soft bits */
    float        soft_x[2][FPVOS_BASE_CODED]; /* base rate: each code bit's soft value */
    int          broken[2]; /* code words left wrong */
    uint8_t      data[2][FPVOS_DATA_MAX]; /* the code words' data bits, corrected, a byte a bit */
    ar8030_cf   *all_l1;

    int          done;
} burst_job;

enum { SYM0_WIDE = 0, SYM0_BASE }; /* the base rate is received one carrier off the faster ones */
enum { JOB_NONE = 0, JOB_BASE, JOB_WIDE };

struct fpvos_rx {
    fpvos_rx_config       cfg;
    fpvos_rx_stats        stats;

    /* Baseband DSP tables & resampler */
    double                nco_hz;
    double                fs_out;
    int                   nco_fallback_tried;
    uint16_t              u_pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t                u_signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    uint16_t              u_data[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_DATA_TONES];
    int                   last_kcfo; /* integer carrier offset of the last locked burst (tones) */

    ar8030_cf             sym0[2][AR8030_TONES_5M]; /* symbol 0 as learnt, by SYM0_*: it settles a burst's sign */
    int                   sym0_ok[2];
    int8_t                sym0_sign[2][AR8030_TONES_5M]; /* its signs by the pilots', 0: not used; for the DSP: the last two seen */
    int                   sym0_last;      /* the newer of them */
    unsigned              sym0_seen;      /* a bit each */
    int                   sym0_known;
    unsigned              sym0_ver;       /* goes up when they change */
    int                   search;         /* the modem finds the bursts */
    unsigned              search_wait;    /* slots until it is told (again) */
    ar8030_ldpc_map       ldpc_map[FPVOS_LDPC_SETS];
    uint8_t              *ldpc_flip[FPVOS_LDPC_SETS]; /* [2 blocks][the map's bits]: is it received inverted? */
    ar8030_words_tab     *words_tab[FPVOS_LDPC_SETS]; /* for the DSP */
    uint32_t              maps_at;        /* where the DSP finds them, 0: they are not there */
    uint8_t               scrambler[FPVOS_WIDE_DATA_MAX];
    uint8_t               wide_data[FPVOS_WIDE_DATA_MAX];
    int                   wide;           /* the last slot was a wide link's */

    /* Base rate: its data tones are the faster ones' one carrier down, where two a symbol are out of its sight. Which are in
     * sight, and where in its half of the burst (symbol * AR8030_TONES_5M + tone) each code bit is by data tone. In phase is
     * the bit, in quadrature its inverse. */
    uint16_t              base_tones[AR8030_DL_DATA_SYMBOLS][AR8030_WIDE_DATA_TONES];
    int                   base_n[AR8030_DL_DATA_SYMBOLS];
    uint16_t              base_at[2][FPVOS_BASE_CODED];
    uint8_t               signs[2][2 * FPVOS_BASE_CODED]; /* ar8030_tone_signs() of the data tones: in phase, quadrature */

    /* MAC sequence numbers: the newest taken, and which of the 32 up to it (bit 0: itself) */
    fpvos_order           order;
    uint32_t              wide_missed; /* a wide link's bursts missed in a row, as last told */

    /* Protocol & stream state */
    ar8030_rhythm_tracker rhythm;
    ar8030_video_stream   vstream;
    int                   vstream_ok;
    ar8030_osd_parser     osd;

    /* Slot timeline tracking */
    int                   have_seq;
    uint32_t              last_seq;
    uint32_t              last_bb28;
    int64_t               last_tick122;
    int64_t               last_host_ns;  /* CLOCK_MONOTONIC when the last valid slot arrived */

    /* Slot grid: the samples run on the timer's own clock, one slot per 122,880 ticks, but each stamp is
     * late by the interrupt's latency. Bursts are timed on the grid, not on the stamps. */
    int                   grid_ok;
    int64_t               grid_tick;  /* first sample of the last slot on the grid */
    int                   grid_off;   /* consecutive slots off the grid */

    /* Per-bank freshness fingerprint (detects frozen RXDFE DMA banks) */
    uint32_t              bank_addr[8];
    uint8_t               bank_sig[8][32];
    int                   bank_cnt;

    /* Samples come at 15.36 MS/s, or, once our DSP image runs, at 11.2 (S2_FIQ_RAW2_BYTES) and resampled to 5.6 by it (S2_FIQ_DDC_BYTES). Once they do, a raw slot
     * in between is resampled here. */
    int                   resampled;
    size_t                per_slot, per_sub; /* samples in 1 ms and in 100 us */
    ar8030_slot_ddc       sddc;
    ar8030_ci16           ordered[AR8030_SLOT_OUT], packed[AR8030_SLOT_OUT];
    ar8030_ci16           raw_hist[AR8030_SLOT_HIST + AR8030_SLOT_IN];

    /* Scratch copy of one 1.000 ms slot after optional DC removal */
    ar8030_ci16           slot_iq[FIQ_SAMPLES_PER_SLOT];

    /* Burst accumulator (100 us sub-blocks across 1 ms FIQ1 boundaries) */
    int                   in_burst;
    int                   quiet_blks;
    int                   noise_init;
    double                noise_pwr;
    int                   have_preroll;
    int64_t               preroll_tick122;
    ar8030_ci16           preroll[FIQ_SUBBLK_SAMPLES];

    size_t                burst_len;
    int64_t               burst_tick122;
    uint32_t              burst_seq;

    /* Timing gate (see FPVOS_GATE_*) */
    int                   gate_on;
    int                   gate_open;    /* a window is being filled */
    int64_t               gate_tick;    /* its first sample's tick */
    size_t                gate_filled;  /* samples received into it */
    int64_t               gate_next;    /* no window starts before this tick */
    unsigned              gate_miss;

    /* The DSP transforms the symbols (fpvos_rx_use_bins): it is told where they are, from the rhythm, and the carrier
     * offset, from the bursts before. Samples come until the rhythm and the offset are known, and again when they get lost.
     * Once it also finds the data bits the bridge keeps it on the bursts by itself (fpvos_track.h). */
    int                   bins_wanted, bins_ordered, bins_live;
    int                   order_words;   /* the last order: on to the data bits */
    unsigned              order_ver;     /* with these signs of symbol 0 */
    int32_t               order_step;    /* and this carrier offset */
    unsigned              words_lost;    /* bursts in a row that made no sense to the DSP */
    unsigned              bins_since;    /* slots since the last order */
    unsigned              bins_silent;   /* slots without bins since */
    double                cfo;           /* the bursts' carrier offset, whole tones included */
    unsigned              cfo_n;
    int                   want_turn, want_plan;
    int32_t               plan_at;
    uint32_t              plan_seq;
    int                   bins_open;     /* a burst is being put together in cur */
    int                   bins_words;    /* of numbers and bits */
    unsigned              bins_have;     /* its symbols so far */
    uint32_t              bins_burst;

    /* Bursts, oldest at job_tail; cur is being filled (jobs[job_head]) */
    burst_job             jobs[FPVOS_JOBS];
    burst_job            *cur;
    unsigned              job_head, job_tail;

    int                   n_workers;
    pthread_t             workers[FPVOS_MAX_WORKERS];
    pthread_mutex_t       job_mu;
    pthread_cond_t        job_cv;   /* work queued, or quitting */
    pthread_cond_t        done_cv;  /* a job finished */
    unsigned              job_next; /* next one to hand to a worker */
    int                   job_quit;
};

static void push_video_bytes(fpvos_rx *rx, const uint8_t *data, size_t len) {
    if (!rx->vstream_ok || !data || len == 0u) return;
    rx->stats.video_bytes += len;
    if (rx->cfg.video_save) (void)fwrite(data, 1, len, rx->cfg.video_save);
    uint64_t before = rx->vstream.frames_out;
    ar8030_stream_push(&rx->vstream, data, len);
    if (rx->vstream.frames_out > before) {
        rx->stats.video_frames += (rx->vstream.frames_out - before);
    }
}

static void push_osd_bytes(fpvos_rx *rx, const uint8_t *data, size_t len) {
    if (!data || len == 0u) return;
    const int fresh = ar8030_osd_push(&rx->osd, data, len);
    rx->stats.osd_screens = rx->osd.screen.count;
    rx->stats.air = rx->osd.air;
    if (fresh && rx->cfg.on_osd) rx->cfg.on_osd(&rx->osd.screen, rx->cfg.cb_ctx);
}

/* One block's code words, corrected where they need it: their data bits to job->data. Returns how many are left wrong. */
static int ldpc_correct_block(const fpvos_rx *rx, burst_job *job, int blk, size_t bbits_len) {
    const ar8030_ldpc_map *map = &rx->ldpc_map[job->rate];
    const ar8030_ldpc_rate code = k_ldpc_code[job->rate];
    const size_t data = (size_t)(AR8030_LDPC_N - ar8030_ldpc_checks(code));
    const uint8_t *flip = rx->ldpc_flip[job->rate] + (size_t)(blk * map->words) * AR8030_LDPC_N;
    const int8_t *soft = job->ss[blk];
    const uint8_t *bb = job->bb[blk];
    int broken = 0;

    /* Soft value * 2 + hard bit, side by side: each is fetched only once while the code words are gathered from all
     * over the block. The last one stands for bits outside. */
    int16_t both[AR8030_DL_DATA_SYMBOLS / 2u * AR8030_WIDE_DATA_TONES * 6u + 1u];
    if (bbits_len > sizeof both / sizeof *both - 1u) return map->words;
    for (size_t i = 0u; i < bbits_len / 8u; i++) {
        for (int b = 0; b < 8; b++) both[8u * i + (size_t)b] = (int16_t)(soft[8u * i + (size_t)b] * 2 + ((bb[i] >> (7 - b)) & 1));
    }
    both[bbits_len] = 0;

    for (int w = 0; w < map->words; w++, flip += AR8030_LDPC_N) {
        const uint16_t *wmap = map->map + (size_t)w * AR8030_LDPC_N;
        uint8_t bits[AR8030_LDPC_N];
        int16_t got[AR8030_LDPC_N];
        for (int k = 0; k < AR8030_LDPC_N; k++) got[k] = both[wmap[k] < bbits_len ? wmap[k] : bbits_len];
        for (int k = 0; k < AR8030_LDPC_N; k++) bits[k] = (uint8_t)(got[k] & 1) ^ flip[k];
        const int off = ar8030_ldpc_syndrome_at(code, bits, NULL, NULL);
        if (off > (code == AR8030_LDPC_R23 ? FPVOS_LDPC_HOPELESS23 : FPVOS_LDPC_HOPELESS)) {
            broken++;
        } else if (off > 0) {
            int16_t llr[AR8030_LDPC_N];
            uint8_t dec[AR8030_LDPC_N];
            for (int k = 0; k < AR8030_LDPC_N; k++) {
                /* soft > 0 means bit 1; the decoder expects > 0 = bit 0 */
                const int16_t v = (int16_t)(got[k] >> 1);
                llr[k] = flip[k] ? v : (int16_t)-v;
            }
            if (ar8030_ldpc_decode_word_at(code, llr, NULL, 0, dec, NULL) == 0) memcpy(bits, dec, sizeof bits);
            else broken++;
        }
        memcpy(job->data[blk] + (size_t)w * data, bits, data);
    }
    return broken;
}

static int8_t soft_clamp(float x) {
    return (int8_t)(x > 127.0f ? 127.0f : x < -127.0f ? -127.0f : x);
}

/* Base rate: a burst's code bits by their soft values, then corrected. At MCS -1 the upper half of a symbol's data tones
 * repeats the lower one, but for the signs, and is added. */
static void base_words(const fpvos_rx *rx, burst_job *job, float x[2][FPVOS_BASE_CODED]) {
    enum { HALF = AR8030_WIDE_DATA_TONES / 2 };
    int same = 0, seen = 0;
    for (int blk = 0; blk < 2; blk++) {
        const uint8_t *sign = rx->signs[0] + blk * FPVOS_BASE_CODED;
        for (int j = 0; j < FPVOS_BASE_CODED; j += j % HALF == HALF - 1 ? HALF + 1 : 1) {
            const float both = x[blk][j] * x[blk][j + HALF];
            seen += both != 0.0f;
            same += both != 0.0f && (both < 0.0f) == (sign[j] != sign[j + HALF]);
        }
    }
    job->rate = same > seen - seen / 4 ? FPVOS_LDPC_SLOW : FPVOS_LDPC_BASE;
    const int slow = job->rate == FPVOS_LDPC_SLOW, n = slow ? FPVOS_BASE_CODED / 2 : FPVOS_BASE_CODED;
    for (int blk = 0; blk < 2; blk++) {
        const uint8_t *sign = rx->signs[0] + blk * FPVOS_BASE_CODED;
        memset(job->bb[blk], 0, (size_t)n / 8u);
        for (int i = 0; i < n; i++) {
            const int j = slow ? i / HALF * AR8030_WIDE_DATA_TONES + i % HALF : i;
            float v = x[blk][j];
            if (slow) v += sign[j] != sign[j + HALF] ? -x[blk][j + HALF] : x[blk][j + HALF];
            job->ss[blk][i] = soft_clamp(v);
            if (v > 0.0f) job->bb[blk][i >> 3] |= (uint8_t)(0x80u >> (i & 7));
        }
        job->broken[blk] = ldpc_correct_block(rx, job, blk, (size_t)n);
    }
}

/* Base rate: the code bits of a burst, both copies of each added up, then corrected. */
static void base_correct(const fpvos_rx *rx, burst_job *job, const float sure[AR8030_TONES_5M]) {
    float (*x)[FPVOS_BASE_CODED] = job->soft_x;
    float mean = 1e-20f;
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) mean += sure[i] / (float)AR8030_TONES_5M;
    for (int blk = 0; blk < 2; blk++) {
        for (int s = 0; s < 12; s++) {
            const ar8030_cf *z = job->all_l1 + (blk * 12 + s) * (int)AR8030_TONES_5M;
            float power = 1e-20f;
            for (int t = 0; t < (int)AR8030_TONES_5M; t++) power += z[t].re * z[t].re + z[t].im * z[t].im;
            const float gain = 32.0f * sqrtf((float)AR8030_TONES_5M / (2.0f * power));
            for (int j = s * AR8030_WIDE_DATA_TONES; j < (s + 1) * AR8030_WIDE_DATA_TONES; j++) {
                const uint16_t at = rx->base_at[blk][j];
                x[blk][j] = 0.0f;
                if (at == 0xffffu) continue;
                const ar8030_cf v = z[at - s * (int)AR8030_TONES_5M];
                const float one = job->turned ? -v.im : v.re, two = job->turned ? v.re : v.im;
                const float w = sure[at % AR8030_TONES_5M] / mean;
                x[blk][j] = (one - two) * gain * (w > 2.0f ? 2.0f : w);
            }
        }
    }
    base_words(rx, job, x);
}

/* The data tones' signs, and where the base rate's code bits are: on the same tones, one carrier down. */
static void data_tones_init(fpvos_rx *rx) {
    uint16_t *data = rx->u_data;
    ar8030_gen_pilots_5m(NULL, NULL, data);
    ar8030_tone_signs(data, AR8030_WIDE_DATA_TONES, rx->signs[0], rx->signs[1]);
    ar8030_data_scrambler(rx->scrambler, sizeof rx->scrambler);
    for (int j = 0; j < 2 * FPVOS_BASE_CODED; j++) {
        const int s = j / AR8030_WIDE_DATA_TONES, t = shift_tone_idx(data[j], -1);
        rx->base_at[j / FPVOS_BASE_CODED][j % FPVOS_BASE_CODED] = t < 0 ? 0xffffu : (uint16_t)(s % 12 * (int)AR8030_TONES_5M + t);
        if (t >= 0) rx->base_tones[s][rx->base_n[s]++] = (uint16_t)t;
    }
}

/* A rate's map, and which of its bits come inverted: by the tone's sign, and the data bits all of them. */
static int ldpc_set_make(fpvos_rx *rx, size_t r) {
    ar8030_ldpc_map *map = &rx->ldpc_map[r];
    if (ar8030_ldpc_map_make(map, k_ldpc_mcs[r]) != 0) return -1;
    const size_t n = (size_t)map->words * AR8030_LDPC_N, data = (size_t)(AR8030_LDPC_N - ar8030_ldpc_checks(k_ldpc_code[r]));
    const size_t per_tone = r == FPVOS_LDPC_BASE || r == FPVOS_LDPC_SLOW ? 1u : k_ldpc_mcs[r] == 10 ? 6u : k_ldpc_mcs[r] >= 6 ? 4u : 2u;
    uint8_t *flip = rx->ldpc_flip[r] = malloc(2u * n);
    if (!flip || (size_t)map->words * data > FPVOS_DATA_MAX) return -1;
    for (size_t i = 0u; i < 2u * n; i++) {
        const size_t at = map->map[i % n], blk = i / n;
        size_t tone = at / per_tone, bit = at % per_tone;
        if (r == FPVOS_LDPC_SLOW) tone = at / (AR8030_WIDE_DATA_TONES / 2) * AR8030_WIDE_DATA_TONES + at % (AR8030_WIDE_DATA_TONES / 2);
        flip[i] = i % AR8030_LDPC_N < data;
        if (per_tone >= 4u && bit % (per_tone / 2u)) continue; /* the amplitude bits have no sign */
        if (tone < FPVOS_BASE_CODED) flip[i] ^= rx->signs[bit > 0u][blk * FPVOS_BASE_CODED + tone];
    }
    ar8030_words_tab *w = rx->words_tab[r] = malloc(sizeof *w);
    return w ? ar8030_words_table(w, map->map, map->words, k_ldpc_code[r], (int)per_tone) : -1;
}

/* Per-symbol fourth-power common phase + linear tilt tracker for the first `n_sym` MCS 0 base-rate
 * data symbols. A symbol that was never received (all zeros) keeps the turn of the one before.
 * The fourth power cannot tell quarter turns apart, and the phase can jump in a burst's last symbols (seen with our own
 * radio transmitting soon after): the pilots, at -45 degrees when all is right, settle which quarter it is. */
static void track_l1_5m(const fpvos_rx *rx, int n_sym,
                        const ar8030_cf y_in[AR8030_DL_SYMBOLS * AR8030_TONES_5M],
                        ar8030_cf all_out[AR8030_DL_DATA_SYMBOLS * AR8030_TONES_5M]) {
    float prev = 0.0f;
    for (int s = 0; s < n_sym; s++) {
        AR8030_FP_REASSOC
        const ar8030_cf *y = y_in + (size_t)(s + 3) * AR8030_TONES_5M;
        const uint16_t *use = rx->base_tones[s];
        const int N = rx->base_n[s];
        ar8030_cf *all = all_out + (size_t)s * AR8030_TONES_5M;
        float zr[AR8030_WIDE_DATA_TONES], zi[AR8030_WIDE_DATA_TONES], x[AR8030_WIDE_DATA_TONES], a[AR8030_WIDE_DATA_TONES];
        float f_re = 0.0f, f_im = 0.0f, mean_x = 0.0f, den = 0.0f;

        for (int j = 0; j < N; j++) {
            zr[j] = y[use[j]].re;
            zi[j] = y[use[j]].im;
            x[j] = (float)ar8030_tone_5m((int)use[j]);
        }
        for (int j = 0; j < N; j++) {
            float v2r = zr[j] * zr[j] - zi[j] * zi[j];
            float v2i = 2.0f * zr[j] * zi[j];
            f_re += v2r * v2r - v2i * v2i;
            f_im += 2.0f * v2r * v2i;
            mean_x += x[j];
        }
        mean_x /= (float)N;
        for (int j = 0; j < N; j++) den += (x[j] - mean_x) * (x[j] - mean_x);

        float turn = (f_re == 0.0f && f_im == 0.0f) ? prev : ar8030_fast_atan2(-f_im, -f_re) * 0.25f;
        turn += nearbyintf((prev - turn) / (float)(FIQ_PI * 0.5)) * (float)(FIQ_PI * 0.5);
        float shift = turn, tilt = 0.0f, slope = 0.0f;
        for (int it = 0; it < 2; it++) { /* the common turn, then a refinement; what is left goes to the turn */
            for (int j = 0; j < N; j++) {
                float sn, c;
                ar8030_fast_sincos(-(shift + tilt * x[j]), &sn, &c);
                float nr = zr[j] * c - zi[j] * sn;
                zi[j] = zr[j] * sn + zi[j] * c;
                zr[j] = nr;
            }
            float mean_a = 0.0f, num = 0.0f;
            for (int j = 0; j < N; j++) {
                float rr = (zr[j] >= 0.0f) ? 1.0f : -1.0f;
                float ri = (zi[j] >= 0.0f) ? 1.0f : -1.0f;
                a[j] = ar8030_fast_atan2(zi[j] * rr - zr[j] * ri, zr[j] * rr + zi[j] * ri);
            }
            for (int j = 0; j < N; j++) mean_a += a[j];
            mean_a /= (float)N;
            for (int j = 0; j < N; j++) num += (a[j] - mean_a) * (x[j] - mean_x);
            tilt = (den > 1e-12f) ? (num / den) : 0.0f;
            shift = mean_a - tilt * mean_x;
            turn += shift;
            slope += tilt;
        }
        float p_re = 0.0f, p_im = 0.0f, p_abs = 0.0f;
        for (int k = s * AR8030_WIDE_PILOTS; k < (s + 1) * AR8030_WIDE_PILOTS; k++) {
            const int t = shift_tone_idx(rx->u_pilots[k], -1);
            if (t < 0) continue;
            float sn, c;
            ar8030_fast_sincos(-(turn + slope * (float)ar8030_tone_5m(t)), &sn, &c);
            const float re = (y[t].re * c - y[t].im * sn) * (float)rx->u_signs[k];
            const float im = (y[t].re * sn + y[t].im * c) * (float)rx->u_signs[k];
            p_re += re;
            p_im += im;
            p_abs += sqrtf(re * re + im * im);
        }
        if (p_re * p_re + p_im * p_im > 0.25f * p_abs * p_abs) {
            const float quarter = (float)(FIQ_PI * 0.5);
            const int q = (int)nearbyintf((ar8030_fast_atan2(p_im, p_re) + 0.5f * quarter) / quarter);
            turn += (float)q * quarter;
        }
        for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
            float sn, c;
            ar8030_fast_sincos(-(turn + slope * (float)ar8030_tone_5m(i)), &sn, &c);
            all[i].re = y[i].re * c - y[i].im * sn;
            all[i].im = y[i].re * sn + y[i].im * c;
        }
        prev = turn;
    }
}

/* How many of the first `n_sym` symbols' tones break the base rate's fixed relation between a tone's two
 * copies of its bit (all or none: base rate, a quarter turn apart; half: another rate). */
static int l1_differ(const fpvos_rx *rx, const burst_job *job, int n_sym, int *tested) {
    int differ = 0;
    *tested = 0;
    for (int s = 0; s < n_sym; s++) {
        const ar8030_cf *z = job->all_l1 + (size_t)s * AR8030_TONES_5M;
        for (int j = 0; j < rx->base_n[s]; j++) {
            const ar8030_cf v = z[rx->base_tones[s][j]];
            if (v.re == 0.0f && v.im == 0.0f) continue; /* never received */
            differ += (v.re > 0.0f) == (v.im > 0.0f);
            (*tested)++;
        }
    }
    return differ;
}

/* What is ready, in order: a packet's contents to the video and the OSD */
static void hand_out(fpvos_rx *rx) {
    const fpvos_order_packet *p;
    while ((p = fpvos_order_next(&rx->order))) {
        open8030_mac_packet pkt;
        if (open8030_mac_parse(p->data, p->len, &pkt) != 0) continue;
        for (uint8_t i = 0u; i < pkt.payload_count; i++) {
            const open8030_payload *pl = &pkt.payloads[i];
            if (pl->port == AR8030_PORT_VIDEO) push_video_bytes(rx, pl->data, pl->length);
            else if (pl->port == AR8030_PORT_OSD && p->whole) push_osd_bytes(rx, pl->data, pl->length);
        }
    }
    rx->stats.mac_missing = rx->order.missing;
    rx->stats.mac_late = rx->order.late;
    rx->stats.mac_resent = rx->order.again;
    rx->stats.mac_mended = rx->order.mended;
}

/* A block whose code words are done: unscramble, check, and hand out the MAC packet in it. Returns 0 if it is damaged.
 * Of a damaged one the video is still used if the packet's header is whole and no good copy comes: its slices have checksums of their own. */
static int take_packet(fpvos_rx *rx, const uint8_t *data, size_t n, size_t parts, int whole, int blk, int *mac_cnt, int *known) {
    const size_t part = n / parts;
    uint8_t raw[FPVOS_WIDE_DATA_MAX / 8];
    for (size_t i = 0u; i < n; i++) {
        unsigned v = 0u;
        for (size_t b = 8u * i; b < 8u * i + 8u; b++) v = v << 1 | (unsigned)(data[b] ^ rx->scrambler[b]);
        raw[i] = (uint8_t)v;
    }
    if (n < 2u) return 0; /* never so short; without it gcc -fsanitize warns that raw may be unset */
    const size_t len = (size_t)raw[0] << 8 | raw[1];
    const size_t body = part - FPVOS_PART_HEADER - FPVOS_PART_CRC;
    for (size_t k = 0u; k < parts; k++) {
        whole = whole && open8030_crc16(raw + k * part, part) == 0u;
        memmove(raw + k * body, raw + k * part + FPVOS_PART_HEADER, body);
    }
    open8030_mac_packet pkt;
    if (len > parts * body || open8030_mac_parse(raw, len, &pkt) != 0) return 0;
    if (!whole && pkt.payload_count == 0u) return 0;

    rx->stats.mac_pkts++;
    if (mac_cnt) (*mac_cnt)++;
    if (rx->cfg.on_mac) rx->cfg.on_mac(&pkt, rx->cfg.cb_ctx);
    if (pkt.payload_count == 0u) {
        /* idle: only the full control message, whose first 12 bytes the beacon callback leaves out */
        if (pkt.outband_len > 12u && rx->cfg.on_beacon) {
            rx->cfg.on_beacon(blk, pkt.outband + 12u, (size_t)pkt.outband_len - 12u, rx->cfg.cb_ctx);
        }
        return 1;
    }
    fpvos_order_put(&rx->order, pkt.seq, whole, raw, (uint32_t)len);
    *known = 1;
    return whole;
}

_Static_assert(FPVOS_ORDER_BYTES >= FPVOS_WIDE_DATA_MAX / 8, "room for every block");
static int take_data(fpvos_rx *rx, const uint8_t *data, size_t n, size_t parts, int whole, int blk, int *mac_cnt) {
    int known = 0;
    fpvos_order_block(&rx->order);
    rx->order.half = (uint8_t)(blk & 1);
    const int ok = take_packet(rx, data, n, parts, whole, blk, mac_cnt, &known);
    if (!ok && !known) fpvos_order_lost(&rx->order);
    hand_out(rx);
    return ok;
}

static int take_block(fpvos_rx *rx, const burst_job *job, int blk, int *mac_cnt) {
    const int words = rx->ldpc_map[job->rate].words, mcs = k_ldpc_mcs[job->rate];
    const size_t n = (size_t)words * (size_t)(AR8030_LDPC_N - ar8030_ldpc_checks(k_ldpc_code[job->rate])) / 8u;
    return take_data(rx, job->data[blk], n, mcs == 6 ? 2u : mcs == 10 ? 3u : 1u, job->broken[blk] == 0, blk, mac_cnt);
}

/* Half a burst of a wide link, received and corrected by the DSP's other program */
static void wide_slot(fpvos_rx *rx, const uint8_t *slot) {
    const uint8_t *head = slot + 64u + 4u * FPVOS_BURST_HEAD;
    const uint32_t r = rd_le32(head + 4u * FPVOS_BURST_H_RATE), half = rd_le32(head + 4u * FPVOS_BURST_H_HALF), pairs = rd_le32(head + 4u * FPVOS_BURST_H_PAIRS);
    rx->stats.slots_wide++;
    const uint32_t missed = rd_le32(slot + 36u) & 0xffffu;
    if (r == 0u && missed && missed != rx->wide_missed) { /* a whole burst that could not be read */
        for (int i = 0; i < 2; i++) fpvos_order_block(&rx->order), rx->order.half = (uint8_t)i, fpvos_order_lost(&rx->order);
        hand_out(rx);
    }
    rx->wide_missed = missed;
    if (r < 1u || r > FPVOS_BURST_RATES || half > 1u || (pairs != fpvos_burst_pairs(r, 4u) && pairs != fpvos_burst_pairs(r, 2u) && pairs != fpvos_burst_pairs(r, 1u)) || !pairs) return;
    static const uint8_t k_rate[FPVOS_BURST_RATES] = { 2, 3, 0, 1, FPVOS_LDPC_BASE, FPVOS_LDPC_SLOW, 4 }; /* to k_ldpc_mcs[] */
    const size_t rate = k_rate[r - 1u], parts = pairs / (k_ldpc_code[rate] == AR8030_LDPC_R34 ? 4u : 2u);
    const size_t n = 2u * pairs * (size_t)(AR8030_LDPC_N - ar8030_ldpc_checks(k_ldpc_code[rate])) / 8u;
    int whole = 1, macs = 0;
    for (uint32_t p = 0u; p < pairs; p++) {
        const uint32_t w = rd_le32(head + 4u * (FPVOS_BURST_H_FAILS + p));
        if (fpvos_burst_fails(w)) whole = 0;
        rx->stats.passes += fpvos_burst_took(w);
    }
    ar8030_words_bits(slot + 64u + FPVOS_BURST_BITS, k_ldpc_code[rate], (int)pairs, rx->wide_data);
    const int ok = take_data(rx, rx->wide_data, n, parts ? parts : 1u, whole, (int)half, &macs);
    rx->stats.halves++;
    rx->stats.halves_wide++;
    rx->stats.coded_blocks[rate]++;
    rx->stats.coded_bad[rate] += !ok;
    if (half == 1u) rx->stats.bursts_detected++, rx->stats.bursts_locked++;
}

/* Both blocks of a demodulated and corrected burst. Returns how many were right. */
static int decode_burst(fpvos_rx *rx, const burst_job *job, int *mac_cnt) {
    int right = 0;
    for (int blk = 0; blk < 2; blk++) {
        if (job->kind == JOB_BASE && !job->have[blk]) continue;
        const int ok = take_block(rx, job, blk, mac_cnt);
        rx->stats.coded_blocks[job->rate]++;
        rx->stats.coded_bad[job->rate] += !ok;
        right += ok;
    }
    return right;
}

/* Longest stretch of the resampled burst above 12 % of its peak power (256-sample sliding mean). */
static int find_burst_span(burst_job *job, size_t n_out, size_t *start, size_t *end) {
    const size_t win = 256u;
    double acc = 0.0, max_pw = 0.0;
    for (size_t i = 0; i < n_out; i++) {
        acc += (double)job->cf_buf[i].re * job->cf_buf[i].re + (double)job->cf_buf[i].im * job->cf_buf[i].im;
        if (i >= win) {
            size_t j = i - win;
            acc -= (double)job->cf_buf[j].re * job->cf_buf[j].re + (double)job->cf_buf[j].im * job->cf_buf[j].im;
        }
        job->pw_buf[i] = acc / (double)win;
        if (job->pw_buf[i] > max_pw) max_pw = job->pw_buf[i];
    }
    size_t best_start = 0u, best_end = 0u;
    double thr = max_pw * 0.12;
    for (size_t i = 0; i < n_out; ) {
        if (job->pw_buf[i] > thr) {
            size_t j = i;
            while (j < n_out && job->pw_buf[j] > thr) j++;
            if (j - i > best_end - best_start) { best_start = i; best_end = j; }
            i = j;
        } else {
            i++;
        }
    }
    *start = best_start;
    *end = best_end;
    return best_end - best_start >= 5500u;
}

/* Cyclic-prefix correlation over `n_syms` symbols for every start in [lo, hi): best start, carrier
 * offset (fraction of a tone) and coherence. */
static int cp_search(burst_job *job, int lo, int hi, int n_syms, float *eps, double *coh) {
    const int width = hi - lo;
    double *cr = job->cp_sum, *ci = cr + job->cf_cap, *en = ci + job->cf_cap;
    memset(cr, 0, (size_t)width * sizeof *cr);
    memset(ci, 0, (size_t)width * sizeof *ci);
    memset(en, 0, (size_t)width * sizeof *en);
    for (int s = 0; s < n_syms; s++) { /* a 32-sample window slides over each symbol's head */
        const ar8030_cf *h = job->cf_buf + lo + s * (int)AR8030_SYM_5M, *t = h + AR8030_FFT_5M;
        double r = 0.0, i = 0.0, e = 0.0;
        for (int k = 0; k < width + (int)AR8030_CP_5M - 1; k++) {
            r += (double)(t[k].re * h[k].re + t[k].im * h[k].im);
            i += (double)(t[k].re * h[k].im - t[k].im * h[k].re);
            e += (double)(h[k].re * h[k].re + h[k].im * h[k].im + t[k].re * t[k].re + t[k].im * t[k].im);
            int o = k - ((int)AR8030_CP_5M - 1);
            if (o < 0) continue;
            cr[o] += r;
            ci[o] += i;
            en[o] += e;
            r -= (double)(t[o].re * h[o].re + t[o].im * h[o].im);
            i -= (double)(t[o].re * h[o].im - t[o].im * h[o].re);
            e -= (double)(h[o].re * h[o].re + h[o].im * h[o].im + t[o].re * t[o].re + t[o].im * t[o].im);
        }
    }
    int best = lo;
    double best_m2 = -1.0, best_r = 0.0, best_i = 0.0, best_e = 1.0;
    for (int o = 0; o < width; o++) {
        double m2 = cr[o] * cr[o] + ci[o] * ci[o];
        if (m2 > best_m2) {
            best_m2 = m2;
            best = lo + o;
            best_r = cr[o];
            best_i = ci[o];
            best_e = 0.5 * en[o] + 1e-12;
        }
    }
    *eps = (float)(-atan2(best_i, best_r) / (2.0 * FIQ_PI));
    *coh = sqrt(best_m2) / best_e;
    return best;
}

static void turn_over(ar8030_cf *y, size_t n) {
    for (size_t i = 0u; i < n; i++) {
        y[i].re = -y[i].re;
        y[i].im = -y[i].im;
    }
}

/* Turn the equalised symbols by 180 degrees if symbol 0 disagrees with the one learnt. Returns 0 if it says nothing:
 * none is learnt yet, the air unit is another one (the symbol belongs to the pair), or it is missing here. */
static int settle_sign(const burst_job *job, int kind, ar8030_cf *y) {
    if (!job->sym0_ok[kind]) return 0;
    const ar8030_cf *ref = job->sym0[kind];
    double match = 0.0, e_ref = 1e-20, e_y = 1e-20;
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        match += (double)(ref[i].re * y[i].re + ref[i].im * y[i].im);
        e_ref += (double)(ref[i].re * ref[i].re + ref[i].im * ref[i].im);
        e_y += (double)(y[i].re * y[i].re + y[i].im * y[i].im);
    }
    if (match * match < FPVOS_SYM0_MATCH * FPVOS_SYM0_MATCH * e_ref * e_y) return 0;
    if (match < 0.0) turn_over(y, (size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M);
    return 1;
}

/* A burst whose data were right shows what symbol 0 looks like. */
static void learn_sym0(fpvos_rx *rx, const burst_job *job, int kind, const ar8030_cf *y) {
    double e = 0.0;
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) e += (double)(y[i].re * y[i].re + y[i].im * y[i].im);
    if (e < 0.5 * (double)AR8030_TONES_5M) return; /* missing: half the tones at twice the power are the rule */
    const float w = job->settled ? 0.125f : 1.0f;
    for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
        rx->sym0[kind][i].re += w * (y[i].re - rx->sym0[kind][i].re);
        rx->sym0[kind][i].im += w * (y[i].im - rx->sym0[kind][i].im);
    }
    rx->sym0_ok[kind] = 1;
}

/* Samples the DSP has resampled: take the last turn, find the peak. */
static size_t load_resampled(const ar8030_slot_ddc *d, burst_job *job) {
    const float scale = 1.0f / (float)AR8030_SLOT_DDC_GAIN;
    const size_t n = job->n_in < job->cf_cap ? job->n_in : job->cf_cap;
    int lo = 0, hi = 0;
    for (size_t at = 0u, p = (size_t)job->rot0; at < n; p = 0u) {
        size_t run = AR8030_SLOT_PHASES - p < n - at ? AR8030_SLOT_PHASES - p : n - at;
        const ar8030_ci16 *restrict v = job->iq + at;
        const float *restrict rr = d->rot_re + p, *restrict ri = d->rot_im + p;
        ar8030_cf *restrict o = job->cf_buf + at;
        for (size_t k = 0u; k < run; k++) {
            float re = (float)v[k].i * scale, im = (float)v[k].q * scale;
            o[k].re = re * rr[k] - im * ri[k];
            o[k].im = re * ri[k] + im * rr[k];
        }
        at += run;
    }
    const int16_t *raw = &job->iq[0].i;
    for (size_t k = 2u * (n / 4u); k < 2u * (n - n / 4u); k++) {
        int v = raw[k];
        lo = v < lo ? v : lo;
        hi = v > hi ? v : hi;
    }
    job->ddc.peak_mid = (-lo > hi ? -lo : hi) / AR8030_SLOT_DDC_GAIN;
    return n;
}

static int signs_differ(const int8_t *a, const int8_t *b) {
    int n = 0;
    for (int t = 0; t < (int)AR8030_TONES_5M; t++) n += a[t] != b[t];
    return n;
}

/* Symbol 0's signs, as the DSP needs them: against the pilots'. The symbols of a burst that was decoded show them. */
static void learn_signs(fpvos_rx *rx, const burst_job *job) {
    const ar8030_cf *y = job->Y_eq;
    int8_t sign[AR8030_TONES_5M];
    float along = 0.0f;
    int n = 0;
    for (int s = 0; s < 4; s++) {
        for (int j = s * AR8030_WIDE_PILOTS; j < (s + 1) * AR8030_WIDE_PILOTS; j++) {
            along += y[(s + 3) * (int)AR8030_TONES_5M + rx->u_pilots[j]].re * (float)rx->u_signs[j];
        }
    }
    if (!job->full || fabsf(along) < 0.7f * 4.0f * (float)AR8030_WIDE_PILOTS) return;
    for (int t = 0; t < (int)AR8030_TONES_5M; t++) {
        const float v = along < 0.0f ? -y[t].re : y[t].re;
        sign[t] = (int8_t)(fabsf(v) > 0.7f ? (v > 0.0f ? 1 : -1) : 0);
        n += sign[t] != 0;
    }
    if (n != (int)AR8030_TONES_5M / 2) return;
    int i = 0;
    while (i < 2 && signs_differ(rx->sym0_sign[i], sign) > (int)AR8030_TONES_5M / 8) i++;
    if (i == 2) i = !rx->sym0_last;
    rx->sym0_ver += memcmp(rx->sym0_sign[i], sign, sizeof sign) != 0;
    memcpy(rx->sym0_sign[i], sign, sizeof sign);
    rx->sym0_last = i;
    rx->sym0_seen |= 1u << i;
    rx->sym0_known = 1;
}

/* The blocks as the DSP has corrected them: there is no second try here. It finds the rate for each half. */
static void words_take(const fpvos_rx *rx, burst_job *job) {
    const ar8030_words_tab *tab = rx->words_tab[job->rate];
    for (int blk = 0; blk < 2; blk++) {
        job->broken[blk] = 2 * tab->pairs;
        if (!job->dsp_words[blk].rate || job->dsp_words[blk].rate - 1u != job->rate) { /* a block of its symbols went missing */
            memset(job->data[blk], 0, sizeof job->data[blk]);
            continue;
        }
        ar8030_words_bits(job->dsp_words[blk].bits, k_ldpc_code[job->rate], tab->pairs, job->data[blk]);
        for (int p = 0; p < tab->pairs; p++) {
            const uint32_t f = job->dsp_words[blk].failing[p];
            job->broken[blk] -= !(f & 0xffffu) + !(f >> 16);
        }
    }
}

/* A burst the DSP has done itself: what it measured, and the data bits. */
static void words_demod(const fpvos_rx *rx, burst_job *job) {
    const fpvos_burst_found f = fpvos_burst_end(&job->nums, job->step);
    job->detected = 1;
    job->used_alt = 0;
    job->cp_coh = 0.0;
    job->eps = job->eps_in;
    job->best_o = FPVOS_GATE_SYM0;
    job->dsoff = -(int)AR8030_DL_HDR_SYMBOLS;
    job->avail = (int)AR8030_DL_SYMBOLS;
    job->pcoh = f.ours ? 1.0f : 0.0f;
    if (!f.ours) return;
    job->locked = 1;
    job->delay = (float)f.late / (float)FPVOS_BINS_ONE;
    job->drift = (float)f.step / (float)FPVOS_STEP_TONE;
    if (!f.whole) return;
    job->full = 1;
    job->n_ds = (int)AR8030_DL_DATA_SYMBOLS;
    job->have[0] = job->have[1] = 1;

    const uint32_t *half[2] = { &job->dsp_words[0].rate, &job->dsp_words[1].rate };
    if (!*half[0] && !*half[1]) return; /* neither came */
    /* Should they differ, one of them was all noise */
    const int blk = !*half[0] || (*half[1] && *half[0] != *half[1] && (job->dsp_words[0].failing[0] & 0xffffu) > (job->dsp_words[1].failing[0] & 0xffffu));
    job->settled = 1;
    job->turned = 0;
    job->rate = *half[blk] - 1u;
    job->kind = job->rate < FPVOS_WIDE_RATE_COUNT ? JOB_WIDE : JOB_BASE;
    words_take(rx, job);
}

/* Base rate: correct what is in all_l1, and the other way round if nothing says which way is right. */
static void base_either_way(const fpvos_rx *rx, burst_job *job, const float sure[AR8030_TONES_5M]) {
    base_correct(rx, job, sure);
    if (job->settled || job->broken[0] == 0 || job->broken[1] == 0) return;
    turn_over(job->all_l1, (size_t)AR8030_DL_DATA_SYMBOLS * AR8030_TONES_5M);
    turn_over(job->Y_l1, AR8030_TONES_5M);
    base_correct(rx, job, sure);
}

/* A burst that is not all there, or without its header (2.5 MHz bind mode): each symbol by its own pilots. */
static void partial_demod(const fpvos_rx *rx, burst_job *job) {
    const float c = (float)sqrt(0.5);
    float sure[AR8030_TONES_5M];
    int have[2] = { 0, 0 }, tested = 0;
    memset(job->all_l1, 0, (size_t)AR8030_DL_DATA_SYMBOLS * AR8030_TONES_5M * sizeof *job->all_l1);
    for (int s = 0; s < job->avail; s++) {
        const int ds = s + job->dsoff;
        if (ds < 0 || ds >= (int)AR8030_DL_DATA_SYMBOLS) continue;
        const ar8030_cf *in[AR8030_MAX_ANT] = { job->S_best + (size_t)s * AR8030_TONES_5M, NULL, NULL, NULL };
        ar8030_cf *z = job->all_l1 + (size_t)ds * AR8030_TONES_5M;
        ar8030_pilot_equalize_symbol_5m(in, 1, rx->u_pilots + ds * AR8030_WIDE_PILOTS, rx->u_signs + ds * AR8030_WIDE_PILOTS, -1, z);
        for (int t = 0; t < (int)AR8030_TONES_5M; t++) z[t] = (ar8030_cf){ c * (z[t].re + z[t].im), c * (z[t].im - z[t].re) };
        have[ds / 12]++;
        job->n_ds++;
    }
    for (int blk = 0; blk < 2; blk++) job->have[blk] = have[blk] == 12;
    if (!job->have[0] && !job->have[1]) return;
    const int differ = l1_differ(rx, job, (int)AR8030_DL_DATA_SYMBOLS, &tested);
    if (tested == 0 || differ > tested / 4) return; /* not the base rate */
    job->kind = JOB_BASE;
    for (int t = 0; t < (int)AR8030_TONES_5M; t++) sure[t] = 1.0f;
    base_either_way(rx, job, sure);
}

/* Demodulate one burst. `gated`: it was cut out on the rhythm, so symbol 0 is where the window says;
 * otherwise it is found by its energy. Only reads `rx` (tables). */
static void burst_demod(const fpvos_rx *rx, burst_job *job) {
    const int gated = job->gated;
    size_t n_out;
    int best_o, avail, best_kcfo, best_dsoff;
    float eps, best_pcoh;
    double cp_coh;

    job->detected = !gated;
    job->locked = job->used_alt = job->full = 0;
    job->kind = JOB_NONE;
    job->settled = job->turned = job->n_ds = 0;
    job->have[0] = job->have[1] = 0;

    job->delay = job->drift = 0.0f;
    if (job->from_words) {
        words_demod(rx, job);
        return;
    }

retry_nco:
    if (job->from_bins) n_out = (size_t)FPVOS_GATE_SYM0 + (size_t)AR8030_DL_SYMBOLS * AR8030_SYM_5M;
    else if (job->resampled) n_out = load_resampled(&rx->sddc, job);
    else n_out = ar8030_ddc_run(&job->ddc, job->iq, job->n_in, job->nco_hz, 15.36e6, job->cf_buf, job->cf_cap);
    best_kcfo = 0;
    best_dsoff = 0;
    best_pcoh = 0.0f;
    if (gated) {
        int lo = FPVOS_GATE_SYM0 - FPVOS_GATE_SYNC, hi = FPVOS_GATE_SYM0 + FPVOS_GATE_SYNC;
        avail = (int)AR8030_DL_SYMBOLS;
        if (job->from_bins) {
            best_o = FPVOS_GATE_SYM0;
            eps = job->eps_in;
            cp_coh = 0.0; /* the prefixes stayed on the DSP */
            job->detected = 1;
        } else {
            if (lo < 0 || (size_t)hi + (size_t)avail * AR8030_SYM_5M > n_out) return;
            best_o = cp_search(job, lo, hi, avail - 1, &eps, &cp_coh);
            if (cp_coh < 0.3) return; /* nothing there */
            job->detected = 1;
            ar8030_symbol_bins_5m(job->cf_buf, best_o, avail, eps, job->bins);
        }
        best_dsoff = -(int)AR8030_DL_HDR_SYMBOLS;
        const int order[3] = { job->kcfo, job->kcfo - 1, job->kcfo + 1 };
        for (int ki = 0; ki < 3 && best_pcoh < 0.70f; ki++) { /* (eps wraps near half a tone) */
            ar8030_tones_from_bins_5m(job->bins, avail, order[ki], job->S_best);
            best_pcoh = ar8030_pilot_score_5m(job->S_best, avail, rx->u_pilots, rx->u_signs, -1, best_dsoff);
            best_kcfo = order[ki];
        }
        if (job->from_bins) job->pcoh = best_pcoh;
        if (job->from_bins && best_pcoh >= 0.70f) {
            ar8030_pilot_drift_5m(job->S_best, avail, rx->u_pilots, rx->u_signs, -1, best_dsoff, &job->delay, &job->drift);
        }
    } else {
        if (n_out < 6000u) return;
        size_t best_start, best_end;
        if (!find_burst_span(job, n_out, &best_start, &best_end)) return;
        int n_cp_syms = (int)((best_end - best_start) / AR8030_SYM_5M) - 1;
        if (n_cp_syms > 20) n_cp_syms = 20;
        if (n_cp_syms < 6) return;
        size_t o_hi = best_start + AR8030_SYM_5M;
        if (o_hi + (size_t)n_cp_syms * AR8030_SYM_5M > best_end) {
            o_hi = best_end - (size_t)n_cp_syms * AR8030_SYM_5M;
        }
        best_o = cp_search(job, (int)best_start, (int)o_hi, n_cp_syms, &eps, &cp_coh);
        while (best_o >= (int)AR8030_SYM_5M &&
               (size_t)(best_o - (int)AR8030_SYM_5M) + 50u >= best_start) {
            best_o -= (int)AR8030_SYM_5M;
        }
        avail = (int)((n_out - (size_t)best_o) / AR8030_SYM_5M);
        if (avail > FPVOS_BURST_SYMS) avail = FPVOS_BURST_SYMS;
        if (avail < 8) return;
        ar8030_symbol_bins_5m(job->cf_buf, best_o, avail, eps, job->bins);

        /* Sweep the integer carrier offset in the L1 frame (tone_shift = -1). */
        static const int k_cfo_order[3] = { 0, -1, 1 };
        for (int ki = 0; ki < 3 && best_pcoh < 0.80f; ki++) {
            int dsoff = 0;
            ar8030_tones_from_bins_5m(job->bins, avail, k_cfo_order[ki], job->S_tmp);
            float pcoh = ar8030_find_pilot_lock_5m(job->S_tmp, avail, rx->u_pilots, rx->u_signs, -1, &dsoff);
            if (pcoh > best_pcoh) {
                best_pcoh = pcoh;
                best_kcfo = k_cfo_order[ki];
                best_dsoff = dsoff;
                memcpy(job->S_best, job->S_tmp, (size_t)avail * AR8030_TONES_5M * sizeof(ar8030_cf));
            }
        }
    }

    if (best_pcoh < 0.70f) {
        /* Unlocked on a strong-CP burst: probe stock RXDFE's +180 kHz-shifted baseband once. */
        if (job->try_alt && !job->used_alt && cp_coh >= 0.70) {
            job->used_alt = 1;
            job->nco_hz = 300062.5; /* stock RXDFE 0x0404 (+180 kHz DDC) */
            goto retry_nco;
        }
        return;
    }
    job->locked = 1;
    job->eps = eps;
    job->pcoh = best_pcoh;
    job->cp_coh = cp_coh;
    job->kcfo = best_kcfo;
    job->dsoff = best_dsoff;
    job->best_o = best_o;
    job->avail = avail;

    const int sym0_off = best_o - (best_dsoff + (int)AR8030_DL_HDR_SYMBOLS) * (int)AR8030_SYM_5M;
    const int n_sym = (int)AR8030_DL_SYMBOLS;
    if (sym0_off < 0 || (size_t)sym0_off + (size_t)n_sym * AR8030_SYM_5M > n_out) {
        partial_demod(rx, job);
        return;
    }
    job->full = 1;
    job->n_ds = (int)AR8030_DL_DATA_SYMBOLS;
    job->have[0] = job->have[1] = 1;

    const ar8030_cf *bins = job->bins;
    int s0 = (sym0_off - best_o) / (int)AR8030_SYM_5M;
    if (s0 >= 0 && s0 + n_sym <= avail) bins += (size_t)s0 * AR8030_FFT_5M;
    else ar8030_symbol_bins_5m(job->cf_buf, sym0_off, n_sym, eps, job->bins);

    const float noise[AR8030_MAX_ANT] = { ar8030_guard_noise_5m(bins, n_sym), 0, 0, 0 };
    const ar8030_cf *s_arr[AR8030_MAX_ANT] = { job->S_eq, NULL, NULL, NULL };
    float sure[AR8030_TONES_5M];

    /* The two header symbols name a faster rate; everything else is the base rate. */
    int win_sign = 1;
    ar8030_tones_from_bins_5m(bins, n_sym, best_kcfo - 1, job->S_eq);
    ar8030_mrc_equalize_5m(s_arr, noise, 1, job->Y_eq, sure);
    job->settled = settle_sign(job, SYM0_WIDE, job->Y_eq);
    int sel = ar8030_header_rate(job->Y_eq + AR8030_TONES_5M, job->settled, &win_sign);

    float sure_l1[AR8030_TONES_5M];
    const ar8030_cf *l1_arr[AR8030_MAX_ANT] = { gated ? job->S_best : job->S_eq, NULL, NULL, NULL };
    if (!gated) ar8030_tones_from_bins_5m(bins, n_sym, best_kcfo, job->S_eq);
    ar8030_mrc_equalize_5m(l1_arr, noise, 1, job->Y_l1, sure_l1);
    const int settled = settle_sign(job, SYM0_BASE, job->Y_l1);
    /* The rate is only 12 header bits: a noisy base-rate burst can look like a faster one, but
     * 1500 tones settle it. */
    int n_try = (sel >= 0) ? 4 : (int)AR8030_DL_DATA_SYMBOLS;
    for (;;) {
        int tested = 0;
        track_l1_5m(rx, n_try, job->Y_l1, job->all_l1);
        int differ = l1_differ(rx, job, n_try, &tested);
        int astray = (differ < tested - differ) ? differ : (tested - differ);
        if (tested == 0 || astray > tested / 4) break; /* not the base rate */
        if (n_try == (int)AR8030_DL_DATA_SYMBOLS) {
            job->kind = JOB_BASE;
            job->turned = differ > tested / 2;
            job->settled = settled;
            base_either_way(rx, job, sure_l1);
            return;
        }
        n_try = (int)AR8030_DL_DATA_SYMBOLS;
        sel = -1;
    }
    if (sel < 0) return;
    if (win_sign < 0) turn_over(job->Y_eq, (size_t)AR8030_DL_SYMBOLS * AR8030_TONES_5M);
    job->kind = JOB_WIDE;
    job->rate = (size_t)sel;
    const int bits = k_ldpc_mcs[sel] == 10 ? 6 : k_ldpc_mcs[sel] >= 6 ? 4 : 2;
    int doubtful[2];
    ar8030_demod_wide_5m(job->Y_eq, sure, rx->u_data, rx->u_pilots, rx->u_signs, bits, job->bb, job->ss, doubtful);
    for (int blk = 0; blk < 2; blk++) job->broken[blk] = ldpc_correct_block(rx, job, blk, (size_t)(FPVOS_BASE_CODED * bits));
}

/* Take over a demodulated burst: rhythm, statistics, payloads. Returns nonzero if it was one of the
 * air unit's. Called in the order the bursts arrived. */
static int burst_finish(fpvos_rx *rx, burst_job *job) {
    rx->stats.bursts_detected += (uint64_t)(job->detected != 0);
    if (job->from_words) {
        int right = 0; /* (a wrong symbol 0 can look like one of the two) */
        for (int blk = 0; blk < 2 && job->locked && job->kind != JOB_NONE; blk++) right |= job->broken[blk] < 2 * rx->words_tab[job->rate]->pairs;
        rx->words_lost = right ? 0u : rx->words_lost + 1u;
        if (rx->words_lost >= FPVOS_WORDS_LOST && !rx->search) rx->sym0_known = 0; /* another symbol 0? learn it, from the symbols */
    }
    if (job->used_alt) {
        rx->nco_fallback_tried = 1;
        rx->nco_hz = job->nco_hz;
    }
    if (!job->locked) return 0;

    rx->stats.bursts_locked++;
    rx->stats.peak_sum += (uint64_t)job->ddc.peak_mid;
    rx->stats.bursts_clipped += (uint64_t)(job->ddc.peak_mid >= 2047);
    rx->last_kcfo = job->kcfo;

    /* Update 122.88 MHz TDD rhythm tracker using burst energy onset
     * (data symbol 0 minus preamble + 3 header symbols = 2642 samples). */
    int ds0_off = job->best_o - job->dsoff * (int)AR8030_SYM_5M;
    double onset_off = (double)ds0_off - (double)AR8030_DL_DS0_FROM_ONSET_5M + (double)job->delay;
    if (job->gated) {
        const double cfo = (double)job->eps + (double)job->drift + job->kcfo;
        if (rx->cfo_n && fabs(cfo - rx->cfo) > 0.1) rx->cfo_n = 0u; /* another transmitter */
        rx->cfo += (cfo - rx->cfo) / (rx->cfo_n < 8u ? (double)++rx->cfo_n : 8.0);
        if (job->from_bins) rx->last_kcfo = (int)lround(cfo);
    }
    ar8030_ul_mode ul_mode = rx->cfg.mode_2m5 ? AR8030_UL_MODE_2M5 : AR8030_UL_MODE_5M;
    int64_t onset_tick = ar8030_burst_tick_from_sym0(job->tick, onset_off, ul_mode);
    (void)ar8030_rhythm_observe_u64(&rx->rhythm, onset_tick);
    rx->stats.rhythm_locked = rx->rhythm.locked;
    rx->stats.cycle_us      = rx->rhythm.cycle_ticks / AR8030_S2_TICKS_PER_US;
    rx->stats.rms_us        = rx->rhythm.rms_us;

    int beacon_ok = 0;
    int mac_cnt = 0;
    int burst_mcs = -1;

    if (job->kind != JOB_NONE) {
        const int base = job->kind == JOB_BASE, right = decode_burst(rx, job, &mac_cnt);
        burst_mcs = base ? 0 : k_ldpc_mcs[job->rate];
        beacon_ok = base && right > 0;
        rx->stats.beacons_ok += (uint64_t)(base ? right : 0);
        if ((beacon_ok || mac_cnt > 0) && job->full && !job->from_words) learn_sym0(rx, job, base ? SYM0_BASE : SYM0_WIDE, base ? job->Y_l1 : job->Y_eq);
    }

    if ((beacon_ok || mac_cnt > 0) && job->gated && !job->from_words) learn_signs(rx, job);

    if (rx->cfg.on_burst) {
        fpvos_rx_burst_info info;
        memset(&info, 0, sizeof info);
        info.seq           = job->seq;
        info.bb28          = ar8030_ticks_to_bb28(onset_tick);
        info.onset_tick64  = onset_tick;
        info.cp_coh        = (float)job->cp_coh;
        info.pcoh          = job->pcoh;
        info.eps           = job->eps;
        info.k_cfo         = job->kcfo;
        info.ds_off        = job->dsoff;
        info.n_syms        = job->n_ds;
        info.rhythm_locked = rx->rhythm.locked;
        info.cycle_us      = rx->stats.cycle_us;
        info.rms_us        = rx->stats.rms_us;
        info.beacon_ok     = beacon_ok;
        info.mac_pkts      = mac_cnt;
        info.mcs           = burst_mcs;
        rx->cfg.on_burst(&info, rx->cfg.cb_ctx);
    }
    return 1;
}

static void burst_prepare(fpvos_rx *rx, burst_job *job, int gated) {
    job->n_in    = rx->burst_len;
    job->gated   = gated;
    job->tick    = rx->burst_tick122;
    job->seq     = rx->burst_seq;
    job->nco_hz  = rx->nco_hz;
    job->kcfo    = gated && rx->bins_open ? 1 : rx->last_kcfo; /* (bins_manage()) */
    job->resampled = rx->resampled;
    job->from_bins = gated && rx->bins_open;
    job->from_words = job->from_bins && rx->bins_words;
    memcpy(job->sym0, rx->sym0, sizeof job->sym0);
    memcpy(job->sym0_ok, rx->sym0_ok, sizeof job->sym0_ok);
    job->try_alt = !gated && !rx->resampled && !rx->cfg.offset_override && !rx->cfg.mode_2m5 &&
                   !rx->nco_fallback_tried && rx->stats.bursts_locked == 0u;
}

static void *burst_worker(void *arg) {
    fpvos_rx *rx = (fpvos_rx *)arg;
#ifdef __linux__ /* there a thread has its own */
    if (rx->cfg.worker_nice) (void)setpriority(PRIO_PROCESS, 0, rx->cfg.worker_nice);
#endif
    pthread_mutex_lock(&rx->job_mu);
    for (;;) {
        while (rx->job_next == rx->job_head && !rx->job_quit) pthread_cond_wait(&rx->job_cv, &rx->job_mu);
        if (rx->job_next == rx->job_head) break;
        burst_job *job = &rx->jobs[rx->job_next++ % FPVOS_JOBS];
        pthread_mutex_unlock(&rx->job_mu);
        burst_demod(rx, job);
        pthread_mutex_lock(&rx->job_mu);
        job->done = 1;
        pthread_cond_signal(&rx->done_cv);
    }
    pthread_mutex_unlock(&rx->job_mu);
    return NULL;
}

/* Finish demodulated bursts in order; wait until at most `left` are still in flight. */
static void jobs_reap(fpvos_rx *rx, unsigned left) {
    while (rx->job_tail != rx->job_head) {
        burst_job *job = &rx->jobs[rx->job_tail % FPVOS_JOBS];
        pthread_mutex_lock(&rx->job_mu);
        while (!job->done && rx->job_head - rx->job_tail > left) pthread_cond_wait(&rx->done_cv, &rx->job_mu);
        int done = job->done;
        pthread_mutex_unlock(&rx->job_mu);
        if (!done) return;
        if (burst_finish(rx, job)) rx->gate_miss = 0u;
        else rx->gate_miss++;
        rx->job_tail++;
    }
}

/* The burst in cur->iq is complete: demodulate it, here or (on the rhythm) in a worker. */
static int dispatch_burst(fpvos_rx *rx, int gated) {
    burst_job *job = rx->cur;
    burst_prepare(rx, job, gated);
    rx->burst_len = 0u;
    rx->in_burst = 0;
    rx->quiet_blks = 0;

    size_t min_in = rx->cfg.mode_2m5 ? (30u * rx->per_sub) : (18u * rx->per_sub);
    if (job->n_in < min_in) return 0;

    if (!gated || rx->n_workers == 0 || job->from_words) { /* the last is no work */
        jobs_reap(rx, 0u);
        burst_demod(rx, job);
        int ours = burst_finish(rx, job);
        if (gated) rx->gate_miss = ours ? 0u : rx->gate_miss + 1u;
        return ours;
    }
    pthread_mutex_lock(&rx->job_mu);
    job->done = 0;
    rx->job_head++;
    pthread_cond_signal(&rx->job_cv);
    pthread_mutex_unlock(&rx->job_mu);
    jobs_reap(rx, FPVOS_JOBS - 1u); /* the next one to fill must be free */
    rx->cur = &rx->jobs[rx->job_head % FPVOS_JOBS];
    return 0;
}

static void reset_burst_accum(fpvos_rx *rx) {
    rx->in_burst = 0;
    rx->quiet_blks = 0;
    rx->burst_len = 0u;
    rx->have_preroll = 0;
}

static int64_t gate_window(const fpvos_rx *rx) { /* in samples */
    return (int64_t)FPVOS_GATE_WINDOW_US * (int64_t)rx->per_slot / 1000;
}

static int64_t sample_ticks(const fpvos_rx *rx, int64_t n) {
    return llround((double)n * (double)GRID_SLOT / (double)rx->per_slot);
}

/* First expected burst window starting at or after `from`. */
static int64_t gate_window_after(const fpvos_rx *rx, int64_t from) {
    const ar8030_rhythm_tracker *rt = &rx->rhythm;
    double base = (double)rt->t_anchor + rt->intercept - FPVOS_GATE_LEAD_US * AR8030_S2_TICKS_PER_US;
    double k = ceil(((double)from - base) / rt->cycle_ticks);
    int64_t t = (int64_t)llround(base + rt->cycle_ticks * k);
    return t;
}

/* Decode the current window, unless too little of it arrived. */
static void gate_close(fpvos_rx *rx) {
    const size_t win = (size_t)gate_window(rx);
    rx->gate_open = 0;
    rx->gate_next = rx->gate_tick + GATE_TICKS;
    if (rx->gate_filled * 4u < win * 3u) {
        rx->stats.bursts_missing++;
        return;
    }
    rx->burst_len = win;
    rx->burst_tick122 = rx->gate_tick;
    rx->burst_seq = rx->last_seq;
    (void)dispatch_burst(rx, 1);
    if (rx->gate_miss >= FPVOS_GATE_MISSES) {
        jobs_reap(rx, 0u);
        rx->gate_on = 0;
        reset_burst_accum(rx);
    }
}

static void copy_less_dc(ar8030_ci16 *restrict out, const ar8030_ci16 *restrict in, size_t n, int dc_i, int dc_q) {
    if (dc_i <= 2 && dc_i >= -2 && dc_q <= 2 && dc_q >= -2) {
        memcpy(out, in, n * sizeof *out);
        return;
    }
    for (size_t k = 0u; k < n; k++) {
        int ii = in[k].i - dc_i, qq = in[k].q - dc_q;
        out[k].i = (int16_t)(ii > 32767 ? 32767 : (ii < -32768 ? -32768 : ii));
        out[k].q = (int16_t)(qq > 32767 ? 32767 : (qq < -32768 ? -32768 : qq));
    }
}

/* Copy the parts of a slot that fall into the expected burst windows; decode each window once the
 * slots have moved past its end. Slots the radio never delivered stay zero (erased symbols). */
static void gate_slot(fpvos_rx *rx, const ar8030_ci16 *iq, int dc_i, int dc_q, int64_t start, int fresh) {
    const int64_t n_slot = (int64_t)rx->per_slot, win = gate_window(rx);
    for (;;) {
        if (!rx->gate_open) {
            int64_t from = rx->gate_next > start - GATE_TICKS ? rx->gate_next : start - GATE_TICKS + 8;
            int64_t due = gate_window_after(rx, from) - start;
            if (due >= GRID_SLOT) return;
            due = due >= 0 ? due * n_slot / GRID_SLOT : -((-due * n_slot + GRID_SLOT - 1) / GRID_SLOT);
            rx->gate_tick = start + sample_ticks(rx, due); /* on this slot's samples */
            rx->cur->rot0 = (int)(((due % AR8030_SLOT_PHASES) + AR8030_SLOT_PHASES) % AR8030_SLOT_PHASES);
            memset(rx->cur->iq, 0, (size_t)win * sizeof(ar8030_ci16));
            rx->gate_open = 1;
            rx->gate_filled = 0u;
        }
        const int64_t first = llround((double)(rx->gate_tick - start) * (double)n_slot / (double)GRID_SLOT);
        const int64_t lo = first > 0 ? first : 0, hi = first + win < n_slot ? first + win : n_slot;
        if (fresh && hi > lo) {
            copy_less_dc(rx->cur->iq + (lo - first), iq + lo, (size_t)(hi - lo), dc_i, dc_q);
            rx->gate_filled += (size_t)(hi - lo);
        }
        if (first + win > n_slot) return; /* the rest is in the next slot */

        gate_close(rx);
        if (!rx->gate_on) return;
    }
}

/* Bins mode: the burst is complete, or its slots are over. */
static void bins_close(fpvos_rx *rx) {
    if (rx->bins_have < AR8030_DL_SYMBOLS * 3u / 4u) {
        rx->stats.bursts_missing++;
    } else {
        rx->burst_len = (size_t)gate_window(rx);
        rx->burst_tick122 = rx->gate_tick;
        rx->burst_seq = rx->last_seq;
        (void)dispatch_burst(rx, 1); /* reads bins_open */
    }
    rx->bins_open = 0;
    if (rx->gate_miss >= FPVOS_GATE_MISSES) {
        jobs_reap(rx, 0u);
        rx->gate_on = 0;
        reset_burst_accum(rx);
    }
}

static int window_place(int pos, int s) {
    return ((pos + s * (int)AR8030_SYM_5M) % AR8030_SLOT_PHASES + AR8030_SLOT_PHASES) % AR8030_SLOT_PHASES;
}

/* Both return a symbol's mean power, summed over its bins. */
static double bins_take(burst_job *job, const ar8030_ci16 *v, int pos, unsigned k0, unsigned count) {
    double power = 0.0;
    for (unsigned n = 0u; n < count; n++) {
        const int s = (int)(k0 + n), at = s * (int)AR8030_SYM_5M + (int)(AR8030_CP_5M / 2u);
        /* The table starts anew with each symbol: the phase it leaves */
        const double a = -2.0 * FIQ_PI * (double)job->eps_in * (at - window_place(pos, s)) / AR8030_FFT_5M;
        const float c = (float)(AR8030_BINS_SCALE * cos(a)), i = (float)(AR8030_BINS_SCALE * sin(a));
        ar8030_cf *o = job->bins + (size_t)s * AR8030_FFT_5M;
        float sum = 0.0f;
        for (int k = 0; k < (int)AR8030_FFT_5M; k++) {
            const float re = (float)v[k].i, im = (float)v[k].q;
            o[k].re = re * c - im * i;
            o[k].im = re * i + im * c;
            sum += re * re + im * im;
        }
        power += (double)sum;
        v += AR8030_FFT_5M;
    }
    return power / count;
}

static double numbers_take(fpvos_rx *rx, burst_job *job, const uint8_t *in, int pos, unsigned k0, unsigned count) {
    uint32_t num[FPVOS_NUM_BYTES / 4];
    memcpy(num, in, sizeof num);
    fpvos_burst_add(&job->nums, num, k0, count, (uint32_t)window_place(pos, (int)k0));
    const uint8_t *w = in + FPVOS_WORDS_AT;
    const uint32_t half = rd_le32(w + 4u), last = 2u + AR8030_HALF_SYMS * (half + 1u);
    if (rd_le32(w) - 1u < FPVOS_WORDS_RATES && half < 2u && last >= k0 && last < k0 + count) {
        job->dsp_words[half].rate = rd_le32(w);
        for (unsigned p = 0u; p < AR8030_PAIRS_MAX; p++) {
            job->dsp_words[half].failing[p] = rd_le32(w + 4u * (FPVOS_WORDS_FAILS + p));
            rx->stats.passes += rd_le32(w + 4u * (FPVOS_WORDS_TOOK + p));
        }
        rx->stats.halves++;
        memcpy(job->dsp_words[half].bits, w + FPVOS_WORDS_HEAD, sizeof job->dsp_words[half].bits);
    }
    if (k0 > 2u || k0 + count < 3u) return 0.0;
    /* (the DSP's estimate: 2.7 times a tone of mean size) */
    return 32768.0 * num[FPVOS_NUM_POWER] * pow(0.25, (double)(int32_t)num[FPVOS_NUM_UP]) / (2.7 * 2.7);
}

/* A slot of symbols, or of what the DSP found in them: put the burst together, as if its samples had been turned and transformed here.
 * `start`: the tick of the slot's first resampled sample. */
static void bins_slot(fpvos_rx *rx, const uint8_t *slot, int64_t start, int words) {
    const uint8_t *step = slot + (words ? S2_FIQ_WORDS_OFF : S2_FIQ_BINS_OFF);
    const int pos = (int)(int32_t)rd_le32(step);
    const uint32_t what = rd_le32(step + 4u);
    const unsigned k0 = what & 0xffu, count = (what >> 8) & 0xffu, burst = what >> 16;
    rx->bins_live = 1;
    rx->bins_silent = 0u;
    rx->gate_open = 0;
    if (rx->bins_open && (burst != rx->bins_burst || words != rx->bins_words)) bins_close(rx);
    if (count && rx->bins_have && burst != rx->bins_burst && ((burst - rx->bins_burst) & 0xffffu) != 1u) {
        rx->stats.bursts_missing += ((burst - rx->bins_burst) & 0xffffu) - 1u;
    }
    if (rx->search && !rx->gate_on) { /* it has found them */
        rx->gate_on = 1;
        rx->gate_miss = 0u;
        reset_burst_accum(rx);
    }
    if (!rx->gate_on || count == 0u) return;
    if (k0 + count > AR8030_DL_SYMBOLS || count > FPVOS_BINS_MAX) return;
    burst_job *job = rx->cur;
    if (!rx->bins_open) {
        if (!words) memset(job->bins, 0, (size_t)AR8030_DL_SYMBOLS * AR8030_FFT_5M * sizeof *job->bins);
        job->nums.got = 0u;
        job->dsp_words[0].rate = job->dsp_words[1].rate = 0u;
        job->step = (int32_t)rd_le32(step + 8u);
        job->eps_in = (float)job->step / (float)FPVOS_STEP_TONE;
        job->ddc.peak_mid = 0;
        rx->gate_tick = start + sample_ticks(rx, pos - (int)(AR8030_CP_5M / 2u) - FPVOS_GATE_SYM0);
        rx->gate_next = rx->gate_tick + GATE_TICKS;
        rx->bins_open = 1;
        rx->bins_words = words;
        rx->bins_have = 0u;
        rx->bins_burst = burst;
    }
    const double power = words ? numbers_take(rx, job, slot + 64u, pos, k0, count)
                               : bins_take(job, (const ar8030_ci16 *)(const void *)(slot + 64u), pos, k0, count);
    /* Without the samples: a burst's largest ones are some 3 times their mean */
    const int peak = (int)(3.0 * AR8030_BINS_SCALE * sqrt(0.5 * power) / AR8030_FFT_5M);
    if (peak > job->ddc.peak_mid) job->ddc.peak_mid = peak;
    if (peak > rx->stats.peak_iq) rx->stats.peak_iq = peak;
    rx->bins_have += count;
    if (k0 + count == AR8030_DL_SYMBOLS) bins_close(rx);
}

int fpvos_rx_searches(const fpvos_rx *rx) { return rx->search; }

static void search_manage(fpvos_rx *rx, int samples);
int fpvos_rx_use_search(fpvos_rx *rx, int on) {
    if (!rx) return 0;
    rx->search = on && rx->maps_at && rx->sym0_seen == 3u;
    rx->search_wait = 0u;
    if (rx->search && rx->bins_live) search_manage(rx, 1); /* the DSP sends data bits already, but where the host told it */
    return rx->search;
}

void fpvos_rx_use_air(fpvos_rx *rx, uint8_t id) {
    uint8_t u[FPVOS_BURST_PERIOD], v[FPVOS_BURST_PERIOD];
    int8_t sign[2][AR8030_TONES_5M];
    if (!rx) return;
    fpvos_burst_seq(u, v);
    for (int i = 0; i < 2; i++)
        for (int t = 0; t < (int)AR8030_TONES_5M; t++) sign[i][t] = (int8_t)fpvos_burst_sym0(u, v, 1, i ? 0 : id, t);
    rx->sym0_known = 1;
    rx->words_lost = 0u;
    if (rx->sym0_seen == 3u && !memcmp(rx->sym0_sign, sign, sizeof sign)) return;
    memcpy(rx->sym0_sign, sign, sizeof sign);
    rx->sym0_last = 0;
    rx->sym0_seen = 3u;
    rx->sym0_ver++;
    rx->search_wait = 0u;
    if (rx->search && rx->bins_live) search_manage(rx, 1); /* it searches with another one's */
}

/* The modem searches: it gets the tables, and no positions. `samples`: it does not search yet, it still sends samples. */
static void search_manage(fpvos_rx *rx, int samples) {
    if (rx->search_wait) rx->search_wait -= samples != 0;
    else if (samples) {
        rx->order_words = 1;
        rx->order_step = rx->cfo_n ? (int32_t)lround((rx->cfo - 1.0) * FPVOS_STEP_TONE) : 0;
        rx->order_ver = rx->sym0_ver;
        rx->want_turn = 1;
        rx->want_plan = 0;
        rx->search_wait = 100u; /* again if it does not follow */
    }
}

/* Tell the DSP where the symbols are, or to go back to samples. `start` as above, of slot `seq`. */
static void bins_manage(fpvos_rx *rx, uint32_t seq, int64_t start) {
    rx->bins_since++;
    if (!rx->bins_wanted || !rx->gate_on || !rx->rhythm.locked) {
        if (rx->bins_ordered || (rx->bins_live && rx->bins_since >= FPVOS_BINS_REORDER)) {
            rx->want_turn = 0;
            rx->want_plan = 1;
            rx->plan_seq = 0u;
            rx->plan_at = 0;
            rx->bins_ordered = 0;
            rx->bins_since = 0u;
        }
        return;
    }
    if (rx->cfo_n < FPVOS_BINS_CFO_BURSTS || rx->bins_open) return;
    const int words = rx->bins_wanted == FPVOS_RX_WORDS && rx->maps_at && rx->sym0_known;
    /* The faster rates' tones are one off the base rate's: the table takes them to their places, what is left is one tone */
    const int32_t step = (int32_t)lround((rx->cfo - 1.0) * FPVOS_STEP_TONE);
    if (!rx->bins_ordered || words != rx->order_words || (words && rx->sym0_ver != rx->order_ver) ||
        (!words && abs(step - rx->order_step) > FPVOS_TRACK_TOL)) {
        rx->order_words = words;
        rx->order_ver = rx->sym0_ver;
        rx->order_step = step;
        rx->want_turn = 1;
    } else if (rx->gate_miss >= 2u ? rx->bins_since < FPVOS_BINS_REORDER / 4u : words || rx->bins_since < FPVOS_BINS_REORDER) {
        return;
    }
    const double at = (double)(gate_window_after(rx, start) - start) * AR8030_SLOT_OUT / (double)GRID_SLOT;
    rx->plan_seq = seq;
    rx->plan_at = (int32_t)lround((double)FPVOS_BINS_ONE * (at + FPVOS_GATE_SYM0 + (double)(AR8030_CP_5M / 2u)));
    rx->want_plan = 1;
    rx->bins_ordered = 1;
    rx->bins_since = 0u;
}

void fpvos_rx_use_bins(fpvos_rx *rx, int how) {
    if (!rx) return;
    rx->bins_wanted = fpvos_rx_takes_resampled(rx) ? how : FPVOS_RX_SAMPLES;
    rx->search_wait = 0u;
}

void fpvos_rx_maps(const fpvos_rx *rx, uint32_t out[FPVOS_MAPS_WORDS]) {
    size_t n = 0u;
    for (size_t r = 0u; r < FPVOS_LDPC_SETS; r++) {
        const ar8030_words_tab *w = rx->words_tab[r];
        const size_t words = (size_t)(w->pairs + w->twice) * AR8030_PAIR_IDX;
        memcpy(out + n, w->idx, words * 4u);
        n += words;
    }
}

void fpvos_rx_use_maps(fpvos_rx *rx, uint32_t at) {
    if (rx) rx->maps_at = at;
}

int fpvos_rx_next_order(fpvos_rx *rx, fpvos_rx_order *o) {
    if (!rx || !o) return 0;
    memset(o, 0, offsetof(fpvos_rx_order, data));
    if (rx->want_turn) {
        rx->want_turn = 0;
        o->op = S2_DUPLEX_OP_TURN;
        o->a1 = o->len = (uint32_t)sizeof o->data;
        memset(o->data, 0, sizeof o->data);
        o->data[FPVOS_ORDER_WORDS_ON] = (uint32_t)rx->order_words | (rx->search ? FPVOS_ORDER_SEEK : 0u);
        o->data[FPVOS_ORDER_PERIOD] = (uint32_t)lround(rx->rhythm.cycle_ticks * AR8030_SLOT_OUT * FPVOS_BINS_ONE / (double)GRID_SLOT);
        o->data[FPVOS_ORDER_STEP] = (uint32_t)rx->order_step;
        if (rx->order_words) {
            uint32_t *tab = &o->data[FPVOS_ORDER_TAB];
            tab[0] = rx->maps_at;
            for (int m = 0; m < FPVOS_MARKS; m++) {
                tab[FPVOS_TAB_MARKS - FPVOS_TAB_MAPS + m] = ar8030_rate_marks[m].at * 4u | (~(uint32_t)ar8030_rate_marks[m].positive & ((1u << FPVOS_WORDS_WIDE) - 1u)) << 16;
            }
            for (int i = 0; i < 2; i++) { /* (the same twice if there was only one so far) */
                const int8_t *sign = rx->sym0_sign[rx->sym0_seen >> i & 1 ? i : rx->sym0_last];
                ar8030_sym0_words(sign, &tab[FPVOS_TAB_SYM0 - FPVOS_TAB_MAPS + i * (int)AR8030_TONES_5M]);
            }
        }
        return 1;
    }
    if (rx->want_plan) {
        rx->want_plan = 0;
        o->op = S2_DUPLEX_OP_BINS;
        o->a0 = rx->plan_seq;
        o->a1 = (uint32_t)rx->plan_at;
        return 1;
    }
    return 0;
}

/* Samples resampled by the DSP, or not. What was collected at the other rate is of no use. */
static void set_rate(fpvos_rx *rx, int resampled) {
    rx->resampled = resampled;
    rx->per_slot = resampled ? AR8030_SLOT_OUT : FIQ_SAMPLES_PER_SLOT;
    rx->per_sub = rx->per_slot / FIQ_SUBBLKS_PER_SLOT;
    rx->gate_open = 0;
    rx->noise_init = 0;
    rx->bank_cnt = 0;
    reset_burst_accum(rx);
}

/* A slot from the DSP into time order (`done`), or a raw one resampled here first. */
static const ar8030_ci16 *unpack_resampled(fpvos_rx *rx, const ar8030_ci16 *in, int done) {
    enum { P = AR8030_SLOT_PHASES, N = AR8030_SLOT_LANES };
    if (!done) {
        memset(rx->raw_hist, 0, AR8030_SLOT_HIST * sizeof *rx->raw_hist);
        memcpy(rx->raw_hist + AR8030_SLOT_HIST, in, AR8030_SLOT_IN * sizeof *in);
        ar8030_slot_ddc_run(&rx->sddc, rx->raw_hist + AR8030_SLOT_HIST, rx->packed);
        in = rx->packed;
    }
    for (int t = 0; t < AR8030_SLOT_OUT; t += P * N) {
        for (int n = 0; n < N; n++) {
            for (int p = 0; p < P; p++) rx->ordered[t + n * P + p] = in[t + p * N + n];
        }
    }
    return rx->ordered;
}

static void job_free(burst_job *j) {
    ar8030_ddc_free(&j->ddc);
    void *p[] = { j->iq, j->cf_buf, j->pw_buf, j->cp_sum, j->bins, j->S_tmp, j->S_best, j->S_eq, j->Y_eq,
                  j->Y_l1, j->all_l1, j->bb[0], j->bb[1], j->ss[0], j->ss[1] };
    for (size_t i = 0u; i < sizeof p / sizeof p[0]; i++) free(p[i]);
}

static int job_init(burst_job *j, int up, int down, int narrow) {
    const size_t soft = (size_t)12 * AR8030_WIDE_DATA_TONES * 6u;
    const size_t sym = AR8030_TONES_5M * sizeof(ar8030_cf);
    if (ar8030_ddc_init(&j->ddc, up, down, narrow ? 96 : 48) != 0) return -1;
    j->cf_cap = (size_t)(((uint64_t)FIQ_MAX_BURST_SAMPLES * (uint64_t)up) / (uint64_t)down) + 128u;
    j->iq     = malloc(FIQ_MAX_BURST_SAMPLES * sizeof(ar8030_ci16));
    j->cf_buf = calloc(j->cf_cap, sizeof(ar8030_cf));
    j->pw_buf = calloc(j->cf_cap, sizeof(double));
    j->cp_sum = calloc(3u * j->cf_cap, sizeof(double));
    j->bins   = calloc((size_t)FPVOS_BURST_SYMS * AR8030_FFT_5M, sizeof(ar8030_cf));
    j->S_tmp  = calloc(FPVOS_BURST_SYMS, sym);
    j->S_best = calloc(FPVOS_BURST_SYMS, sym);
    j->S_eq   = calloc(AR8030_DL_SYMBOLS, sym);
    j->Y_eq   = calloc(AR8030_DL_SYMBOLS, sym);
    j->Y_l1   = calloc(AR8030_DL_SYMBOLS, sym);
    j->all_l1 = calloc(AR8030_DL_DATA_SYMBOLS, sym);
    int ok = j->iq && j->cf_buf && j->pw_buf && j->cp_sum && j->bins && j->S_tmp && j->S_best &&
             j->S_eq && j->Y_eq && j->Y_l1 && j->all_l1;
    for (int b = 0; b < 2; b++) {
        j->bb[b] = calloc(soft / 8u, 1u);
        j->ss[b] = calloc(soft, 1u);
        ok = ok && j->bb[b] && j->ss[b];
    }
    return ok ? 0 : -1;
}

fpvos_rx *fpvos_rx_create(const fpvos_rx_config *cfg) {
    if (!cfg) return NULL;
    fpvos_rx *rx = calloc(1u, sizeof(*rx));
    if (!rx) return NULL;
    fpvos_order_init(&rx->order);
    pthread_mutex_init(&rx->job_mu, NULL);
    pthread_cond_init(&rx->job_cv, NULL);
    pthread_cond_init(&rx->done_cv, NULL);
    rx->cfg = *cfg;
    rx->stats.bb_dt_min_us = 1e9;
    rx->stats.bb_dt_max_us = 0.0;

    int up = 35;
    int down = cfg->mode_2m5 ? 192 : 96;
    rx->fs_out = 15.36e6 * (double)up / (double)down;
    ar8030_slot_ddc_init(&rx->sddc);
    set_rate(rx, 0);
    rx->nco_hz = cfg->offset_override ? cfg->offset_hz : (cfg->mode_2m5 ? 240000.0 : 480062.5);

    ar8030_gen_pilots_5m(rx->u_pilots, rx->u_signs, NULL);
    data_tones_init(rx);
    if (cfg->mode_2m5) {
        ar8030_rhythm_init(&rx->rhythm, 11267.8, 6596.0, 0.0);
    } else {
        ar8030_rhythm_init(&rx->rhythm, 0.0, 0.0, 0.0);
    }

    if (ar8030_stream_init(&rx->vstream, cfg->on_au, cfg->on_damage, cfg->cb_ctx) == 0) {
        rx->vstream_ok = 1;
        rx->vstream.on_strip = cfg->on_strip;
    }
    ar8030_osd_init(&rx->osd);
    rx->osd.on_msp = cfg->on_msp;
    rx->osd.msp_ctx = cfg->cb_ctx;

    int ok = 1;
    for (size_t r = 0u; r < FPVOS_LDPC_SETS; r++) ok = ldpc_set_make(rx, r) == 0 && ok;
    for (unsigned i = 0u; i < FPVOS_JOBS; i++) ok = job_init(&rx->jobs[i], up, down, cfg->mode_2m5) == 0 && ok;
    rx->cur = &rx->jobs[0];
    if (!ok) {
        fpvos_rx_destroy(rx);
        return NULL;
    }
    for (int i = 0; i < cfg->workers && i < FPVOS_MAX_WORKERS; i++) {
        if (pthread_create(&rx->workers[i], NULL, burst_worker, rx) != 0) break;
        rx->n_workers++;
    }
    return rx;
}

void fpvos_rx_destroy(fpvos_rx *rx) {
    if (!rx) return;
    pthread_mutex_lock(&rx->job_mu);
    rx->job_quit = 1;
    pthread_cond_broadcast(&rx->job_cv);
    pthread_mutex_unlock(&rx->job_mu);
    for (int i = 0; i < rx->n_workers; i++) pthread_join(rx->workers[i], NULL);
    pthread_cond_destroy(&rx->done_cv);
    pthread_cond_destroy(&rx->job_cv);
    pthread_mutex_destroy(&rx->job_mu);
    for (unsigned i = 0u; i < FPVOS_JOBS; i++) job_free(&rx->jobs[i]);
    for (size_t r = 0u; r < FPVOS_LDPC_SETS; r++) {
        ar8030_ldpc_map_free(&rx->ldpc_map[r]);
        free(rx->ldpc_flip[r]);
        free(rx->words_tab[r]);
    }
    if (rx->vstream_ok) ar8030_stream_free(&rx->vstream);
    free(rx);
}

int64_t fpvos_rx_host_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000 + (int64_t)ts.tv_nsec;
}

/* Host time since the last valid slot, in 122.88 MHz ticks. */
static int64_t ticks_since_slot(const fpvos_rx *rx, int64_t now_ns) {
    return (int64_t)((double)(now_ns - rx->last_host_ns) * 0.12288);
}

int fpvos_rx_unwrap_now(const fpvos_rx *rx, uint32_t lin, int64_t *tick64) {
    if (!rx || !tick64 || !rx->have_seq) return -1;
    *tick64 = ar8030_unwrap_lin(lin, rx->last_tick122, ticks_since_slot(rx, fpvos_rx_host_ns()));
    return 0;
}

#define GRID_TOL   2500        /* ~20 us */

/* Place a slot stamped `stamp` (tick after its last sample) on the slot grid. Returns the slots
 * advanced since the last one (1: the samples continue), or 0 if this one is off the grid: the radio
 * restarted its capture part-way (after a stall) and the samples' time is unknown. */
static int64_t grid_place(fpvos_rx *rx, int64_t stamp, int64_t *start) {
    int64_t at = stamp - GRID_SLOT;
    if (!rx->grid_ok) {
        rx->grid_ok = 1;
        rx->grid_tick = at;
        *start = at;
        return 2;
    }
    int64_t d = at - rx->grid_tick;
    int64_t n = (d + GRID_SLOT / 2) / GRID_SLOT;
    int64_t r = d - n * GRID_SLOT;
    if (n < 1 || r > GRID_TOL || r < -GRID_TOL) {
        if (++rx->grid_off < 4) return 0;
        rx->grid_off = 0; /* a new grid (the radio was retuned, say) */
        rx->grid_tick = at;
        *start = at;
        return 2;
    }
    rx->grid_off = 0;
    rx->grid_tick += n * GRID_SLOT;
    /* Latency only ever delays a stamp: follow early ones quickly, late ones slowly, and never move
     * the grid inside a burst. */
    if (!rx->gate_open && !rx->in_burst && !rx->bins_open) rx->grid_tick += (r < 0) ? r / 4 : r / 64;
    *start = rx->grid_tick;
    return n;
}

int fpvos_rx_push_slot(fpvos_rx *rx, const uint8_t slot[S2_FIQ_SLOT_BYTES]) {
    return fpvos_rx_push_slot_at(rx, slot, fpvos_rx_host_ns());
}

int fpvos_rx_push_slot_at(fpvos_rx *rx, const uint8_t slot[S2_FIQ_SLOT_BYTES], int64_t now_ns) {
    if (!rx || !slot) return -1;

    uint32_t seq_head = rd_le32(slot + 0u);
    uint32_t magic    = rd_le32(slot + 4u);
    uint32_t seq      = rd_le32(slot + 8u);
    uint32_t bb28     = rd_le32(slot + 12u);
    uint32_t pay_len  = rd_le32(slot + 28u);
    uint32_t seq_tail = rd_le32(slot + (S2_FIQ_SLOT_BYTES - 4u));

    if (magic != S2_FIQ_MAGIC || seq_head == 0u || seq_head != seq ||
        seq_tail != seq || (pay_len != S2_FIQ_PAYLOAD_BYTES &&
                            ((pay_len != S2_FIQ_DDC_BYTES && pay_len != S2_FIQ_RAW2_BYTES && pay_len != S2_FIQ_BINS_BYTES && pay_len != S2_FIQ_WORDS_BYTES &&
                              pay_len != S2_FIQ_SEEK_BYTES && pay_len != S2_FIQ_BURST_BYTES) || rx->cfg.mode_2m5))) {
        rx->stats.slots_bad++;
        reset_burst_accum(rx);
        return -1;
    }

    int64_t slot_tick122 = 0;
    if (!rx->have_seq) {
        slot_tick122 = (int64_t)ar8030_bb28_to_ticks(bb28);
        rx->have_seq = 1;
    } else {
        int32_t dseq = (int32_t)(seq - rx->last_seq);
        int32_t dticks = ar8030_bb28_diff_ticks(bb28, rx->last_bb28);
        slot_tick122 = rx->last_tick122 + (int64_t)dticks;
        if (dseq == 1) {
            double dt_us = (double)dticks / AR8030_S2_TICKS_PER_US;
            if (dt_us < rx->stats.bb_dt_min_us) rx->stats.bb_dt_min_us = dt_us;
            if (dt_us > rx->stats.bb_dt_max_us) rx->stats.bb_dt_max_us = dt_us;
            rx->stats.bb_dt_sum_us += dt_us;
            rx->stats.bb_dt_count++;
        } else {
            /* The baseband timer wraps every 1.024 s and the stream can pause for longer (between
             * stream blocks): count the missed wraps on the host clock. */
            slot_tick122 = ar8030_unwrap_lin(ar8030_bb28_to_ticks(bb28), rx->last_tick122,
                                             ticks_since_slot(rx, now_ns));
            if (dseq > 1) rx->stats.slots_dropped += (uint64_t)(dseq - 1);
            reset_burst_accum(rx);
        }
    }
    rx->last_seq     = seq;
    rx->last_bb28    = bb28;
    rx->last_tick122 = slot_tick122;
    rx->last_host_ns = now_ns;
    rx->stats.slots_ok++;

    if (pay_len == S2_FIQ_BURST_BYTES) {
        if (!rx->wide) jobs_reap(rx, 0u), reset_burst_accum(rx); /* what came before goes first */
        rx->wide = 1;
        wide_slot(rx, slot);
        return 0;
    }
    rx->wide = 0;
    if (pay_len == S2_FIQ_SEEK_BYTES) { /* the modem looks for the air unit: nothing in it for us */
        rx->stats.slots_seek++;
        rx->bins_live = 1;
        return 0;
    }
    if (pay_len == S2_FIQ_BINS_BYTES || pay_len == S2_FIQ_WORDS_BYTES) {
        const int words = pay_len == S2_FIQ_WORDS_BYTES;
        int64_t at = 0;
        rx->stats.slots_words += (uint64_t)words;
        rx->stats.slots_fresh++;
        rx->stats.slots_bins++;
        if (!rx->resampled) set_rate(rx, 1);
        jobs_reap(rx, FPVOS_JOBS);
        if (grid_place(rx, slot_tick122, &at) == 0) return 0;
        at -= AR8030_SLOT_DELAY_TICKS;
        bins_slot(rx, slot, at, words);
        if (rx->search) search_manage(rx, 0);
        else bins_manage(rx, seq, at);
        return 0;
    }

    /* Track per-bank sample freshness (32-byte fingerprint at sample 1024) */
    uint32_t src_bank = rd_le32(slot + 20u);
    const uint8_t *sig = slot + 64u + 4096u;
    int bidx = -1, fresh = 1;
    for (int i = 0; i < rx->bank_cnt; i++) {
        if (rx->bank_addr[i] == src_bank) { bidx = i; break; }
    }
    if (bidx < 0 && rx->bank_cnt < 8) {
        bidx = rx->bank_cnt++;
        rx->bank_addr[bidx] = src_bank;
        memcpy(rx->bank_sig[bidx], sig, 32u);
        rx->stats.slots_fresh++;
    } else if (bidx >= 0) {
        if (memcmp(rx->bank_sig[bidx], sig, 32u) != 0) {
            memcpy(rx->bank_sig[bidx], sig, 32u);
            rx->stats.slots_fresh++;
        } else {
            fresh = 0; /* the bank still holds its previous millisecond */
        }
    }

    /* Payload starts at byte 64: 15,360 complex int16 (I, Q) = 10 x 100 us sub-blocks.
     * L1C stamps bb28 upon RXDFE bank completion (end of the 1.000 ms DMA), so sample 0
     * of this slot starts at slot_tick122 - 122,880 ticks.
     * Subtract any slot DC offset (measured past the 32-sample RXDFE DCOC transient). */
    const ar8030_ci16 *raw_iq = (const ar8030_ci16 *)(const void *)(slot + 64u);
    const int resampled = pay_len == S2_FIQ_DDC_BYTES, wide = pay_len == S2_FIQ_PAYLOAD_BYTES;
    if (wide == rx->resampled) set_rate(rx, !wide);
    if (!wide) raw_iq = unpack_resampled(rx, raw_iq, resampled);
    const int raw_scale = rx->resampled ? AR8030_SLOT_DDC_GAIN : 1;
    int64_t sum_i = 0, sum_q = 0;
    for (size_t k = 128u; k < rx->per_slot; k += 8u) {
        sum_i += raw_iq[k].i;
        sum_q += raw_iq[k].q;
    }
    const int64_t dc_n = (int64_t)((rx->per_slot - 128u) / 8u);
    int32_t dc_i = (int32_t)(sum_i / dc_n);
    int32_t dc_q = (int32_t)(sum_q / dc_n);
    int64_t slot_start = 0;
    int64_t step = grid_place(rx, slot_tick122, &slot_start);
    if (step == 0) {
        reset_burst_accum(rx);
        return 0;
    }
    if (rx->resampled) slot_start -= AR8030_SLOT_DELAY_TICKS;
    if (rx->search && rx->bins_wanted == FPVOS_RX_WORDS) {
        if (resampled) search_manage(rx, 1);
        return 0;
    }
    if (rx->bins_live) { /* the DSP missed this one, or is back at samples */
        if (rx->gate_on && rx->bins_ordered && ++rx->bins_silent < FPVOS_BINS_SILENT) return 0;
        rx->bins_live = rx->bins_open = rx->bins_ordered = 0;
    }
    if (rx->bins_wanted && resampled) bins_manage(rx, seq, slot_start);
    if (rx->gate_on) {
        for (size_t k = 0; k < rx->per_slot; k += 16u) {
            int32_t ai = abs(raw_iq[k].i - dc_i) / raw_scale, aq = abs(raw_iq[k].q - dc_q) / raw_scale;
            if (ai > rx->stats.peak_iq) rx->stats.peak_iq = ai;
            if (aq > rx->stats.peak_iq) rx->stats.peak_iq = aq;
        }
        jobs_reap(rx, FPVOS_JOBS);
        gate_slot(rx, raw_iq, dc_i, dc_q, slot_start, fresh); /* takes the DC off what it copies */
        return 0;
    }
    if (step != 1) reset_burst_accum(rx);
    copy_less_dc(rx->slot_iq, raw_iq, rx->per_slot, dc_i, dc_q);
    const ar8030_ci16 *iq = rx->slot_iq;
    const size_t per_sub = rx->per_sub;
    const size_t max_burst = rx->cfg.mode_2m5 ? (72u * per_sub) : (42u * per_sub);

    for (size_t b = 0; b < FIQ_SUBBLKS_PER_SLOT; b++) {
        const ar8030_ci16 *blk = iq + b * per_sub;
        int64_t blk_tick = slot_start + (int64_t)(b * 12288u);

        /* Fast stride-4 power & peak scan (384 complex samples per 100 us) */
        double psum = 0.0;
        for (size_t k = 0; k < per_sub; k += 4u) {
            int32_t ii = blk[k].i / raw_scale, qq = blk[k].q / raw_scale;
            int32_t ai = ii < 0 ? -ii : ii;
            int32_t aq = qq < 0 ? -qq : qq;
            if (ai > rx->stats.peak_iq) rx->stats.peak_iq = ai;
            if (aq > rx->stats.peak_iq) rx->stats.peak_iq = aq;
            psum += (double)ii * (double)ii + (double)qq * (double)qq;
        }
        double blk_pwr = psum / (double)(per_sub / 4u);

        if (!rx->noise_init) {
            rx->noise_pwr = blk_pwr;
            rx->noise_init = 1;
        } else if (blk_pwr < rx->noise_pwr) {
            /* Track downward immediately so starting mid-burst never traps noise_pwr high */
            rx->noise_pwr = 0.5 * rx->noise_pwr + 0.5 * blk_pwr;
        } else if (!rx->in_burst && blk_pwr < rx->noise_pwr * 3.0) {
            rx->noise_pwr += 0.02 * (blk_pwr - rx->noise_pwr);
        }
        rx->stats.noise_pwr = rx->noise_pwr;

        double on_thr  = rx->noise_pwr * 4.5;
        if (on_thr < 256.0) on_thr = 256.0;
        double off_thr = rx->noise_pwr * 2.2;
        if (off_thr < 128.0) off_thr = 128.0;

        if (!rx->in_burst) {
            if (blk_pwr > on_thr) {
                rx->in_burst = 1;
                rx->quiet_blks = 0;
                rx->burst_len = 0u;
                rx->burst_seq = seq;
                if (rx->have_preroll) {
                    memcpy(rx->cur->iq, rx->preroll, per_sub * sizeof(ar8030_ci16));
                    rx->burst_len = per_sub;
                    rx->burst_tick122 = rx->preroll_tick122;
                } else {
                    rx->burst_tick122 = blk_tick;
                }
                memcpy(rx->cur->iq + rx->burst_len, blk, per_sub * sizeof(ar8030_ci16));
                rx->burst_len += per_sub;
            } else {
                memcpy(rx->preroll, blk, per_sub * sizeof(ar8030_ci16));
                rx->preroll_tick122 = blk_tick;
                rx->have_preroll = 1;
            }
        } else {
            if (rx->burst_len + per_sub <= FIQ_MAX_BURST_SAMPLES) {
                memcpy(rx->cur->iq + rx->burst_len, blk, per_sub * sizeof(ar8030_ci16));
                rx->burst_len += per_sub;
            }
            if (blk_pwr < off_thr) {
                rx->quiet_blks++;
            } else {
                rx->quiet_blks = 0;
            }
            if (rx->quiet_blks >= 3 || rx->burst_len >= max_burst) {
                int ours = dispatch_burst(rx, 0);
                if (ours && rx->rhythm.locked && !rx->cfg.mode_2m5) {
                    rx->gate_on = 1;
                    rx->gate_open = 0;
                    rx->gate_miss = 0u;
                    rx->gate_next = blk_tick;
                    reset_burst_accum(rx);
                    return 0;
                }
                memcpy(rx->preroll, blk, per_sub * sizeof(ar8030_ci16));
                rx->preroll_tick122 = blk_tick;
                rx->have_preroll = 1;
            }
        }
    }
    return 0;
}

void fpvos_rx_flush(fpvos_rx *rx) {
    if (!rx) return;
    if (rx->in_burst && rx->burst_len > 0u) {
        (void)dispatch_burst(rx, 0);
    }
    if (rx->bins_open) bins_close(rx);
    if (rx->gate_open) gate_close(rx);
    jobs_reap(rx, 0u);
    reset_burst_accum(rx);
    for (uint32_t i = 0u; i < FPVOS_ORDER_WAIT; i++) fpvos_order_block(&rx->order);
    hand_out(rx);
}

size_t fpvos_rx_order_notes(const fpvos_rx *rx, uint32_t *said, char *out, size_t size) {
    const fpvos_order *o = &rx->order;
    size_t len = 0u;
    if (o->notes < *said) *said = 0u;
    if (o->notes - *said > FPVOS_ORDER_NOTES) *said = o->notes - FPVOS_ORDER_NOTES;
    for (; *said != o->notes; ++*said) {
        const fpvos_order_note *e = &o->note[*said % FPVOS_ORDER_NOTES];
        char one[64];
        int n;
        if (e->what == FPVOS_ORDER_LOST) n = snprintf(one, sizeof one, " %u/%u lost", e->now, e->half);
        else if (e->what == FPVOS_ORDER_HURT) n = snprintf(one, sizeof one, " %u/%u #%u hurt", e->now, e->half, e->seq);
        else n = snprintf(one, sizeof one, " %u/%u #%u %scopy%s +%u", e->now, e->half, e->seq, e->what == FPVOS_ORDER_COPY_HURT ? "hurt " : "",
                          e->was_hurt ? " of hurt" : "", e->after);
        if (n <= 0 || len + (size_t)n >= size) break;
        memcpy(out + len, one, (size_t)n + 1u);
        len += (size_t)n;
    }
    return len;
}

void fpvos_rx_get_stats(const fpvos_rx *rx, fpvos_rx_stats *out) {
    if (!rx || !out) return;
    *out = rx->stats;
    if (out->bb_dt_count == 0u) out->bb_dt_min_us = 0.0;
}

int fpvos_rx_takes_resampled(const fpvos_rx *rx) {
    return rx && !rx->cfg.mode_2m5 && fabs(rx->nco_hz - 480e3) < 1e3;
}

const ar8030_rhythm_tracker *fpvos_rx_rhythm(const fpvos_rx *rx) {
    return rx ? &rx->rhythm : NULL;
}

const ar8030_osd_parser *fpvos_rx_osd(const fpvos_rx *rx) {
    return rx ? &rx->osd : NULL;
}

ar8030_fc fpvos_rx_take_fc(fpvos_rx *rx) {
    ar8030_fc f = { 0 };
    if (!rx) return f;
    f = rx->osd.fc;
    rx->osd.fc.heard = 0u;
    return f;
}

ar8030_picture_mode fpvos_rx_picture_mode(const fpvos_rx *rx) {
    return rx && rx->vstream_ok ? rx->vstream.mode : (ar8030_picture_mode){ 0 };
}

const ar8030_air_times *fpvos_rx_air_times(const fpvos_rx *rx) {
    return rx && rx->vstream_ok && rx->vstream.air.known ? &rx->vstream.air : NULL;
}

void fpvos_rx_pack_slot(uint8_t slot_out[S2_FIQ_SLOT_BYTES],
                        uint32_t seq, uint32_t bb28, uint32_t ant,
                        const ar8030_ci16 samples[S2_FIQ_PAYLOAD_BYTES / 4u]) {
    if (!slot_out) return;
    memset(slot_out, 0, S2_FIQ_SLOT_BYTES);
    wr_le32(slot_out + 0u, seq);
    wr_le32(slot_out + 4u, S2_FIQ_MAGIC);
    wr_le32(slot_out + 8u, seq);
    wr_le32(slot_out + 12u, bb28);
    wr_le32(slot_out + 24u, ant);
    wr_le32(slot_out + 28u, S2_FIQ_PAYLOAD_BYTES);
    if (samples) {
        memcpy(slot_out + 64u, samples, S2_FIQ_PAYLOAD_BYTES);
    }
    wr_le32(slot_out + (S2_FIQ_SLOT_BYTES - 4u), seq);
}
