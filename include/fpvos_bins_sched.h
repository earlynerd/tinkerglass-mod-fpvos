/* Which symbols the DSP transforms in each 1 ms block (op 3 of dsp/ceva/build_fpvos_dsp.py). Runs on the bridge; the host
 * tests run the same code. Positions are samples at 5.6 MS/s, counted from the block's first resampled one. */
#ifndef FPVOS_BINS_SCHED_H
#define FPVOS_BINS_SCHED_H

#include <stdint.h>

#define FPVOS_BINS_BLOCK    5600
#define FPVOS_BINS_ONE      4096  /* positions between samples */
#define FPVOS_BINS_SYMBOL   544
#define FPVOS_BINS_WINDOW   512
#define FPVOS_BINS_HIST     576   /* samples of the block before that a window can begin in */
#define FPVOS_BINS_SYMS     27    /* of a burst */
#define FPVOS_BINS_MAX      11    /* of a block */
#define FPVOS_BINS_TURN     562   /* the DSP's table: one word a sample, for a window starting anywhere in the cycle of 35 */

/* The DSP's table, in words. The bridge makes the first two parts from the carrier offset (fpvos_tab_word()): the samples'
 * turns, and the header symbols' by the window's place in the cycle of 35. The host sends the rest: where in SHARERAM the code
 * words' tables are (ar8030_words_table(), rate after rate; 0: do not correct), the header tones that tell the rate: each one's
 * place (symbol 1's 432 tones, then symbol 2's) * 4, and bit 16 + i if it is negative at the rate i, and symbol 0's signs. The
 * air unit has one symbol 0 for idling and one for a link: the DSP tries both. */
#define FPVOS_TAB_LEAD      576   /* [3][35] */
#define FPVOS_TAB_MAPS      688
#define FPVOS_TAB_MARKS     689
#define FPVOS_MARKS         12
#define FPVOS_TAB_SYM0      704   /* [2][432] */
#define FPVOS_TAB_WORDS     (FPVOS_TAB_SYM0 + 2 * 432)

/* The host's order: 0: transform only, 1: go on to the data bits, FPVOS_ORDER_SEEK more: and find the bursts without the host, now
 * and whenever they are lost (fpvos_search.h; the carrier offset is a hint then, 0: none); the bursts' period (samples / 4096); the carrier offset
 * (fpvos_track.h); then the table from FPVOS_TAB_MAPS on. */
#define FPVOS_ORDER_WORDS_ON 0
#define FPVOS_ORDER_SEEK    2u
#define FPVOS_ORDER_PERIOD  1
#define FPVOS_ORDER_STEP    2
#define FPVOS_ORDER_TAB     4
#define FPVOS_ORDER_WORDS   (FPVOS_ORDER_TAB + FPVOS_TAB_WORDS - FPVOS_TAB_MAPS)

/* What comes of a block then: numbers, in words. For each of its symbols from 3 on the pilots' sum (2 words) and that as used
 * (one more). With symbol 2 also what the header told: the sum of the channel's products from tone to tone, its power, and of
 * symbol 0 what lies along its signs and the size of all of it; which signs. */
#define FPVOS_NUM_UP        33    /* how far the burst was shifted up (< 0: down) */
#define FPVOS_NUM_HEAD      34
#define FPVOS_NUM_SLOPE     34
#define FPVOS_NUM_POWER     36
#define FPVOS_NUM_ALONG     37
#define FPVOS_NUM_ALL       38
#define FPVOS_NUM_SIGNS     39
#define FPVOS_NUM_HEAD_WORDS 6
#define FPVOS_NUM_BYTES     256
#define FPVOS_SYM0_FITS(along, all) (5 * (along) > 3 * (all)) /* 0.65 at -4 dB, noise 0.5 */
#define FPVOS_SYM0_SURE(along, all) (5 * (along) > 4 * (all)) /* else the DSP tries the other signs too: at times they fit to 0.7 */
#define FPVOS_ROW           1728  /* bytes, a symbol's used tones */

/* Behind them: half a burst's data bits, corrected, if the block has its last symbol. Words: the rate (0: nothing here), which
 * half, how many pairs of code words; from FPVOS_WORDS_FAILS on each pair's failing checks (the later word's << 16), from
 * FPVOS_WORDS_TOOK on the passes it took. Then ar8030_words_bits(). */
#define FPVOS_WORDS_AT      FPVOS_NUM_BYTES /* in the payload */
#define FPVOS_WORDS_HEAD    64
#define FPVOS_WORDS_PAIRS   6     /* at most: MCS 10 */
#define FPVOS_WORDS_FAILS   4
#define FPVOS_WORDS_TOOK    (FPVOS_WORDS_FAILS + FPVOS_WORDS_PAIRS)
#define FPVOS_WORDS_BYTES   (FPVOS_WORDS_HEAD + 6 * FPVOS_WORDS_PAIRS * 64)
#define FPVOS_WORDS_END     (FPVOS_WORDS_AT + FPVOS_WORDS_BYTES)
#define FPVOS_WORDS_PASSES  20    /* at most for half a burst: a job has to end in time */
#define FPVOS_WORDS_PASSES6 24    /* at MCS 10: 1 dB better than with 20 */
#define FPVOS_WORDS_WIDE    5     /* MCS 3, 5, 6, 8 and 10: 1 to 5, which the header tells apart */
#define FPVOS_WORDS_RATES   7     /* MCS 0: 6, MCS -1: 7 */
#define FPVOS_MAPS_WORDS    (21 * 1152) /* 2 for MCS 3, 2 for 5, 4 for 6, 4 for 8, 6 for 10, 1 for 0, 2 for -1 */
#define FPVOS_MAPS_FIRST    (12 * 1152) /* those up to MCS 8; the others are elsewhere (dsp_maps2_base in contract.json) */

typedef struct {
    uint32_t on, run, hist;       /* ordered; the DSP makes bins; it has the block before */
    uint32_t seq;                 /* last block */
    int32_t  pos, period;         /* window of symbol 0 of the burst that is due, in 1/4096 */
    uint32_t k, burst;            /* its next symbol */
    uint32_t renew;               /* a newer position waits for the end of the burst */
    uint32_t new_seq;
    int32_t  new_pos;
} fpvos_bins_sched;

typedef struct {
    int32_t  pos;                 /* symbol 0's window */
    uint32_t k, count, burst;     /* symbols k .. k + count - 1 are in this block */
    int32_t  first;               /* symbol k's window, and its place in the resampler's cycle */
    uint32_t place;
} fpvos_bins_step;

#ifndef FPVOS_BINS_FN
#define FPVOS_BINS_FN       static inline
#endif

/* Symbol 0's window of some burst lies at at / 4096 of block `seq`. */
FPVOS_BINS_FN void fpvos_bins_order(fpvos_bins_sched *s, uint32_t seq, int32_t at, int32_t period) {
    if (period < FPVOS_BINS_SYMS * FPVOS_BINS_SYMBOL * FPVOS_BINS_ONE || seq == 0u) {
        s->on = s->run = s->renew = 0u;
        return;
    }
    s->period = period;
    s->new_seq = seq;
    s->new_pos = at;
    s->renew = 1u;
}

/* Block `seq` is next. Returns 0 if it is to stay samples. */
FPVOS_BINS_FN int fpvos_bins_next(fpvos_bins_sched *s, uint32_t seq, fpvos_bins_step *o) {
    const int32_t block = FPVOS_BINS_BLOCK * FPVOS_BINS_ONE;
    int32_t gone = (int32_t)(seq - s->seq);
    s->seq = seq;
    if (s->on) {
        if (gone < 1 || gone > 64) s->on = s->run = 0u; /* the host orders anew */
        else s->pos -= gone * block;
        if (gone != 1) s->hist = 0u;
    }
    if (s->renew && (!s->on || s->k == 0u)) {
        int32_t age = (int32_t)(seq - s->new_seq);
        s->renew = 0u;
        if (age > -64 && age < 64) {
            int32_t at = s->new_pos - age * block, least = s->on ? s->pos - s->period / 2 : block;
            while (at < least) at += s->period;
            while (at >= least + s->period) at -= s->period;
            s->pos = at;
            if (!s->on) s->on = 1u, s->run = s->hist = s->k = 0u;
        }
    }
    if (!s->on || (!s->run && s->pos >= 2 * block)) return 0;
    s->run = 1u;
    while (s->pos + FPVOS_BINS_SYMS * FPVOS_BINS_SYMBOL * FPVOS_BINS_ONE < 0) { /* blocks were lost */
        s->pos += s->period;
        s->k = 0u;
        s->burst++;
    }
    o->pos = s->pos >> 12;
    o->first = o->pos + (int32_t)s->k * FPVOS_BINS_SYMBOL;
    while (s->k < FPVOS_BINS_SYMS && o->first < (s->hist ? -FPVOS_BINS_HIST : 0)) {
        s->k++;
        o->first += FPVOS_BINS_SYMBOL;
    }
    o->k = s->k;
    o->burst = s->burst;
    o->count = 0u;
    while (s->k < FPVOS_BINS_SYMS && o->count < FPVOS_BINS_MAX &&
           o->first + (int32_t)o->count * FPVOS_BINS_SYMBOL + FPVOS_BINS_WINDOW <= FPVOS_BINS_BLOCK) {
        o->count++;
        s->k++;
    }
    o->place = (uint32_t)((o->first % 35 + 35) % 35);
    if (s->k == FPVOS_BINS_SYMS) {
        s->pos += s->period;
        s->k = 0u;
        s->burst++;
    }
    s->hist = 1u;
    return 1;
}

#endif
