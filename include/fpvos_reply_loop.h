/*
 * fpvos_reply_loop.h — the replies' loop on the modem (AP bridge): which message goes out next, and its packet number.
 *
 * The host says what to send only when that changes. All of a reply's coding is linear, so another packet number turns over the
 * same bits whatever the message: the host sends these patterns once, and nothing has to be encoded here. There are two sets of 8,
 * because a packet with a command has a longer header, and that has a checksum of its own.
 *
 * It also asks for a lower rate by itself as soon as the signal gets too weak for the one we have: the host gives it that message in
 * advance (FPVOS_SAY_FALL). What tells is the correction passes of each half burst, fpvos_loop_heard().
 *
 * Pure logic with no I/O, shared with the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_REPLY_LOOP_H
#define FPVOS_REPLY_LOOP_H

#include <stdint.h>

#include "fpvos_bins_sched.h"
#include "fpvos_reply_layout.h"

#ifndef FPVOS_LOOP_FN
#define FPVOS_LOOP_FN       static inline /* (the bridge is short of room) */
#endif

#define FPVOS_LOOP_WORDS    (FPVOS_SLOT_MSG_WORDS * FPVOS_SLOT_SYMBOLS)
#define FPVOS_LOOP_QUEUE    4u
/* Kinds of orders: 0..7 what a set bit of the packet number turns over, 8..15 the same in a packet with a command */
#define FPVOS_SAY_BITS      16u
#define FPVOS_SAY_ALWAYS    16u     /* the message when there is nothing else */
#define FPVOS_SAY_ODD       17u     /* ... for odd packet numbers, until the next FPVOS_SAY_ALWAYS */
#define FPVOS_SAY_TIMES     18u     /* this one `count` times, after those that wait already */
#define FPVOS_SAY_COMMAND   19u     /* the same with a command in it */
#define FPVOS_SAY_FALL      20u     /* this one if a rate gets too weak: `count` = FPVOS_FALL_AT(), 0: never */
#define FPVOS_SAY_STOP      21u     /* no more replies, forget those that wait. No message */
#define FPVOS_SAY_GO        22u     /* `count` = the first packet number. No message */
/* An order's head: a0 below, a1 = bytes of message */
#define FPVOS_SAY_HEAD(kind, count, no) ((kind) | (uint32_t)(count) << 8 | (uint32_t)(no) << 16)
/* Behind the message, fpvos_loop_check(). One that arrives damaged and is taken would stay in use. */
#define FPVOS_SAY_BYTES     (4u * (FPVOS_LOOP_WORDS + 1u))
/* What the bridge reports: the last order taken, the next packet number, how often it asked for the lower rate (8 bits) */
#define FPVOS_SAY_REPORT(no, packet, falls) ((no) | (uint32_t)(packet) << 16 | (uint32_t)(falls) << 24)

/* Too weak: the average of about 8 half bursts. Measured with noise added to recordings: at MCS 3, 6 and 8 alike the first half
 * burst fails where a pair of code words takes a bit more than 3 passes, 0.5 to 1 dB below the limit. A failed one counts
 * as much as it takes for three in a row to be enough, but not for the two of a single burst. */
#define FPVOS_FALL_LIMIT    12u     /* quarters of a pass a pair */
#define FPVOS_FALL_LIMIT6   10u     /* at MCS 10, whose passes run out sooner: 1 dB before the first loss */
#define FPVOS_FALL_AT(rate, limit) ((rate) | (limit) << 3) /* rate: as the DSP counts them, 1 .. FPVOS_WORDS_WIDE; limit: up to 31 */
#define FPVOS_FALL_FAILED   8u      /* a pair */
#define FPVOS_FALL_TIMES    3u      /* the request is this many replies long */
#define FPVOS_FALL_ONE      64u

typedef struct {
    uint32_t on, packet, last;      /* last: number of the last order taken, 0 after a reset */
    uint32_t head, tail, left[FPVOS_LOOP_QUEUE], set[FPVOS_LOOP_QUEUE];
    uint32_t in[FPVOS_LOOP_WORDS + 1u]; /* the order that is arriving */
    uint32_t bad;                   /* how many were damaged */
    uint32_t fall_rate, fall_limit, fall_left, falls, level; /* watched, its limit; replies that still ask; times it did; 8 averages, in 1/FPVOS_FALL_ONE */
    uint32_t bit[FPVOS_SAY_BITS][FPVOS_LOOP_WORDS], always[2][FPVOS_LOOP_WORDS], queue[FPVOS_LOOP_QUEUE][FPVOS_LOOP_WORDS], fall[FPVOS_LOOP_WORDS];
} fpvos_reply_loop;

static inline void fpvos_loop_reset(fpvos_reply_loop *l) {
    l->on = l->packet = l->last = l->head = l->tail = l->bad = l->fall_rate = l->fall_left = 0u; /* (falls goes on) */
}

static inline void fpvos_loop_copy(uint32_t *to, const uint32_t *from) {
    for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) to[i] = from[i];
}

static inline uint32_t fpvos_loop_check(uint32_t head, const uint32_t *msg) {
    uint32_t v = head;
    for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) v = (v << 5 | v >> 27) + (msg[i] ^ 0x9e3779b9u);
    return v;
}

/* An order has arrived, its message in `in`. They come one after the other; one that is not taken is not reported, and the
 * host sends it again. Returns 1 if taken. */
FPVOS_LOOP_FN uint32_t fpvos_loop_order(fpvos_reply_loop *l, uint32_t head) {
    const uint32_t kind = head & 0xffu, count = head >> 8 & 0xffu, no = head >> 16;
    if (no != ((l->last + 1u) & 0xffffu)) return 0u;
    if (kind < FPVOS_SAY_STOP && l->in[FPVOS_LOOP_WORDS] != fpvos_loop_check(head, l->in)) {
        l->bad++;
        return 0u;
    }
    if (kind < FPVOS_SAY_BITS) {
        fpvos_loop_copy(l->bit[kind], l->in);
    } else if (kind == FPVOS_SAY_ALWAYS || kind == FPVOS_SAY_ODD) {
        if (kind == FPVOS_SAY_ALWAYS) fpvos_loop_copy(l->always[0], l->in);
        fpvos_loop_copy(l->always[1], l->in);
    } else if (kind == FPVOS_SAY_TIMES || kind == FPVOS_SAY_COMMAND) {
        if (l->head - l->tail >= FPVOS_LOOP_QUEUE) return 0u;
        const uint32_t k = l->head % FPVOS_LOOP_QUEUE;
        fpvos_loop_copy(l->queue[k], l->in);
        l->left[k] = count;
        l->set[k] = kind == FPVOS_SAY_COMMAND ? 8u : 0u;
        if (count) l->head++;
    } else if (kind == FPVOS_SAY_FALL) {
        if (l->fall_left) return 0u;    /* it is being said */
        fpvos_loop_copy(l->fall, l->in);
        l->fall_rate = count & 7u;
        l->fall_limit = count >> 3;
        l->level = 0u;
    } else if (kind == FPVOS_SAY_STOP) {
        l->on = l->fall_rate = l->fall_left = 0u;
        l->tail = l->head;
    } else if (kind == FPVOS_SAY_GO) {
        l->packet = count;
        l->on = 1u;
    }
    l->last = no;
    return 1u;
}

/* The DSP is through with symbols k .. k + count - 1. `words`: FPVOS_WORDS_HEAD's, of a half burst if its last symbol was among
 * them. The air unit changes some 60 ms after a request; until then this one is made again and again. */
FPVOS_LOOP_FN void fpvos_loop_heard(fpvos_reply_loop *l, const volatile uint32_t *words, uint32_t k, uint32_t count) {
    const uint32_t rate = words[0], half = words[1], pairs = words[2];
    if (!l->fall_rate || rate - 1u >= FPVOS_WORDS_RATES || half > 1u || pairs - 1u >= FPVOS_WORDS_PAIRS || 14u + 12u * half - k >= count) return;
    if (rate > FPVOS_WORDS_WIDE) {      /* a base rate, whole or not: it is down already, and what the host asks for must get through */
        l->level = 0u;
        return;
    }
    uint32_t cost = 0u, failed = 0u;
    for (uint32_t p = 0u; p < pairs; p++) {
        failed |= words[FPVOS_WORDS_FAILS + p];
        cost += words[FPVOS_WORDS_TOOK + p];
    }
    if (failed) {
        cost = FPVOS_FALL_FAILED * pairs;
    } else if (rate != l->fall_rate) {  /* it sends at another one already */
        l->level = 0u;
        return;
    }
    l->level += cost * (FPVOS_FALL_ONE / pairs) - l->level / 8u;
    if (l->level < 8u * l->fall_limit * (FPVOS_FALL_ONE / 4u)) return;
    l->level = 0u;
    l->fall_left = FPVOS_FALL_TIMES;
    l->falls++;
    fpvos_loop_copy(l->always[1], l->always[0]); /* it may name the higher rate */
}

/* The next reply's message */
static inline void fpvos_loop_next(fpvos_reply_loop *l, volatile uint32_t *msg) {
    const uint32_t n = l->packet, k = l->tail % FPVOS_LOOP_QUEUE, some = !l->fall_left && l->head != l->tail;
    const uint32_t *from = l->fall_left ? l->fall : some ? l->queue[k] : l->always[n & 1u];
    const uint32_t set = some ? l->set[k] : 0u;
    l->packet = (n + 1u) & 0xffu;
    for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) {
        uint32_t v = from[i];
        if (i % FPVOS_SLOT_MSG_WORDS >= 2u)     /* the first two are values, not bits */
            for (uint32_t b = 0u; b < 8u; b++) if (n >> b & 1u) v ^= l->bit[set + b][i];
        msg[i] = v;
    }
    if (l->fall_left) l->fall_left--;
    if (some && --l->left[k] == 0u) l->tail++;
}

#endif /* FPVOS_REPLY_LOOP_H */
