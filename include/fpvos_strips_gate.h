/*
 * fpvos_strips_gate.h — one kind of decoder in a run of the receiver: whole pictures or strips, chosen before any decoder opens.
 *
 * DJI's decoder driver (vc_decoder) has panicked the kernel each time a decoder began its first picture after it was opened while another
 * had already been decoding. So the whole-picture decoder is not opened while strips are wanted and may still come, and after either kind
 * has been fed the other never is in this process.
 *
 * Pure logic with no I/O or clock, for the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_STRIPS_GATE_H
#define FPVOS_STRIPS_GATE_H

#include <stdint.h>

#define FPVOS_GATE_WAIT_US 5000000u /* for the air unit's first strips, from its first whole picture */
#define FPVOS_GATE_LOST_US 5000000u /* of whole pictures only, with the strip decoders open: start anew */

enum { FPVOS_GATE_NONE, FPVOS_GATE_WHOLE, FPVOS_GATE_STRIPS }; /* kind */
enum { FPVOS_GATE_FEED, FPVOS_GATE_HOLD, FPVOS_GATE_ANEW };

typedef struct {
    int      kind;
    uint64_t since_us; /* the first whole picture held back, 0: none */
} fpvos_strips_gate;

/* A number of strips is marked while it is on trial. A mark left behind may be a crash, or only the goggles switched off
 * in that moment: it blocks the number after the second such try in a row. */
#define FPVOS_STRIPS_TRIES 2

/* The mark's text is "strips tries". mark: NULL, no file. Returns how many tries of this number did not end. An empty
 * mark stands for any number, one without a count for one try. */
static inline int fpvos_strips_tries(const char *mark, int strips) {
    if (!mark) return 0;
    int v[2] = { 0, 0 };
    for (int i = 0; i < 2; i++) {
        while (*mark == ' ') mark++;
        for (; *mark >= '0' && *mark <= '9' && v[i] < 1000; mark++) v[i] = v[i] * 10 + (*mark - '0');
    }
    if (v[0] && v[0] != strips) return 0;
    return v[1] ? v[1] : 1;
}

/* A whole picture has come. wanted: strips are chosen and the air unit is not known to be without them. */
static inline int fpvos_gate_whole(fpvos_strips_gate *g, int wanted, uint64_t now_us) {
    if (g->kind == FPVOS_GATE_WHOLE) return FPVOS_GATE_FEED;
    if (g->kind == FPVOS_GATE_NONE && !wanted) {
        g->kind = FPVOS_GATE_WHOLE;
        return FPVOS_GATE_FEED;
    }
    if (!g->since_us) g->since_us = now_us ? now_us : 1u;
    if (g->kind == FPVOS_GATE_STRIPS) return now_us - g->since_us < FPVOS_GATE_LOST_US ? FPVOS_GATE_HOLD : FPVOS_GATE_ANEW;
    if (now_us - g->since_us < FPVOS_GATE_WAIT_US) return FPVOS_GATE_HOLD;
    g->kind = FPVOS_GATE_WHOLE;
    return FPVOS_GATE_FEED;
}

/* A strip has come for its decoder */
static inline int fpvos_gate_strip(fpvos_strips_gate *g) {
    if (g->kind == FPVOS_GATE_WHOLE) return FPVOS_GATE_HOLD;
    g->kind = FPVOS_GATE_STRIPS;
    g->since_us = 0u;
    return FPVOS_GATE_FEED;
}

#endif
