/*
 * fpvos_bind.h — the pairing window behind Bind in the HUD's menu, as kestrel-gnd has it (radio/ar8030_link_bind.cpp):
 * it stays open for two minutes, a second press closes it, and its result is shown for six seconds.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_BIND_H
#define FPVOS_BIND_H

#include <stdint.h>

#define FPVOS_BIND_WINDOW_US 120000000u
#define FPVOS_BIND_RESULT_US 6000000u

enum { FPVOS_BIND_IDLE = 0, FPVOS_BIND_RUNNING, FPVOS_BIND_OK, FPVOS_BIND_FAILED };

typedef struct { int state; uint64_t since; } fpvos_bind;

static inline void fpvos_bind_open(fpvos_bind *b, uint64_t now) { b->state = FPVOS_BIND_RUNNING; b->since = now; }
static inline void fpvos_bind_cancel(fpvos_bind *b) { b->state = FPVOS_BIND_IDLE; }

/* The air unit took us */
static inline void fpvos_bind_done(fpvos_bind *b, uint64_t now) {
    if (b->state == FPVOS_BIND_RUNNING) b->state = FPVOS_BIND_OK, b->since = now;
}

/* 1, once: the window has just closed with nothing found */
static inline int fpvos_bind_step(fpvos_bind *b, uint64_t now) {
    const uint64_t t = now > b->since ? now - b->since : 0u;
    if (b->state == FPVOS_BIND_RUNNING && t >= FPVOS_BIND_WINDOW_US) {
        b->state = FPVOS_BIND_FAILED, b->since = now;
        return 1;
    }
    if (b->state > FPVOS_BIND_RUNNING && t >= FPVOS_BIND_RESULT_US) b->state = FPVOS_BIND_IDLE;
    return 0;
}

/* Seconds the window stays open, rounded up; 0: it is closed */
static inline int fpvos_bind_left(const fpvos_bind *b, uint64_t now) {
    const uint64_t t = now > b->since ? now - b->since : 0u;
    return b->state != FPVOS_BIND_RUNNING || t >= FPVOS_BIND_WINDOW_US ? 0 : (int)((FPVOS_BIND_WINDOW_US - t + 999999u) / 1000000u);
}

#endif /* FPVOS_BIND_H */
