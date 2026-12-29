/* How dark the last picture is while the video starts anew: quickly to a light film, held, and gone with the first new
 * picture.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_APPLY_H
#define FPVOS_APPLY_H

#include <stdint.h>

#define FPVOS_APPLY_DIM    110u    /* of 255 */
#define FPVOS_APPLY_IN_US  150000u
#define FPVOS_APPLY_OUT_US 250000u

/* applying: it was asked for at asked_us and there is no new picture; else the first came at done_us, 0: none was awaited.
 * The clock may have been read just before either. */
static inline unsigned fpvos_apply_dim(int applying, uint64_t asked_us, uint64_t done_us, uint64_t now_us) {
    const uint64_t since = applying ? asked_us : done_us;
    const uint64_t t = now_us > since ? now_us - since : 0u;
    if (applying) return t < FPVOS_APPLY_IN_US ? (unsigned)(FPVOS_APPLY_DIM * t / FPVOS_APPLY_IN_US) : FPVOS_APPLY_DIM;
    if (!done_us || t >= FPVOS_APPLY_OUT_US) return 0u;
    return (unsigned)(FPVOS_APPLY_DIM - FPVOS_APPLY_DIM * t / FPVOS_APPLY_OUT_US);
}

/* A failure of the decoder: 1: start it once more; 0: too many shortly after one another. */
#define FPVOS_APPLY_FAULTS   3
#define FPVOS_APPLY_FAULT_US 60000000u
typedef struct {
    int      n;
    uint64_t last_us; /* 0: none yet */
} fpvos_apply_faults;

static inline int fpvos_apply_fault(fpvos_apply_faults *f, uint64_t now_us) {
    f->n = f->last_us && now_us - f->last_us < FPVOS_APPLY_FAULT_US ? f->n + 1 : 1;
    f->last_us = now_us;
    return f->n <= FPVOS_APPLY_FAULTS;
}

#endif /* FPVOS_APPLY_H */
