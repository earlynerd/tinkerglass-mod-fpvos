/* The dimmed picture while the video starts anew, and how often a failed decoder is started again.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#undef NDEBUG
#include "fpvos_apply.h"

#include <assert.h>
#include <stdio.h>

int main(void) {
    const uint64_t t = 5000000u;
    /* never asked for */
    assert(fpvos_apply_dim(0, 0u, 0u, t) == 0u);
    /* darker and darker, then held for as long as it takes */
    assert(fpvos_apply_dim(1, t, 0u, t) == 0u);
    assert(fpvos_apply_dim(1, t, 0u, t - 10u) == 0u); /* the clock was read before */
    unsigned was = 0u;
    for (uint64_t d = 0u; d <= 1000000u; d += 10000u) {
        const unsigned now = fpvos_apply_dim(1, t, 0u, t + d);
        assert(now >= was && now <= FPVOS_APPLY_DIM);
        was = now;
    }
    assert(was == FPVOS_APPLY_DIM);
    /* the first new picture comes out of the dark, without a jump, and nothing is left over it */
    const uint64_t done = t + 1000000u;
    assert(fpvos_apply_dim(0, t, done, done) == FPVOS_APPLY_DIM);
    for (uint64_t d = 0u; d < 400000u; d += 10000u) {
        const unsigned now = fpvos_apply_dim(0, t, done, done + d);
        assert(now <= was);
        was = now;
    }
    assert(was == 0u);
    assert(fpvos_apply_dim(0, t, done, done + FPVOS_APPLY_OUT_US) == 0u);

    /* failures shortly after one another run out of tries, rare ones never do */
    fpvos_apply_faults f = { 0 };
    for (int i = 0; i < FPVOS_APPLY_FAULTS; i++) assert(fpvos_apply_fault(&f, t + (uint64_t)i * 1000000u));
    assert(!fpvos_apply_fault(&f, t + 4000000u));
    f = (fpvos_apply_faults){ 0 };
    for (int i = 0; i < 20; i++) assert(fpvos_apply_fault(&f, t + (uint64_t)i * FPVOS_APPLY_FAULT_US));
    printf("fpvos_apply_test: ok\n");
    return 0;
}
