/* The pairing window: two minutes, the countdown, cancelling, and how long a result stays.
 * SPDX-License-Identifier: AGPL-3.0-or-later */
#include <stdio.h>

#include "fpvos_bind.h"

static int g_fail;
#define CHECK(x) do { if (!(x)) { printf("%s:%d: %s\n", __FILE__, __LINE__, #x); g_fail = 1; } } while (0)

int main(void) {
    fpvos_bind b = { 0 };
    const uint64_t t = 5000000u, s = 1000000u;
    CHECK(!fpvos_bind_step(&b, t) && fpvos_bind_left(&b, t) == 0);
    fpvos_bind_done(&b, t); /* no window open: nothing to report */
    CHECK(b.state == FPVOS_BIND_IDLE);

    fpvos_bind_open(&b, t);
    CHECK(fpvos_bind_left(&b, t) == 120 && fpvos_bind_left(&b, t + s) == 119 && fpvos_bind_left(&b, t + 119u * s + 1u) == 1);
    CHECK(!fpvos_bind_step(&b, t + 119u * s) && b.state == FPVOS_BIND_RUNNING);
    CHECK(fpvos_bind_step(&b, t + 120u * s) && b.state == FPVOS_BIND_FAILED && fpvos_bind_left(&b, t + 120u * s) == 0);
    CHECK(!fpvos_bind_step(&b, t + 125u * s) && b.state == FPVOS_BIND_FAILED);
    CHECK(!fpvos_bind_step(&b, t + 126u * s) && b.state == FPVOS_BIND_IDLE);

    fpvos_bind_open(&b, t);
    fpvos_bind_done(&b, t + 3u * s);
    CHECK(b.state == FPVOS_BIND_OK);
    CHECK(!fpvos_bind_step(&b, t + 8u * s) && b.state == FPVOS_BIND_OK);
    CHECK(!fpvos_bind_step(&b, t + 9u * s) && b.state == FPVOS_BIND_IDLE);

    fpvos_bind_open(&b, t);
    fpvos_bind_cancel(&b); /* straight back, no result */
    CHECK(b.state == FPVOS_BIND_IDLE && !fpvos_bind_step(&b, t + 200u * s));
    fpvos_bind_open(&b, t);
    CHECK(fpvos_bind_left(&b, t - s) == 120); /* a clock read a moment earlier */

    if (!g_fail) printf("fpvos_bind_test: ok\n");
    return g_fail;
}
