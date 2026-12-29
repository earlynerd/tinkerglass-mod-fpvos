/*
 * fpvos_strips_gate_test.c — which kind of pictures the decoders get, and when it takes a new start.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stdio.h>
#include <stdlib.h>

#include "fpvos_strips_gate.h"

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)

int main(void) {
    CHECK(fpvos_strips_tries(NULL, 3) == 0);
    CHECK(fpvos_strips_tries("3 1\n", 3) == 1 && fpvos_strips_tries("3 2\n", 3) == 2);
    CHECK(fpvos_strips_tries("3 2\n", 2) == 0); /* another number */
    CHECK(fpvos_strips_tries("3\n", 3) == 1 && fpvos_strips_tries("", 4) == 1); /* older marks block no longer */
    CHECK(fpvos_strips_tries("3 1\n", 3) < FPVOS_STRIPS_TRIES);
    const uint64_t t = 1000000u, wait = FPVOS_GATE_WAIT_US, lost = FPVOS_GATE_LOST_US;

    /* strips off: whole pictures at once, and never strips after them */
    fpvos_strips_gate g = { 0 };
    CHECK(fpvos_gate_whole(&g, 0, t) == FPVOS_GATE_FEED && g.kind == FPVOS_GATE_WHOLE);
    CHECK(fpvos_gate_strip(&g) == FPVOS_GATE_HOLD && g.kind == FPVOS_GATE_WHOLE);
    CHECK(fpvos_gate_whole(&g, 1, t + 1u) == FPVOS_GATE_FEED);

    /* strips wanted and they come: no whole picture is ever fed */
    g = (fpvos_strips_gate){ 0 };
    CHECK(fpvos_gate_whole(&g, 1, t) == FPVOS_GATE_HOLD);
    CHECK(fpvos_gate_whole(&g, 1, t + wait - 1u) == FPVOS_GATE_HOLD);
    CHECK(fpvos_gate_strip(&g) == FPVOS_GATE_FEED && g.kind == FPVOS_GATE_STRIPS);
    CHECK(fpvos_gate_whole(&g, 1, t + 10u * wait) == FPVOS_GATE_HOLD); /* a relink: the wait starts here */
    CHECK(fpvos_gate_strip(&g) == FPVOS_GATE_FEED);
    CHECK(fpvos_gate_whole(&g, 0, t + 20u * wait) == FPVOS_GATE_HOLD);
    CHECK(fpvos_gate_whole(&g, 0, t + 20u * wait + lost) == FPVOS_GATE_ANEW);

    /* strips wanted and they do not come: whole pictures for the rest of the session */
    g = (fpvos_strips_gate){ 0 };
    CHECK(fpvos_gate_whole(&g, 1, t) == FPVOS_GATE_HOLD);
    CHECK(fpvos_gate_whole(&g, 1, t + wait) == FPVOS_GATE_FEED && g.kind == FPVOS_GATE_WHOLE);
    CHECK(fpvos_gate_strip(&g) == FPVOS_GATE_HOLD);

    /* the air unit turns out to have none: no more waiting */
    g = (fpvos_strips_gate){ 0 };
    CHECK(fpvos_gate_whole(&g, 1, t) == FPVOS_GATE_HOLD);
    CHECK(fpvos_gate_whole(&g, 0, t + 1u) == FPVOS_GATE_FEED && g.kind == FPVOS_GATE_WHOLE);

    printf("fpvos_strips_gate_test: ok\n");
    return 0;
}
