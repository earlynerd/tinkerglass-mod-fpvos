/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>

#include "fpvos_beep.h"

static const fpvos_beep_on all = { 1, 1, 1, 1, 1, 1 }, none = { 0, 0, 0, 0, 0, 0 };

static int step(fpvos_beep_state *s, const fpvos_beep_on *on, fpvos_beep_in in, uint64_t now) {
    int out[4];
    const int n = fpvos_beep_step(s, on, &in, now, out);
    assert(n <= 1);
    return n ? out[0] : FPVOS_TONE_NONE;
}

int main(void) {
    fpvos_beep_state s;
    memset(&s, 0, sizeof s);
    fpvos_beep_in in = { .goggles_pct = -1 };
    uint64_t t = 1000000u;
    assert(step(&s, &all, in, t) == FPVOS_TONE_NONE);
    in.recording = 1;
    assert(step(&s, &all, in, t) == FPVOS_TONE_REC_START);
    assert(step(&s, &all, in, t) == FPVOS_TONE_NONE);
    in.recording = 0;
    assert(step(&s, &all, in, t) == FPVOS_TONE_REC_STOP);

    /* pairing: waits with a beep every 530 ms, then a long one */
    in.binding = 1;
    assert(step(&s, &all, in, t) == FPVOS_TONE_PAIRING);
    assert(step(&s, &all, in, t + 100000u) == FPVOS_TONE_NONE);
    assert(step(&s, &all, in, t + 530000u) == FPVOS_TONE_PAIRING);
    in.binding = 0, in.linked = 1;
    assert(step(&s, &all, in, t + 600000u) == FPVOS_TONE_PAIRED);

    /* a warning that blinks sounds once; again once it has been gone, or when it gets worse */
    t = 20000000u;
    in.air_batt = 1;
    assert(step(&s, &all, in, t) == FPVOS_TONE_LOW_BATT);
    in.air_batt = 0;
    assert(step(&s, &all, in, t + 500000u) == FPVOS_TONE_NONE);
    in.air_batt = 1;
    assert(step(&s, &all, in, t + 1000000u) == FPVOS_TONE_NONE);
    in.air_batt = 2;
    assert(step(&s, &all, in, t + 2000000u) == FPVOS_TONE_CRIT_BATT);
    in.air_batt = 0;
    assert(step(&s, &all, in, t + 2000000u + FPVOS_BEEP_REARM_US) == FPVOS_TONE_NONE);
    in.air_batt = 1;
    assert(step(&s, &all, in, t + 3000000u + FPVOS_BEEP_REARM_US) == FPVOS_TONE_LOW_BATT);

    assert(fpvos_goggles_level(-1) == 0 && fpvos_goggles_level(21) == 0 && fpvos_goggles_level(20) == 1 && fpvos_goggles_level(10) == 2);

    /* switched off: silent, and no tone piles up for later */
    memset(&s, 0, sizeof s);
    in = (fpvos_beep_in){ .recording = 1, .air_batt = 2, .goggles_pct = 5 };
    assert(step(&s, &none, in, t) == FPVOS_TONE_NONE);
    assert(step(&s, &all, in, t + 100000u) == FPVOS_TONE_NONE);

    /* every tone has notes that end */
    for (int tone = FPVOS_TONE_NONE + 1; tone < FPVOS_TONES; tone++) {
        const fpvos_note *n = fpvos_tone_notes(tone);
        int i = 0;
        while (i < FPVOS_NOTES && n[i].ms) i++;
        assert(i > 0 && i < FPVOS_NOTES);
    }
    assert(!fpvos_tone_notes(99)->ms);
    puts("fpvos_beep_test: ok");
    return 0;
}
