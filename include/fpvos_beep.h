/*
 * fpvos_beep.h — the buzzer: which tone each event gives (fpvos_view), and how each sounds (the preload in dji_glasses).
 *
 * Events, repeat counts and on/off times are those of fpvOS (gehee/kestrel-gnd), by behaviour. Pure: no I/O.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_BEEP_H
#define FPVOS_BEEP_H

#include <stdint.h>
#include <string.h>

enum { FPVOS_TONE_NONE, FPVOS_TONE_STARTUP, FPVOS_TONE_CLICK, FPVOS_TONE_REC_START, FPVOS_TONE_REC_STOP, FPVOS_TONE_FAIL,
       FPVOS_TONE_PAIRING, FPVOS_TONE_PAIRED, FPVOS_TONE_LOW_BATT, FPVOS_TONE_CRIT_BATT, FPVOS_TONES };

#define FPVOS_BEEP_PAIRING_US  530000u /* the waiting beep comes this often */
#define FPVOS_BEEP_REARM_US  10000000u /* a battery warning sounds again only after being gone this long: they blink */

/* ---- how a tone sounds ---- */

typedef struct { uint16_t hz, duty, ms; } fpvos_note; /* duty 0: a pause of ms */

#define FPVOS_BEEP_HZ   2730 /* the buzzer's loud pitch, as the SDK's sound sets use */
#define FPVOS_BEEP_DUTY 7
#define FPVOS_ON(ms)    { FPVOS_BEEP_HZ, FPVOS_BEEP_DUTY, (ms) }
#define FPVOS_OFF(ms)   { 0, 0, (ms) }
#define FPVOS_NOTES     12

/* the notes of `tone`, ending at one of length 0 */
static inline const fpvos_note *fpvos_tone_notes(int tone) {
    /* the start-up tune rises: -12, -12, -9, -5, -2 and 0 semitones from the buzzer's pitch */
    static const fpvos_note notes[FPVOS_TONES][FPVOS_NOTES] = {
        [FPVOS_TONE_STARTUP] = { { 1365, 7, 40 }, FPVOS_OFF(70), { 1365, 7, 40 }, FPVOS_OFF(180), { 1623, 7, 55 }, FPVOS_OFF(20),
                                 { 2045, 7, 55 }, FPVOS_OFF(20), { 2432, 7, 55 }, FPVOS_OFF(40), { 2730, 7, 300 } },
        [FPVOS_TONE_CLICK] = { { FPVOS_BEEP_HZ, 4, 12 } },
        [FPVOS_TONE_REC_START] = { FPVOS_ON(150) },
        [FPVOS_TONE_REC_STOP] = { FPVOS_ON(150), FPVOS_OFF(120), FPVOS_ON(150) },
        [FPVOS_TONE_FAIL] = { FPVOS_ON(200), FPVOS_OFF(100), FPVOS_ON(200), FPVOS_OFF(100), FPVOS_ON(200) },
        [FPVOS_TONE_PAIRING] = { FPVOS_ON(100) },
        [FPVOS_TONE_PAIRED] = { FPVOS_ON(1500) },
        [FPVOS_TONE_LOW_BATT] = { FPVOS_ON(200) },
        [FPVOS_TONE_CRIT_BATT] = { FPVOS_ON(200), FPVOS_OFF(100), FPVOS_ON(200), FPVOS_OFF(100), FPVOS_ON(200) },
    };
    return notes[tone > FPVOS_TONE_NONE && tone < FPVOS_TONES ? tone : FPVOS_TONE_NONE];
}

/* ---- which tone an event gives ---- */

/* the ALERTS switches, 1 on */
typedef struct { int air_batt, goggles_batt, recording, keys, pairing, startup; } fpvos_beep_on;

typedef struct {
    int      recording;                    /* one runs */
    int      binding;                      /* a pairing waits for its air unit */
    int      linked;
    int      air_batt;                     /* the flight controller's warning: 0 none, 1 low, 2 critical */
    int      goggles_pct;                  /* -1: not known */
} fpvos_beep_in;

typedef struct {
    int      was_recording, was_binding, air_level, goggles_level;
    uint64_t pairing_us, air_us, goggles_us; /* the last waiting beep; when each warning level was last seen */
} fpvos_beep_state;

static inline int fpvos_goggles_level(int pct) { return pct < 0 ? 0 : pct <= 10 ? 2 : pct <= 20 ? 1 : 0; }

/* a warning sounds when it rises; `level` falls only after it has been gone a while */
static inline int fpvos_beep_batt(int *level, uint64_t *seen_us, int now_level, uint64_t now) {
    if (now_level >= *level && now_level) {
        const int rose = now_level > *level;
        *level = now_level, *seen_us = now;
        return rose ? (now_level == 2 ? FPVOS_TONE_CRIT_BATT : FPVOS_TONE_LOW_BATT) : FPVOS_TONE_NONE;
    }
    if (*level && now - *seen_us >= FPVOS_BEEP_REARM_US) *level = now_level, *seen_us = now;
    return FPVOS_TONE_NONE;
}

/* The tones due now, into out (at most 4); returns how many. A switch that is off keeps its tone, not the state. */
static inline int fpvos_beep_step(fpvos_beep_state *s, const fpvos_beep_on *on, const fpvos_beep_in *in, uint64_t now, int *out) {
    int n = 0;
    if (in->recording != s->was_recording && on->recording) out[n++] = in->recording ? FPVOS_TONE_REC_START : FPVOS_TONE_REC_STOP;
    s->was_recording = in->recording;
    if (in->binding) {
        if (on->pairing && (!s->was_binding || now - s->pairing_us >= FPVOS_BEEP_PAIRING_US)) out[n++] = FPVOS_TONE_PAIRING, s->pairing_us = now;
    } else if (s->was_binding && in->linked && on->pairing) {
        out[n++] = FPVOS_TONE_PAIRED;
    }
    s->was_binding = in->binding;
    const int air = fpvos_beep_batt(&s->air_level, &s->air_us, in->air_batt, now);
    if (air && on->air_batt) out[n++] = air;
    const int goggles = fpvos_beep_batt(&s->goggles_level, &s->goggles_us, fpvos_goggles_level(in->goggles_pct), now);
    if (goggles && on->goggles_batt && n < 4) out[n++] = goggles;
    return n;
}

#endif /* FPVOS_BEEP_H */
