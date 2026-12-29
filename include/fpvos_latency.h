/*
 * fpvos_latency.h — how old a picture is when it reaches the panel, and where the time went.
 *
 *   air      capture until the air unit hands the last slice to its radio; it says so in every slice header
 *   radio    from there until the picture is complete here
 *   decoder  until the hardware decoder gives it back, waiting for the decoder included
 *   panel    until the display takes it in place of the one before; its rows follow from top to bottom
 *
 * The air unit's clock and ours are not the same, so `radio` cannot be measured directly. The fastest picture of the
 * last seconds is taken to have needed only its burst, and the others are timed against it. What even the fastest one
 * loses in the radios and on USB is not seen: `radio` and the sum are lower bounds.
 *
 * Pure logic with no I/O or clock, for the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_LATENCY_H
#define FPVOS_LATENCY_H

#include <stdint.h>
#include <string.h>

#define FPVOS_LAT_BURST_US 2840     /* one 5 MHz burst */
#define FPVOS_LAT_BASE_US  5000000u /* the fastest is looked for in this one and the one before: clocks drift apart */
#define FPVOS_LAT_JUMP_US  1000000  /* off by more: the air unit's clock started anew */
#define FPVOS_LAT_OPEN     256u     /* pictures on their way, and those shown since the last look, a second ago */
#define FPVOS_LAT_STEP_US  250u
#define FPVOS_LAT_STEPS    1000u    /* up to 250 ms; longer ones count as that, but `worst` is right */

enum { FPVOS_LAT_AIR, FPVOS_LAT_RADIO, FPVOS_LAT_DECODER, FPVOS_LAT_PANEL, FPVOS_LAT_SUM, FPVOS_LAT_STAGES };

typedef struct {
    uint32_t n;
    uint32_t worst[FPVOS_LAT_STAGES]; /* us */
    uint32_t hist[FPVOS_LAT_STAGES][FPVOS_LAT_STEPS];
} fpvos_lat_stats;

typedef struct {
    struct { uint64_t key, capture; int64_t gap; uint32_t air, before; uint8_t keyframe; } open[FPVOS_LAT_OPEN];
    uint32_t head;
    int      have_base;
    int64_t  least, least_before; /* our clock at arrival - the air unit's at sending: now, in the period before */
    uint64_t since;
    fpvos_lat_stats last, run;    /* since the last fpvos_lat_clear(), and all */
} fpvos_latency;

/* A picture is complete at `now`. The air unit captured it at `capture` and sent it `air_us` later, by its own clock.
 * `key` (not 0) tells it again in fpvos_lat_shown(). */
static inline void fpvos_lat_arrived(fpvos_latency *l, uint64_t key, uint64_t capture, uint32_t air_us, uint64_t now) {
    const int64_t gap = (int64_t)(now - capture) - (int64_t)air_us;
    const int64_t base = l->least < l->least_before ? l->least : l->least_before;
    if (!l->have_base || gap - base > FPVOS_LAT_JUMP_US || base - gap > FPVOS_LAT_JUMP_US) {
        l->have_base = 1;
        l->least = l->least_before = gap;
        l->since = now;
        memset(l->open, 0, sizeof l->open);
    } else if (now - l->since >= FPVOS_LAT_BASE_US) {
        l->least_before = l->least;
        l->least = gap;
        l->since = now;
    } else if (gap < l->least) {
        l->least = gap;
    }
    const uint32_t i = l->head++ % FPVOS_LAT_OPEN;
    l->open[i].key = key;
    l->open[i].gap = gap;
    l->open[i].air = air_us;
    l->open[i].capture = 0u;
    l->open[i].keyframe = 0u;
    l->open[i].before = 0u;
}

/* Of the picture fpvos_lat_arrived() just took: it was complete `us` after the time its `key` stands for, which the decoder's time counts from.
 * (The key of a picture in strips is when its first one came.) `radio` has that wait already, so it is taken out of `decoder`. */
static inline void fpvos_lat_whole(fpvos_latency *l, uint64_t us) {
    if (l->head) l->open[(l->head - 1u) % FPVOS_LAT_OPEN].before = us < 1000000u ? (uint32_t)us : 0u;
}

/* What the Stats screen also tells of the picture fpvos_lat_arrived() just took */
static inline void fpvos_lat_note(fpvos_latency *l, uint64_t capture, int keyframe) {
    if (!l->head) return;
    const uint32_t i = (l->head - 1u) % FPVOS_LAT_OPEN;
    l->open[i].capture = capture;
    l->open[i].keyframe = keyframe != 0;
}

static inline void fpvos_lat_count(fpvos_lat_stats *s, const uint32_t us[FPVOS_LAT_STAGES]) {
    s->n++;
    for (int k = 0; k < FPVOS_LAT_STAGES; k++) {
        const uint32_t step = us[k] / FPVOS_LAT_STEP_US;
        s->hist[k][step < FPVOS_LAT_STEPS ? step : FPVOS_LAT_STEPS - 1u]++;
        if (us[k] > s->worst[k]) s->worst[k] = us[k];
    }
}

typedef struct {
    uint32_t us[FPVOS_LAT_STAGES];
    uint64_t capture; /* the air unit's clock */
    int      keyframe;
} fpvos_lat_one;

/* It is on the panel; `one`, if given, gets its own times. Returns 0 if it is not known: it came without the air unit's times. */
static inline int fpvos_lat_take(fpvos_latency *l, uint64_t key, uint32_t decoder_us, uint32_t panel_us, fpvos_lat_one *one) {
    for (uint32_t i = 0; key && i < FPVOS_LAT_OPEN; i++) {
        if (l->open[i].key != key) continue;
        const int64_t base = l->least < l->least_before ? l->least : l->least_before;
        const int64_t late = l->open[i].gap - base;
        uint32_t us[FPVOS_LAT_STAGES] = { l->open[i].air, FPVOS_LAT_BURST_US + (uint32_t)(late > 0 ? late : 0),
                                          decoder_us > l->open[i].before ? decoder_us - l->open[i].before : 0u, panel_us, 0u };
        for (int k = 0; k < FPVOS_LAT_SUM; k++) us[FPVOS_LAT_SUM] += us[k];
        fpvos_lat_count(&l->last, us);
        fpvos_lat_count(&l->run, us);
        l->open[i].key = 0u;
        if (one) {
            memcpy(one->us, us, sizeof us);
            one->capture = l->open[i].capture;
            one->keyframe = l->open[i].keyframe;
        }
        return 1;
    }
    return 0;
}

/* It is on the panel. Returns 0 if it is not known: it came without the air unit's times. */
static inline int fpvos_lat_shown(fpvos_latency *l, uint64_t key, uint32_t decoder_us, uint32_t panel_us) {
    return fpvos_lat_take(l, key, decoder_us, panel_us, 0);
}

/* The time in ms that `percent` of the pictures stayed within, to a quarter of a ms */
static inline double fpvos_lat_ms(const fpvos_lat_stats *s, int stage, unsigned percent) {
    uint64_t seen = 0u;
    for (uint32_t i = 0; s->n && i < FPVOS_LAT_STEPS; i++) {
        seen += s->hist[stage][i];
        if (seen * 100u >= (uint64_t)s->n * percent) return (i + 0.5) * FPVOS_LAT_STEP_US / 1000.0;
    }
    return 0.0;
}

static inline void fpvos_lat_clear(fpvos_lat_stats *s) { memset(s, 0, sizeof *s); }

#endif /* FPVOS_LATENCY_H */
