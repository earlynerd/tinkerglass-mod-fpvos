/*
 * fpvos_stats.h — fpvOS's Stats screen: its history, the figures worked out from it, and the page.
 *
 * Ported from kestrel-gnd's ui/gallery_stats.cpp, app/ascent_stats.cpp and ui_lvgl/view_stats.cpp (GPL-3.0).
 * Left out, because this receiver does not measure them: slices, resends, exposure and read-out times, the refresh
 * lock. Their places show "--" or nothing, as fpvOS does without them.
 *
 * service/fpvos_stats.c is pure logic with no I/O or clock, for the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_STATS_H
#define FPVOS_STATS_H

#include <stdint.h>

#define FPVOS_STATS_STAGES 4       /* encoder (the air unit), radio, decoder, display */
#define FPVOS_STATS_COLS   240
#define FPVOS_STATS_BINS   30      /* of 2 ms */
#define FPVOS_STATS_SPBINS 8
#define FPVOS_STATS_KEEP   24000u  /* pictures: 190 s at 125 a second */
#define FPVOS_STATS_WINDOWS 5
#define FPVOS_STATS_WINDOW_DEFAULT 2

/* 2, 5, 10, 60 or 180 */
static inline int fpvos_stats_window_s(int i) {
    static const int s[FPVOS_STATS_WINDOWS] = { 2, 5, 10, 60, 180 };
    return s[i < 0 ? 0 : i >= FPVOS_STATS_WINDOWS ? FPVOS_STATS_WINDOWS - 1 : i];
}
/* how often the view is worked out anew */
static inline uint64_t fpvos_stats_period_us(int window) {
    const int s = fpvos_stats_window_s(window);
    return s <= 10 ? 250000u : s <= 60 ? 500000u : 1000000u;
}

/* One picture that reached the screen, with what the link was at then */
typedef struct {
    uint64_t t_us;                    /* when it was shown */
    uint64_t cap_us;                  /* captured, the air unit's clock; 0: not known */
    float    stage[FPVOS_STATS_STAGES]; /* ms */
    float    video_mbps, link_mbps;
    float    air_dbm;                 /* 0: not known */
    uint32_t lost;                    /* pictures lost so far, all told */
    uint16_t skipped;                 /* decoded ones the screen never showed, before this one */
    uint16_t freq_mhz;                /* 0: not known */
    int32_t  dist_m;                  /* -1: not known */
    int8_t   mcs;                     /* as fpvOS counts them, the named MCS + 2; -1: not known */
    int8_t   bw;                      /* 0..5: 1.25, 2.5, 5, 10, 20, 40 MHz; -1: not known */
    uint8_t  key;                     /* a keyframe */
} fpvos_stats_frame;

typedef struct {
    fpvos_stats_frame f[FPVOS_STATS_KEEP];
    uint32_t head, n;                 /* the next to write, and how many are held */
} fpvos_stats;

typedef struct fpvos_stats_view {
    int      window_s;
    uint64_t col_us;
    int      any, pacing;
    float    stage[FPVOS_STATS_STAGES][FPVOS_STATS_COLS];
    float    total[FPVOS_STATS_COLS], tmax[FPVOS_STATS_COLS], kmax[FPVOS_STATS_COLS];
    float    video[FPVOS_STATS_COLS], link[FPVOS_STATS_COLS], air_dbm[FPVOS_STATS_COLS];
    float    dist[FPVOS_STATS_COLS];
    uint16_t freq[FPVOS_STATS_COLS], bw_col_x10[FPVOS_STATS_COLS];
    int8_t   mcs[FPVOS_STATS_COLS];
    uint8_t  have[FPVOS_STATS_COLS], key[FPVOS_STATS_COLS], dist_have[FPVOS_STATS_COLS];
    uint8_t  skip[FPVOS_STATS_COLS], lost[FPVOS_STATS_COLS];
    uint32_t hist[FPVOS_STATS_BINS];
    float    stage_p50[FPVOS_STATS_STAGES];
    float    p50, p99, worst_ms;
    float    fps, fps_now, fps_dec_now;
    int      worst_col;               /* -1: none */
    float    video_now, link_now, link_use;
    float    air_dbm_now, dist_now, dist_max; /* dist_now -1: not known */
    int      mcs_now, freq_mhz, bw_idx;
    uint32_t lost_total, skipped;
    uint32_t sp[FPVOS_STATS_SPBINS], sp_n; /* pictures by how long they stayed on the screen against the camera's gap */
    float    sp_src_ms, on_target_pct;
    int      sp_src_nominal;
    /* set by the caller after fpvos_stats_build() */
    float    refresh_ms;              /* 0: not known */
    float    screen_hz;
    int      screen_w, screen_h, screen_mode_hz;
    int      vtx_temp_c, vrx_temp_c;  /* -1: not known */
    int      video_h;                 /* 0: not known */
} fpvos_stats_view;

void fpvos_stats_clear(fpvos_stats *s);
void fpvos_stats_add(fpvos_stats *s, const fpvos_stats_frame *f);
/* The last `window_s` seconds before `now`. `src_ms_nominal`: the camera's gap, used with too few capture times to
 * measure it; 0: not known. */
void fpvos_stats_build(const fpvos_stats *s, uint64_t now, int window_s, float src_ms_nominal, fpvos_stats_view *v);

#endif /* FPVOS_STATS_H */
