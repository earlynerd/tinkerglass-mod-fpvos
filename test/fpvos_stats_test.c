/*
 * fpvos_stats_test.c — pictures of known timing through the Stats screen's figures.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "fpvos_stats.h"

static fpvos_stats S;
static fpvos_stats_view V;

static int near(double a, double b) { return fabs(a - b) < 0.6; }

int main(void) {
    fpvos_stats_clear(&S);
    fpvos_stats_build(&S, 1000000u, 10, 0.0f, &V);
    assert(!V.any);

    /* 1000 pictures 10 ms apart, 5 ms in the radio, 2 + 3 around it; 4 lost half way */
    for (int i = 0; i < 1000; i++) {
        fpvos_stats_frame f;
        memset(&f, 0, sizeof f);
        f.t_us = 1000000u + (uint64_t)i * 10000u;
        f.cap_us = 500000u + (uint64_t)i * 10000u;
        f.stage[0] = 2.0f, f.stage[1] = 5.0f, f.stage[2] = 3.0f, f.stage[3] = i % 100 == 0 ? 30.0f : 0.0f;
        f.video_mbps = 8.0f, f.link_mbps = 16.0f, f.air_dbm = 20.0f;
        f.freq_mhz = 5839, f.mcs = 5, f.bw = 4, f.dist_m = 171;
        f.lost = i < 500 ? 0u : 4u;
        f.key = i % 60 == 0;
        fpvos_stats_add(&S, &f);
    }
    fpvos_stats_build(&S, 1000000u + 999u * 10000u, 10, 10.0f, &V);
    assert(V.any && V.pacing);
    assert(near(V.stage_p50[1], 5.0) && near(V.p50, 10.0));
    assert(near(V.fps, 100.0) && near(V.fps_now, 100.0));
    assert(near(V.video_now, 8.0) && near(V.link_now, 16.0) && near(V.link_use, 50.0));
    assert(V.lost_total == 4);
    assert(near(V.on_target_pct, 100.0));
    assert(V.freq_mhz == 5839 && V.mcs_now == 5 && V.dist_now == 171.0f);
    assert(V.worst_col >= 0 && near(V.worst_ms, 40.0));
    int lost_cols = 0, have = 0;
    for (int i = 0; i < FPVOS_STATS_COLS; i++) lost_cols += V.lost[i] != 0, have += V.have[i] != 0;
    assert(lost_cols == 1 && have >= FPVOS_STATS_COLS - 2);

    /* a shorter window has only its own end of it */
    fpvos_stats_build(&S, 1000000u + 999u * 10000u, 2, 10.0f, &V);
    assert(V.lost_total == 0 && near(V.p50, 10.0));
    printf("fpvos_stats_test: ok\n");
    return 0;
}
