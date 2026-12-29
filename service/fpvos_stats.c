/*
 * The figures of fpvOS's Stats screen (include/fpvos_stats.h): kestrel-gnd's build_stats (ui/gallery_stats.cpp,
 * GPL-3.0), without the slices and resends this receiver does not have.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "fpvos_stats.h"

#include <math.h>
#include <string.h>

#define TOT_BINS 2001 /* of 0.1 ms */
#define ST_BINS  1001
#define GAP_BINS 5001 /* of 10 us */

void fpvos_stats_clear(fpvos_stats *s) { s->head = s->n = 0u; }

void fpvos_stats_add(fpvos_stats *s, const fpvos_stats_frame *f) {
    s->f[s->head] = *f;
    s->head = (s->head + 1u) % FPVOS_STATS_KEEP;
    if (s->n < FPVOS_STATS_KEEP) s->n++;
}

/* the centre of the bin that `q` of the `n` values do not go beyond */
static float hist_pct(const uint32_t *h, int bins, float width, uint32_t n, float q) {
    if (!n) return 0.0f;
    uint32_t target = (uint32_t)((float)n * q), seen = 0u;
    if (target > n - 1u) target = n - 1u;
    for (int i = 0; i < bins; i++) {
        seen += h[i];
        if (seen > target) return ((float)i + 0.5f) * width;
    }
    return (float)bins * width;
}

static int bin_of(float ms, float width, int bins) {
    const int i = (int)(ms / width);
    return i < 0 ? 0 : i >= bins ? bins - 1 : i;
}

static const float BW_MHZ[6] = { 1.25f, 2.5f, 5.0f, 10.0f, 20.0f, 40.0f };

void fpvos_stats_build(const fpvos_stats *s, uint64_t now, int window_s, float src_ms_nominal, fpvos_stats_view *v) {
    static uint32_t tot_h[TOT_BINS], st_h[FPVOS_STATS_STAGES][ST_BINS], gap_h[GAP_BINS];
    static uint32_t count[FPVOS_STATS_COLS];
    memset(v, 0, sizeof *v);
    memset(tot_h, 0, sizeof tot_h);
    memset(st_h, 0, sizeof st_h);
    memset(gap_h, 0, sizeof gap_h);
    memset(count, 0, sizeof count);
    v->window_s = window_s;
    v->worst_col = -1;
    v->dist_now = -1.0f;
    v->mcs_now = v->bw_idx = -1;
    v->vtx_temp_c = v->vrx_temp_c = -1;
    for (int i = 0; i < FPVOS_STATS_COLS; i++) v->mcs[i] = -1;
    const uint64_t win = (uint64_t)window_s * 1000000u;
    v->col_us = win / FPVOS_STATS_COLS;
    const int64_t g0 = (int64_t)(now / v->col_us) - (FPVOS_STATS_COLS - 1);
    const uint64_t t0 = now > win ? now - win : 0u;
    const uint32_t first = (s->head + FPVOS_STATS_KEEP - s->n) % FPVOS_STATS_KEEP;

    uint32_t n = 0u, n_recent = 0u, skipped_recent = 0u, gap_n = 0u, stage_seen[FPVOS_STATS_STAGES] = { 0 };
    uint32_t l_n = 0u, prev_lost = 0u;
    double v_all = 0.0, l_all = 0.0;
    uint64_t first_t = 0u, prev_cap = 0u;
    int have_prev = 0;
    for (uint32_t k = 0; k < s->n; k++) {
        const fpvos_stats_frame *f = &s->f[(first + k) % FPVOS_STATS_KEEP];
        float tot = 0.0f;
        for (int i = 0; i < FPVOS_STATS_STAGES; i++) tot += f->stage[i];
        const int counted = have_prev && tot > 0.0f && f->lost >= prev_lost;
        const uint32_t lost = counted ? f->lost - prev_lost : 0u;
        if (tot > 0.0f) have_prev = 1, prev_lost = f->lost;
        if (f->t_us < t0) continue;
        const int64_t col = (int64_t)(f->t_us / v->col_us) - g0;
        if (col < 0) continue;
        const int c = col > FPVOS_STATS_COLS - 1 ? FPVOS_STATS_COLS - 1 : (int)col;
        /* also from the ones with no times of their own */
        if (lost) v->lost[c] = 1, v->lost_total += lost;
        if (f->skipped) v->skip[c] = 1, v->skipped += f->skipped;
        if (tot <= 0.0f) continue;

        if (!n) first_t = f->t_us;
        n++;
        count[c]++;
        v->have[c] = 1;
        for (int i = 0; i < FPVOS_STATS_STAGES; i++) {
            v->stage[i][c] += f->stage[i];
            st_h[i][bin_of(f->stage[i], 0.1f, ST_BINS)]++;
            if (f->stage[i] > 0.0f) stage_seen[i] = 1u;
        }
        v->total[c] += tot;
        if (tot > v->tmax[c]) v->tmax[c] = tot;
        if (f->key) {
            v->key[c] = 1;
            if (tot > v->kmax[c]) v->kmax[c] = tot;
        }
        v->video[c] += f->video_mbps;
        v->link[c] += f->link_mbps;
        v->mcs[c] = f->mcs;
        if (f->bw >= 0 && f->bw < 6) v->bw_col_x10[c] = (uint16_t)(BW_MHZ[f->bw] * 10.0f);
        if (f->air_dbm != 0.0f) v->air_dbm[c] = f->air_dbm;
        if (f->freq_mhz) v->freq[c] = f->freq_mhz;
        if (f->dist_m >= 0) {
            v->dist[c] = (float)f->dist_m;
            v->dist_have[c] = 1;
            if ((float)f->dist_m > v->dist_max) v->dist_max = (float)f->dist_m;
        }
        tot_h[bin_of(tot, 0.1f, TOT_BINS)]++;
        if (tot > v->worst_ms) v->worst_ms = tot;
        v_all += f->video_mbps;
        if (f->link_mbps > 0.0f) l_all += f->link_mbps, l_n++;
        if (f->t_us + 2000000u > now) n_recent++, skipped_recent += f->skipped;
        if (f->cap_us && prev_cap && f->cap_us > prev_cap) {
            gap_h[bin_of((float)(f->cap_us - prev_cap) / 1000.0f, 0.01f, GAP_BINS)]++;
            gap_n++;
        }
        prev_cap = f->cap_us;
        v->video_now = f->video_mbps;
        v->link_now = f->link_mbps;
        v->mcs_now = f->mcs;
        v->freq_mhz = f->freq_mhz;
        v->bw_idx = f->bw;
        v->air_dbm_now = f->air_dbm;
        v->dist_now = (float)f->dist_m;
    }
    if (!n) return;
    v->any = 1;
    float tmax = 0.0f;
    for (int c = 0; c < FPVOS_STATS_COLS; c++) {
        if (!count[c]) continue;
        const float d = (float)count[c];
        for (int i = 0; i < FPVOS_STATS_STAGES; i++) v->stage[i][c] /= d;
        v->total[c] /= d;
        v->video[c] /= d;
        v->link[c] /= d;
        /* the newest column is still filling and is not drawn */
        if (c < FPVOS_STATS_COLS - 1 && v->tmax[c] > tmax) tmax = v->tmax[c], v->worst_col = c;
    }
    for (int i = 0; i < FPVOS_STATS_BINS; i++)
        for (int k = i * 20; k < (i == FPVOS_STATS_BINS - 1 ? TOT_BINS : (i + 1) * 20); k++) v->hist[i] += tot_h[k];
    v->p50 = hist_pct(tot_h, TOT_BINS, 0.1f, n, 0.5f);
    v->p99 = hist_pct(tot_h, TOT_BINS, 0.1f, n, 0.99f);
    for (int i = 0; i < FPVOS_STATS_STAGES; i++)
        v->stage_p50[i] = stage_seen[i] ? hist_pct(st_h[i], ST_BINS, 0.1f, n, 0.5f) : 0.0f;
    float span = (float)(now - first_t) / 1e6f;
    if (span > (float)window_s) span = (float)window_s;
    if (span < 1.0f) span = 1.0f;
    v->fps = (float)n / span;
    const float recent = span < 2.0f ? span : 2.0f;
    v->fps_now = (float)n_recent / recent;
    v->fps_dec_now = (float)(n_recent + skipped_recent) / recent;
    if (l_n && l_all > 0.0) v->link_use = (float)(100.0 * (v_all / n) / (l_all / l_n));

    /* the frame spacing: how long each picture stayed, against the gap the camera took them at */
    float src = 0.0f;
    if (gap_n >= 10u) src = hist_pct(gap_h, GAP_BINS, 0.01f, gap_n, 0.5f);
    else if (src_ms_nominal > 0.0f) src = src_ms_nominal, v->sp_src_nominal = 1;
    if (src <= 0.0f) return;
    v->sp_src_ms = src;
    uint64_t prev_shown = 0u;
    for (uint32_t k = 0; k < s->n; k++) {
        const fpvos_stats_frame *f = &s->f[(first + k) % FPVOS_STATS_KEEP];
        if (f->t_us < t0 || f->t_us <= prev_shown) continue;
        if (prev_shown) {
            const float d = (float)(f->t_us - prev_shown) / 1000.0f;
            const int b = d < src - 1.5f ? 0 : d < src - 0.3f ? 1 : d <= src + 0.3f ? 2 : d <= src + 1.5f ? 3
                        : d <= 1.5f * src ? 4 : d <= 2.5f * src ? 5 : d <= 3.5f * src ? 6 : 7;
            v->sp[b]++;
            v->sp_n++;
        }
        prev_shown = f->t_us;
    }
    if (v->sp_n >= 10u) v->pacing = 1, v->on_target_pct = 100.0f * (float)v->sp[2] / (float)v->sp_n;
}
