/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_ARENA_INCLUDED
#define FPVOS_ARENA_INCLUDED

/* fpvOS's ARENA HUD (HUD Style ARENA, ARENA FULL): what its two panels say, ported from kestrel-gnd ui/arena.cpp
 * (GPL-3.0). Words, colours, the bars' parts and where each sits, in fpvOS's world units; no drawing. What this
 * receiver has no reading for (SNR, so the link's health in percent and its strip; the gain figures; LDPC; the air
 * unit's and the ground's shares of the latency) is left out, as fpvOS leaves out what a receiver has not. */

#include <stdint.h>
#include <stdio.h>

#define FPVOS_ARENA_ROWS    6
#define FPVOS_ARENA_BARS    2
#define FPVOS_ARENA_WIDTH   0.85f /* a bar */
#define FPVOS_ARENA_SEGMENT 0.02f
#define FPVOS_ARENA_SPACING 0.005f

typedef struct {
    float y, size;         /* the line's bottom above the first bar, its height */
    char text[80], lead[16]; /* lead: a mode flag before the text */
    uint32_t rgb, lead_rgb;
} fpvos_arena_row;

typedef struct {
    float y, height, value; /* value: how much of the bar is lit */
    uint32_t rgb;
} fpvos_arena_part; /* parts at the same y make one bar, lit one after the other */

typedef struct {
    fpvos_arena_row row[FPVOS_ARENA_ROWS];
    fpvos_arena_part part[5];
    int rows, parts;
} fpvos_arena_panel;

typedef struct {
    int full;
    /* the video */
    int video_active, width, height, fps;
    float mbps, latency_ms; /* latency <= 0: not measured */
    /* the link */
    int connected, mcs; /* mcs: as labelled, -1..10; -99: none yet */
    int standby;
    char power[16];     /* empty: "--" */
    float rx_mbps;      /* <= 0: not known */
    int freq_mhz, width_mhz;
    uint32_t data, live; /* the theme's two colours */
} fpvos_arena_input;

#define FPVOS_ARENA_AMBER  0xffbf33u
#define FPVOS_ARENA_YELLOW 0xffcc00u
#define FPVOS_ARENA_RED    0xe63333u

static inline uint32_t fpvos_arena_times(uint32_t c, float k) {
    return (uint32_t)((float)(c >> 16 & 255) * k + 0.5f) << 16 | (uint32_t)((float)(c >> 8 & 255) * k + 0.5f) << 8 |
           (uint32_t)((float)(c & 255) * k + 0.5f);
}

/* the radio's seven MCS rungs, as labelled; -1: below them or none */
static inline int fpvos_arena_rung(int mcs) {
    static const int ladder[7] = { -1, 0, 3, 5, 6, 8, 10 };
    int r = -1;
    for (int i = 0; i < 7; i++)
        if (mcs >= ladder[i]) r = i;
    return r;
}

/* how many of `total` segments each part lights, as fpvOS counts them: past the end, every part is cut */
static inline void fpvos_arena_segments(const float *value, int n, int total, int *out) {
    int sum = 0;
    for (int i = 0; i < n; i++) out[i] = (int)(value[i] * (float)total), sum += out[i];
    if (sum > total)
        for (int i = 0; i < n; i++) out[i] = (int)((float)out[i] * ((float)total / (float)sum));
}

static inline fpvos_arena_row *fpvos_arena_add(fpvos_arena_panel *p, float y, float size, uint32_t rgb) {
    fpvos_arena_row *r = &p->row[p->rows++];
    r->y = y, r->size = size, r->rgb = rgb, r->text[0] = r->lead[0] = 0, r->lead_rgb = 0;
    return r;
}

static inline void fpvos_arena_left(const fpvos_arena_input *in, fpvos_arena_panel *p) {
    const float dim = in->video_active ? 1.0f : 0.5f;
    const uint32_t white = fpvos_arena_times(0xffffff, dim);
    p->rows = 0;
    /* the health bar, of 50 ms: a receiver with only the total gives it as the first part */
    p->part[0] = (fpvos_arena_part){ 0.0f, 0.04f, in->latency_ms > 0.1f ? in->latency_ms / 50.0f : 0.0f,
                                     fpvos_arena_times(in->data, dim) };
    p->parts = 1;
    float y = 0.07f;
    fpvos_arena_row *r = fpvos_arena_add(p, y, 0.07f, white);
    if (in->video_active && in->latency_ms > 0) snprintf(r->text, sizeof r->text, "LATENCY (gnd): %.1fms", (double)in->latency_ms);
    else snprintf(r->text, sizeof r->text, "LATENCY (gnd): --");
    y += 0.085f;
    r = fpvos_arena_add(p, y, 0.07f, white);
    if (in->video_active)
        snprintf(r->text, sizeof r->text, "%dx%d | %d FPS | %.1f Mbps", in->width, in->height, in->fps, (double)in->mbps);
    else snprintf(r->text, sizeof r->text, "- | 0 FPS | 0.0 Mbps");
}

static inline void fpvos_arena_right(const fpvos_arena_input *in, fpvos_arena_panel *p) {
    const float dim = in->connected ? 1.0f : 0.5f;
    const uint32_t white = fpvos_arena_times(0xffffff, dim);
    const int rung = fpvos_arena_rung(in->mcs);
    const float gauge = 0.045f, thin = gauge * 0.26f, gap = gauge * 0.14f, main_h = gauge - thin - gap;
    p->rows = 0, p->parts = 1;
    if (in->connected) {
        const float level = rung < 0 ? 0.0f : (float)(rung + 1) / 7.0f;
        const uint32_t c = level > 0.6f ? in->data : level > 0.35f ? FPVOS_ARENA_YELLOW : FPVOS_ARENA_RED;
        p->part[0] = (fpvos_arena_part){ thin + gap, main_h, level, fpvos_arena_times(c, dim) };
    } else p->part[0] = (fpvos_arena_part){ thin + gap, main_h, 1.0f, fpvos_arena_times(FPVOS_ARENA_AMBER, dim) };
    float y = gauge + 0.03f;
    const float step = 0.085f;
    const char *power = in->power[0] ? in->power : "--";
    fpvos_arena_row *r = fpvos_arena_add(p, y, 0.07f, white);
    if (in->connected) {
        if (in->full) snprintf(r->text, sizeof r->text, "LINK");
        else snprintf(r->text, sizeof r->text, "LINK  %s", power);
        if (in->standby) snprintf(r->lead, sizeof r->lead, "STANDBY | "), r->lead_rgb = FPVOS_ARENA_AMBER;
    } else {
        snprintf(r->text, sizeof r->text, "LINK 0%%");
        snprintf(r->lead, sizeof r->lead, "IDLE | "), r->lead_rgb = fpvos_arena_times(FPVOS_ARENA_AMBER, dim);
    }
    y += step;
    if (in->full && in->connected) {
        r = fpvos_arena_add(p, y, 0.07f, white);
        snprintf(r->text, sizeof r->text, "PWR: %s", power);
        y += step;
    }
    r = fpvos_arena_add(p, y, 0.07f, white);
    if (in->mcs < -1) snprintf(r->text, sizeof r->text, "RX MCS-");
    else if (in->rx_mbps > 0) snprintf(r->text, sizeof r->text, "RX MCS%d  %.2f Mbps", in->mcs, (double)in->rx_mbps);
    else snprintf(r->text, sizeof r->text, "RX MCS%d", in->mcs);
    y += step;
    if (in->full && in->width_mhz > 0) {
        r = fpvos_arena_add(p, y, 0.07f, white);
        if (in->freq_mhz > 0) snprintf(r->text, sizeof r->text, "%d MHz  BW: %d MHz", in->freq_mhz, in->width_mhz);
        else snprintf(r->text, sizeof r->text, "BW: %d MHz", in->width_mhz);
    }
}

#endif /* FPVOS_ARENA_INCLUDED */
