/*
 * fpvOS's Stats screen, drawn: kestrel-gnd's View::draw_stats_page (ui_lvgl/view_stats.cpp, GPL-3.0) on our layer. The
 * same 680 x 383 box, colours and positions. The live picture's box is left see-through here; the caller has the video
 * layer under it scaled into the box (fpvos_video_slot).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "fpvos_hud.h"
#include "fpvos_stats.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define kx0 42.0f
#define kx1 418.0f
#define kchY 84.0f
#define kchH 128.0f
#define kbase (kchY + kchH)
#define klb 300.0f
#define klh 46.0f
#define krow (klb + 6.0f)
#define krh 11.0f
#define krp 13.0f
#define khx 464.0f
#define khy 166.0f
#define khw 208.0f
#define khh 46.0f

#define LIME    0xb2ff00u
#define VIOLET  0xc694ffu
#define AMBER   0xf2c94cu
#define RED     0xff4c4cu
#define MAGENTA 0xff6bdbu
#define WHITE   0xffffffu
#define EXPCOL  0x99adcfu
#define DARK    0x0f111au

static const uint32_t STAGE[FPVOS_STATS_STAGES] = { 0xff6b6bu, 0x19d4a3u, 0xf2c94cu, 0xff894cu };

typedef struct {
    fpvos_hud *h;
    uint32_t *px;
    float m, oy, fs;
    fpvos_hud_theme_colours th;
    uint32_t panel;
} page;

static float X(const page *p, float a) { return a * p->m; }
static float Y(const page *p, float a) { return p->oy + a * p->m; }

/* a rectangle in screen pixels */
static void fill(const page *p, float x, float y, float w, float h, uint32_t c, float a) {
    if (w <= 0 || h <= 0 || a <= 0.003f) return;
    fpvos_hud_box(p->px, (int)lroundf(x), (int)lroundf(y), (int)lroundf(x + w), (int)lroundf(y + h), c, a);
}
/* one in the page's box units */
static void box(const page *p, float x, float y, float w, float h, uint32_t c, float a) {
    fill(p, X(p, x), Y(p, y), w * p->m, h * p->m, c, a);
}
/* align: 0 from x, 1 centred on it, 2 ending at it; x and y in screen pixels, size in the page's font units */
static void text(const page *p, const char *s, float x, float y, float size, int align, uint32_t c) {
    fpvos_hud_label(p->h, p->px, (int)lroundf(size * p->fs), x, y, align, s, c, 1.0f);
}
static float tw(const page *p, const char *s, float size) { return fpvos_hud_advance(p->h, (int)lroundf(size * p->fs), s); }

static void dashed_h(const page *p, float xa, float xb, float y, float t, float dash, float gap, uint32_t c, float a) {
    for (float x = xa; x < xb; x += dash + gap) box(p, x, y - t * 0.5f, fminf(dash, xb - x), t, c, a);
}
static void dashed_v(const page *p, float x, float ya, float yb, float t, float dash, float gap, uint32_t c, float a) {
    for (float y = ya; y < yb; y += dash + gap) box(p, x - t * 0.5f, y, t, fminf(dash, yb - y), c, a);
}

static uint32_t mix(uint32_t c, float toward_white, float scale) {
    uint32_t out = 0u;
    for (int sh = 0; sh < 24; sh += 8) {
        const float v = (float)(c >> sh & 255u);
        float r = v * scale + (255.0f - v * scale) * toward_white;
        out |= (uint32_t)(r < 0 ? 0 : r > 255 ? 255 : r) << sh;
    }
    return out;
}
static uint32_t pale(uint32_t c) { return mix(c, 0.5f, 1.0f); }

static float clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }
static float ramp(float x, float lo, float hi) { return 2.0f * clampf((x - lo) / (hi - lo), 0.0f, 1.0f) - 1.0f; }

/* a settings row's colour: its stage's, more saturated, lighter for t > 0 and darker for t < 0 */
static uint32_t shade(uint32_t base, float t) {
    t = clampf(t, -1.0f, 1.0f);
    const float r = (float)(base >> 16 & 255u), g = (float)(base >> 8 & 255u), b = (float)(base & 255u);
    const float grey = (r + g + b) / 3.0f, in[3] = { r, g, b };
    uint32_t out = 0u;
    for (int i = 0; i < 3; i++) {
        const float x = clampf(grey + (in[i] - grey) * 1.25f, 0.0f, 255.0f);
        const float v = t >= 0 ? x + (255.0f - x) * 0.32f * t : x * (1.0f + 0.42f * t);
        out = out << 8 | (uint32_t)clampf(v, 0.0f, 255.0f);
    }
    return out;
}

/* ---- the link's settings, a row each: a segment per run of one value, the value written in it ---- */
enum { ROW_MCS, ROW_FREQ, ROW_BW, ROW_AIR, ROWS };

static int row_value(const fpvos_stats_view *v, int r, int i) {
    if (i < 0) return 0;
    switch (r) {
    case ROW_MCS: return v->mcs[i] + 1;
    case ROW_FREQ: return v->freq[i];
    case ROW_BW: return (v->bw_col_x10[i] + 5) / 10;
    default: return (int)(v->air_dbm[i] + 0.5f);
    }
}

static void row(const page *p, const fpvos_stats_view *v, const int *held, int r) {
    const int Cd = FPVOS_STATS_COLS - 1;
    const float colw = (kx1 - kx0) / (float)Cd, y = krow + (float)r * krp;
    float row_end = 0;
    int i = 0;
    while (i < Cd) {
        const int val = row_value(v, r, held[i]);
        if (!val) { i++; continue; }
        int j = i;
        while (j + 1 < Cd) {
            const int next = row_value(v, r, held[j + 1]);
            if (next != val && !(r == ROW_MCS && !next)) break;
            j++;
        }
        const float xa = kx0 + (float)i * colw, xb = j == Cd - 1 ? kx1 : kx0 + (float)(j + 1) * colw;
        uint32_t col;
        char t[24], num[16];
        switch (r) {
        case ROW_MCS:
            col = shade(STAGE[1], -ramp((float)(val - 1), 0, 13));
            snprintf(t, sizeof t, "MCS %d", val - 1 - 2);
            break;
        case ROW_FREQ:
            col = shade(STAGE[0], -ramp((float)val, 5650, 5900));
            snprintf(t, sizeof t, "%d", val);
            break;
        case ROW_BW:
            col = shade(STAGE[2], -ramp(log2f((float)val), log2f(5.0f), log2f(40.0f)));
            snprintf(t, sizeof t, "%d MHz", val);
            break;
        default: {
            col = shade(STAGE[3], -ramp((float)val, 13, 26));
            const int mw = fpvos_hud_air_mw(0, val, 0);
            if (mw >= 1000) snprintf(t, sizeof t, "%.3g W", mw == 2000 ? 2.5 : mw / 1000.0);
            else snprintf(t, sizeof t, "%d mW", mw);
            break;
        }
        }
        size_t nn = 0;
        for (const char *c = t; *c && nn < sizeof num - 1; c++) {
            if (*c >= '0' && *c <= '9') num[nn++] = *c;
            else if (nn) break;
        }
        num[nn] = 0;
        box(p, xa, y, xb - xa - 0.8f, krh, col, 1);
        box(p, xa, y, xb - xa - 0.8f, 1.4f, mix(col, 0.45f, 1.0f), 0.75f);
        const int light = 0.299f * (float)(col >> 16 & 255u) + 0.587f * (float)(col >> 8 & 255u) + 0.114f * (float)(col & 255u) > 0.55f * 255.0f;
        const float wf = tw(p, t, 9) / p->m, ws = tw(p, num, 9) / p->m;
        const float x0 = fmaxf(xa + 4, row_end + 3);
        if (xb - x0 >= wf + 4) text(p, t, X(p, x0), Y(p, y + 8.5f), 9, 0, light ? DARK : WHITE), row_end = x0 + wf;
        else if (xb - x0 >= ws + 3) text(p, num, X(p, x0), Y(p, y + 8.5f), 9, 0, light ? DARK : WHITE), row_end = x0 + ws;
        else if (j == Cd - 1) text(p, t, X(p, kx1 + 4), Y(p, y + 8.5f), 9, 0, p->th.text);
        else if (xa >= row_end + 2 && xa + ws + 6 <= kx1) {
            /* the number on a dark tag over the segments after it, its edge where the run starts */
            box(p, xa, y, ws + 6, krh, DARK, 0.85f);
            box(p, xa, y, 0.8f, krh, WHITE, 1);
            text(p, num, X(p, xa + 3), Y(p, y + 8.5f), 9, 0, WHITE);
            row_end = xa + ws + 6;
        }
        i = j + 1;
    }
}

/* ---- the slowest slice's timeline and its table ---- */
#define BX0 474.0f
#define BX1 674.0f

static void piece(const page *p, float x, float w, float y, float h, uint32_t col, float ms) {
    box(p, x, y, w, h, col, 1);
    char b[16];
    snprintf(b, sizeof b, "%.1f", ms);
    if (ms >= 0.05f && tw(p, b, 8) / p->m + 1.0f <= w) text(p, b, X(p, x + 0.5f * w), Y(p, y + 0.5f * h + 3.0f), 8, 1, p->panel);
}

static void timeline(const page *p, const fpvos_stats_view *v, const fpvos_stats_view *sh) {
    static const char *const ROW[6] = { "Exp", "Read", "Enc", "RF", "Dec", "Disp" };
    float st[FPVOS_STATS_STAGES], tot = 0;
    for (int i = 0; i < FPVOS_STATS_STAGES; i++) st[i] = sh->stage_p50[i], tot += st[i];
    (void)v;
    text(p, "slice timeline", X(p, 464), Y(p, 240), 11, 0, p->th.quiet);
    if (tot <= 0.05f) return;
    const float k = (BX1 - BX0) / tot;
    float x = BX0;
    for (int i = 0; i < FPVOS_STATS_STAGES; i++) {
        const int disp = i == FPVOS_STATS_STAGES - 1;
        if (st[i] < 0.05f && !disp) continue;
        const float w = fmaxf(st[i] * k, disp ? 1.6f : 0.0f);
        if (w > 0.2f) piece(p, x, w, 250, 16, STAGE[i], st[i]);
        x += w;
        if (!disp) box(p, x - 0.3f, 250, 0.6f, 16, p->panel, 1);
    }
    /* the screen's refreshes over the bar; dotted where its scan-out is mid screen */
    const float P = sh->refresh_ms;
    if (P >= 0.5f) {
        const float v0 = st[0] + st[1] + st[2], mid = 0.5f * P, a0 = v0 - floorf(v0 / P) * P;
        for (float t = a0; t <= tot + 0.01f; t += P) box(p, BX0 + t * k - 0.2f, 248, 0.4f, 20, p->th.text, 0.3f);
        for (float t = a0 + mid - (a0 + mid > P ? P : 0); t <= tot + 0.01f; t += P)
            for (float d = 0; d < 20; d += 2.5f) box(p, BX0 + t * k - 0.2f, 248 + d, 0.4f, fminf(1.2f, 20 - d), p->th.text, 0.3f);
        text(p, "| vblank  : mid-screen", X(p, BX1), Y(p, 240), 8, 2, p->th.quiet);
    }
    box(p, BX0, 282, BX1 - BX0, 0.5f, p->th.quiet, 0.6f);
    for (int t = 0; (float)t <= tot; t += 5) {
        box(p, BX0 + (float)t * k - 0.3f, 282, 0.6f, t % 10 ? 2.0f : 3.0f, p->th.quiet, 0.8f);
        if (t % 10 == 0) {
            char b[16];
            snprintf(b, sizeof b, "%d", t);
            text(p, b, X(p, BX0 + (float)t * k), Y(p, 290), 7.5f, t ? 1 : 0, p->th.quiet);
        }
    }
    text(p, "ms", X(p, BX1), Y(p, 290), 7.5f, 2, p->th.quiet);
    text(p, "slowest slice", X(p, 572), Y(p, 306), 7.5f, 2, p->th.text);
    /* exposure and read-out are not said by the air unit */
    const float val[6] = { 0, 0, st[0], st[1], st[2], st[3] };
    for (int r = 0; r < 6; r++) {
        const float y = 314 + (float)r * 7.0f;
        const uint32_t col = r == 0 ? EXPCOL : r == 1 ? pale(STAGE[0]) : STAGE[r - 2];
        box(p, 464, y - 5, 5, 5, col, 1);
        text(p, ROW[r], X(p, 472), Y(p, y), 7.5f, 0, p->th.text);
        char b[16];
        if (r <= 2 && val[r] <= 0.0f) snprintf(b, sizeof b, "--");
        else snprintf(b, sizeof b, "%.1f", val[r]);
        text(p, b, X(p, 572), Y(p, y), 7.5f, 2, p->th.text);
    }
    box(p, 464, 353, BX1 - 464, 0.5f, p->th.quiet, 0.6f);
    for (int r = 0; r < 2; r++) {
        const float y = 360 + (float)r * 7.0f;
        char b[16];
        snprintf(b, sizeof b, "%.1f", r ? sh->p99 : sh->p50);
        text(p, r ? "p99" : "p50", X(p, 472), Y(p, y), 7.5f, 0, p->th.text);
        text(p, b, X(p, 572), Y(p, y), 7.5f, 2, p->th.text);
    }
    if (st[0] <= 0.0f) text(p, "air unit's part in RF", X(p, BX1), Y(p, 328), 7.5f, 2, p->th.quiet);
}

/* ---- the header ---- */
static void chip(const page *p, float x, const char *label, const char *val) {
    text(p, label, X(p, x), Y(p, 16), 11, 0, p->th.quiet);
    text(p, val, X(p, x), Y(p, 40), 16, 0, p->th.text);
}

static void fig(const page *p, float x, const char *label, const char *val, uint32_t col) {
    text(p, label, X(p, x), Y(p, 62), 10, 0, p->th.quiet);
    text(p, val, X(p, x + tw(p, label, 10) / p->m + 3), Y(p, 62), 10, 0, col);
}

static float temp(const page *p, float right, const char *label, int c) {
    char val[16];
    if (c < 0) snprintf(val, sizeof val, "--");
    else snprintf(val, sizeof val, "%d C", c);
    const float x = right - (tw(p, label, 10) + tw(p, val, 10)) / p->m - 3;
    fig(p, x, label, val, c >= 90 ? RED : c >= 80 ? AMBER : p->th.text);
    return x;
}

static void header(const page *p, const fpvos_stats_view *sh) {
    const float m = p->m;
    char b[48];
    snprintf(b, sizeof b, "%.0f/%.0f", sh->fps_now, sh->fps_dec_now);
    chip(p, kx0, "SHOWN/DECODED", b);
    text(p, "fps", X(p, kx0) + tw(p, b, 16) + 3 * m, Y(p, 40), 10, 0, p->th.quiet);
    snprintf(b, sizeof b, "%.1f", sh->video_now);
    chip(p, 130, "BITRATE", b);
    text(p, "Mbps", X(p, 130) + tw(p, b, 16) + 3 * m, Y(p, 40), 10, 0, p->th.quiet);
    text(p, "SMOOTH", X(p, 190), Y(p, 16), 11, 0, p->th.quiet);
    box(p, 190, 28, 9, 9, !sh->pacing ? p->th.quiet : sh->on_target_pct >= 99.0f ? LIME : sh->on_target_pct >= 95.0f ? AMBER : RED, 1);
    if (sh->pacing) snprintf(b, sizeof b, "%.1f%%", sh->on_target_pct);
    else snprintf(b, sizeof b, "--");
    text(p, b, X(p, 204), Y(p, 40), 16, 0, p->th.text);
    /* the signal-to-noise ratio is not measured here */
    if (sh->freq_mhz > 0 && sh->mcs_now >= 0) snprintf(b, sizeof b, "%d / --", sh->mcs_now - 2);
    else snprintf(b, sizeof b, "--");
    chip(p, 262, "MCS / SNR", b);
    if (sh->freq_mhz > 0) snprintf(b, sizeof b, "%d", sh->freq_mhz);
    else snprintf(b, sizeof b, "--");
    chip(p, 338, "CHANNEL", b);
    static const char *const BW[6] = { "1.25 MHz", "2.5 MHz", "5 MHz", "10 MHz", "20 MHz", "40 MHz" };
    if (sh->freq_mhz > 0 && sh->bw_idx >= 0 && sh->bw_idx < 6)
        text(p, BW[sh->bw_idx], X(p, 338) + tw(p, b, 16) + 4 * m, Y(p, 40), 11, 0, p->th.quiet);

    snprintf(b, sizeof b, "%.0f%%", sh->link_use);
    fig(p, kx0, "LINK USE", b, p->th.text);
    snprintf(b, sizeof b, "%u", sh->lost_total);
    fig(p, 104, "LOST", b, p->th.text);
    fig(p, 104 + (tw(p, "LOST", 10) + tw(p, b, 10)) / m + 3 + 16, "RESENT", "--", p->th.text);
    const float vrx = temp(p, kx1, "VRX TEMP", sh->vrx_temp_c);
    temp(p, vrx - 16, "VTX TEMP", sh->vtx_temp_c);
}

/* ---- the latency chart ---- */
static void latency_chart(const page *p, const fpvos_stats_view *v, const fpvos_stats_view *sh) {
    const float m = p->m;
    const float mx = fmaxf(40.0f, fminf(100.0f, ceilf(sh->p99 * 1.3f / 10.0f) * 10.0f));
#define YL(ms) (kbase - fminf((ms), mx) / mx * kchH)
    char b[96];
    for (int ms = 5; ms <= (int)mx; ms += 5)
        dashed_h(p, kx0, kx1, YL((float)ms), ms % 10 ? 0.8f : 1.0f, 3, 5, p->th.data, ms % 10 ? 0.12f : 0.25f);
    for (int ms = 0; ms <= (int)mx; ms += 5) {
        snprintf(b, sizeof b, "%d", ms);
        text(p, b, X(p, kx0 - 5), Y(p, YL((float)ms)) + 3.2f * m, 8.5f, 2, p->th.quiet);
    }
    text(p, "ms", X(p, kx0 - 5), Y(p, kchY - 6), 11, 2, p->th.quiet);
    text(p, "I", X(p, kx0 - 5), Y(p, kbase + 13), 11, 2, p->th.quiet);
    /* the frame spacing, over the chart */
    float x = X(p, kx0);
    text(p, "frame spacing", x, Y(p, kchY - 6), 9, 0, p->th.quiet);
    x += tw(p, "frame spacing", 9) + 7 * m;
    if (sh->pacing && sh->sp_n && sh->sp_src_ms > 0) {
        const float n = (float)sh->sp_n;
        snprintf(b, sizeof b, "on target %.1f%%", sh->on_target_pct);
        text(p, b, x, Y(p, kchY - 6), 9, 0, p->th.text);
        x += tw(p, b, 9) + 7 * m;
        snprintf(b, sizeof b, "early %.1f%%   late %.1f%%   a frame late %.1f%%   later %.1f%%   at %.0f fps%s",
                 100.0f * (float)(sh->sp[0] + sh->sp[1]) / n, 100.0f * (float)(sh->sp[3] + sh->sp[4]) / n,
                 100.0f * (float)sh->sp[5] / n, 100.0f * (float)(sh->sp[6] + sh->sp[7]) / n, 1000.0f / sh->sp_src_ms,
                 sh->sp_src_nominal ? " (nominal)" : "");
        text(p, b, x, Y(p, kchY - 6), 9, 0, p->th.quiet);
    } else {
        text(p, "n/a (needs vsync)", x, Y(p, kchY - 6), 9, 0, p->th.quiet);
    }
    /* the key, along the chart's top right */
    const float kw = tw(p, "keyframe", 11) / m;
    text(p, "keyframe", X(p, kx1), Y(p, kchY + 14), 11, 2, p->th.quiet);
    box(p, kx1 - kw - 8.5f, kchY + 14 - 7, 1.0f, 7, AMBER, 0.7f);
    box(p, kx1 - kw - 11, kchY + 14 - 10.5f, 6, 4, AMBER, 1);
    const float sx = kx1 - kw - 20, sw = tw(p, "skipped", 11) / m;
    text(p, "skipped", X(p, sx), Y(p, kchY + 14), 11, 2, p->th.quiet);
    box(p, sx - sw - 6, kchY + 14 - 8, 1.6f, 8, RED, 1);

    const int C = FPVOS_STATS_COLS, Cd = C - 1; /* the newest column is still filling: not drawn */
    const float colw = (kx1 - kx0) / (float)Cd;
#define CX(i) (kx0 + (float)(i) * colw)
    /* the stages stacked, the total over them */
    for (int i = 0; i < Cd; i++) {
        if (!v->have[i]) continue;
        float acc = 0;
        for (int k = 0; k < FPVOS_STATS_STAGES; k++) {
            const float st = v->stage[k][i];
            box(p, CX(i), YL(acc + st), colw + 0.4f, YL(acc) - YL(acc + st), STAGE[k], 0.8f);
            acc += st;
        }
        box(p, CX(i), YL(v->total[i]) - 0.6f, colw + 0.4f, 1.2f, WHITE, 0.9f);
        if (v->kmax[i] > 0) { /* a keyframe: a stem up to its own latency, a dot on top */
            const float xc = CX(i) + colw * 0.5f;
            if (v->kmax[i] > v->total[i]) box(p, xc - 0.5f, YL(v->kmax[i]), 1.0f, YL(v->total[i]) - YL(v->kmax[i]), AMBER, 0.7f);
            box(p, xc - 2.2f, YL(v->kmax[i]) - 1.3f, 4.4f, 2.6f, AMBER, 1);
            box(p, xc - 1.3f, YL(v->kmax[i]) - 2.2f, 2.6f, 4.4f, AMBER, 1);
        }
    }
    dashed_h(p, kx0, kx1, YL(sh->p50), 1.2f, 7, 4, p->th.data, 1);
    dashed_h(p, kx0, kx1, YL(sh->p99), 1.2f, 7, 4, AMBER, 1);
    text(p, "p50", X(p, kx1 + 4), Y(p, YL(sh->p50)) + 4 * m, 11, 0, p->th.data);
    text(p, "p99", X(p, kx1 + 4), Y(p, YL(sh->p99)) + 4 * m, 11, 0, AMBER);
    /* the worst moment, if it stands out from the rest */
    if (v->worst_col >= 0 && v->tmax[v->worst_col] > fmaxf(2.2f * v->p50, v->p50 + 15.0f)) {
        const float wx = CX(v->worst_col) + colw * 0.5f;
        dashed_v(p, wx, kchY - 4, kbase, 1.2f, 4, 3, RED, 1);
        const int left = wx > kx1 - 70;
        text(p, "worst", X(p, left ? wx - 4 : wx + 4), Y(p, kchY + 11), 11, left ? 2 : 0, RED);
    }
    int keys = 0, have = 0;
    for (int i = 0; i < C; i++) keys += v->key[i] != 0, have += v->have[i] != 0;
    if (keys * 10 < have * 7)
        for (int i = 0; i < Cd; i++)
            if (v->key[i]) box(p, CX(i) + colw * 0.5f - 1, kbase + 6, 2, 7, p->th.quiet, 1);
    for (int i = 0; i < Cd; i++)
        if (v->skip[i]) box(p, CX(i) + colw * 0.5f - 0.8f, kchY, 1.6f, 6, RED, 1);
#undef YL
}

/* ---- the link's lane and its settings' rows ---- */
typedef struct { float y; char t[20]; uint32_t col; } figure;

static void link_lane(const page *p, const fpvos_stats_view *v, const fpvos_stats_view *sh) {
    const float m = p->m;
    const int Cd = FPVOS_STATS_COLS - 1;
    const float colw = (kx1 - kx0) / (float)Cd;
    /* a column without a picture holds the last one before it, up to 250 ms */
    int held[FPVOS_STATS_COLS];
    const int hold = v->col_us ? (int)(250000u / v->col_us) : 0;
    for (int i = 0, last = -1; i < FPVOS_STATS_COLS; i++) {
        if (v->have[i]) last = i;
        held[i] = last >= 0 && i - last <= hold ? last : -1;
    }
    float lmx = 40.0f;
    for (int i = 0; i < Cd; i++)
        if (v->have[i]) lmx = fmaxf(lmx, fmaxf(v->video[i], fmaxf(v->link[i], (float)v->bw_col_x10[i] / 10.0f)));
    lmx = ceilf(lmx / 20.0f) * 20.0f;
#define YK(mbps) (klb - fminf((mbps), lmx) / lmx * klh)
    char b[24];
    const int step = lmx <= 40.5f ? 10 : lmx <= 80.5f ? 20 : 40;
    for (int mb = step; mb <= (int)(lmx + 0.5f); mb += step)
        dashed_h(p, kx0, kx1, YK((float)mb), mb % 20 ? 0.8f : 1.0f, 3, 5, p->th.quiet, mb % 20 ? 0.2f : 0.4f);
    text(p, "Mbps", X(p, kx0 - 5), Y(p, klb - klh - 7), 11, 2, p->th.quiet);
    for (int mb = 0; mb <= (int)(lmx + 0.5f); mb += 2 * step) {
        snprintf(b, sizeof b, "%d", mb);
        text(p, b, X(p, kx0 - 5), Y(p, YK((float)mb)) + 3.2f * m, 9, 2, p->th.quiet);
    }
    static const char *const KEY[4] = { "video rate", "link capacity", "lost pictures", "distance" };
    const uint32_t col[4] = { p->th.data, WHITE, RED, VIOLET };
    float kx = kx0;
    for (int i = 0; i < 4; i++) {
        if (i == 0) box(p, kx, klb - klh - 15, 10, 8, col[i], 0.55f);
        else if (i == 2) box(p, kx + 4, klb - klh - 16, 2.4f, 9, col[i], 1);
        else box(p, kx, klb - klh - 11.5f, 10, 1.6f, col[i], 1);
        text(p, KEY[i], X(p, kx + 14), Y(p, klb - klh - 7), 11, 0, p->th.text);
        kx += 14 + tw(p, KEY[i], 11) / m + 4 + 14;
    }
    static const float SCALE[] = { 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 20000 };
    float dmx = 10.0f;
    for (unsigned i = 0; i < sizeof SCALE / sizeof SCALE[0]; i++)
        if (SCALE[i] >= v->dist_max) { dmx = SCALE[i]; break; }
    for (int i = 0; i < Cd; i++) {
        const int h = held[i];
        if (h < 0) continue;
        box(p, CX(i), YK(v->video[h]), colw + 0.4f, klb - YK(v->video[h]), p->th.data, 0.5f);
        box(p, CX(i), YK(v->link[h]) - 0.5f, colw + 0.4f, 1.0f, WHITE, 0.7f);
        if (v->dist_have[h]) box(p, CX(i), klb - fminf(v->dist[h], dmx) / dmx * klh - 0.6f, colw + 0.4f, 1.2f, VIOLET, 0.95f);
    }
    for (int i = 0; i < Cd; i++)
        if (v->lost[i]) box(p, CX(i) + colw * 0.5f - 1.5f, klb - 8, 3, 8, RED, 1);

    figure f[3];
    int n = 0;
    f[n].y = YK(fmaxf(sh->link_now, 0.0f)) + 4, f[n].col = WHITE;
    snprintf(f[n++].t, sizeof f[0].t, "%.1f Mb", fmaxf(sh->link_now, 0.0f));
    f[n].y = YK(fmaxf(sh->video_now, 0.0f)) + 4, f[n].col = p->th.data;
    snprintf(f[n++].t, sizeof f[0].t, "%.1f Mb", fmaxf(sh->video_now, 0.0f));
    if (sh->dist_now >= 0) {
        f[n].y = klb - fminf(sh->dist_now, dmx) / dmx * klh + 4, f[n].col = VIOLET;
        snprintf(f[n++].t, sizeof f[0].t, "%.0f m", sh->dist_now);
    }
    for (int i = 1; i < n; i++)
        for (int j = i; j && f[j].y < f[j - 1].y; j--) {
            const figure s = f[j];
            f[j] = f[j - 1], f[j - 1] = s;
        }
    for (int i = 1; i < n; i++) f[i].y = fmaxf(f[i].y, f[i - 1].y + 12);
    float foot = klb + 4;
    for (int i = n - 1; i >= 0; i--) f[i].y = fminf(f[i].y, foot), foot = f[i].y - 12;
    for (int i = 0; i < n; i++) text(p, f[i].t, X(p, kx1 + 4), Y(p, f[i].y), 11, 0, f[i].col);
    snprintf(b, sizeof b, "%.0f m", dmx);
    fpvos_hud_label(p->h, p->px, (int)lroundf(9 * p->fs), X(p, kx1 - 2), Y(p, klb - klh) + 9 * m, 2, b, VIOLET, 0.85f);
    snprintf(b, sizeof b, "%.0f", dmx / 2);
    fpvos_hud_label(p->h, p->px, (int)lroundf(9 * p->fs), X(p, kx1 - 2), Y(p, klb - klh * 0.5f) + 3.2f * m, 2, b, VIOLET, 0.85f);
#undef YK
#undef CX
    for (int r = 0; r < ROWS; r++) row(p, v, held, r);
}

/* ---- the right column ---- */
static void right_column(const page *p, const fpvos_stats_view *v, const fpvos_stats_view *sh) {
    const float m = p->m;
    char b[32];
    if (sh->screen_w > 0) {
        const float y = Y(p, 138.0f);
        float x = X(p, khx);
        if (sh->screen_mode_hz > 0) snprintf(b, sizeof b, "%dp@%d", sh->screen_h, sh->screen_mode_hz);
        else snprintf(b, sizeof b, "%dp", sh->screen_h);
        text(p, "SCREEN MODE", x, y, 10, 0, p->th.quiet);
        x += tw(p, "SCREEN MODE", 10) + 3 * m;
        text(p, b, x, y, 10, 0, p->th.text);
        x += tw(p, b, 10) + 10 * m;
        if (sh->screen_hz > 0) {
            snprintf(b, sizeof b, "%.1f Hz", sh->screen_hz);
            text(p, "CURRENT", x, y, 10, 0, p->th.quiet);
            text(p, b, x + tw(p, "CURRENT", 10) + 3 * m, y, 10, 0, p->th.text);
        }
    }
    text(p, "latency distribution", X(p, khx), Y(p, khy - 4), 11, 0, p->th.quiet);
    uint32_t hm = 1;
    for (int i = 0; i < FPVOS_STATS_BINS; i++) if (v->hist[i] > hm) hm = v->hist[i];
    const float bw = khw / (float)FPVOS_STATS_BINS;
    for (int i = 0; i < FPVOS_STATS_BINS; i++) {
        if (!v->hist[i]) continue;
        const int tail = (float)((i + 1) * 2) > sh->p99;
        const float h = (float)v->hist[i] / (float)hm * khh;
        box(p, khx + (float)i * bw, khy + khh - h, bw - 1.0f, h, tail ? AMBER : p->th.data, 0.65f);
    }
    box(p, khx, khy + khh, khw, 0.8f, p->th.quiet, 0.6f);
    for (int ms = 0; ms <= 60; ms += 5) {
        const float x = khx + (float)ms / 60.0f * khw;
        box(p, x - 0.5f, khy + khh, 1.0f, ms % 20 ? 3.0f : 5.0f, p->th.quiet, 0.6f);
        snprintf(b, sizeof b, "%d", ms);
        text(p, b, X(p, x), Y(p, khy + khh + 13), 9.5f, ms == 60 ? 2 : ms == 0 ? 0 : 1, p->th.quiet);
    }
    dashed_v(p, khx + fminf(khw, sh->p50 / 60.0f * khw), khy, khy + khh, 1.2f, 4, 3, p->th.data, 1);
    dashed_v(p, khx + fminf(khw, sh->p99 / 60.0f * khw), khy, khy + khh, 1.2f, 4, 3, AMBER, 1);
    timeline(p, v, sh);
}

void fpvos_stats_page(fpvos_hud *h, uint32_t *px, int theme, const fpvos_stats_view *v, const fpvos_stats_view *sh, int window_s) {
    page p = { .h = h, .px = px };
    p.m = (float)FPVOS_HUD_W / 680.0f;
    p.oy = ((float)FPVOS_HUD_H - 383.0f * p.m) * 0.5f;
    p.fs = p.m * 0.8f;
    p.th = fpvos_hud_theme_colours_of(theme);
    p.panel = mix(p.th.ground, 0.0f, 0.45f);
    memset(px, 0, (size_t)FPVOS_HUD_W * FPVOS_HUD_H * 4u);

    /* the page, with the live picture's slot cut out of it */
    const float pipx = 464, pipy = 10, pipw = 208, piph = 117, W = FPVOS_HUD_W, H = FPVOS_HUD_H;
    fill(&p, 0, 0, X(&p, pipx), H, p.panel, 1);
    fill(&p, X(&p, pipx), 0, X(&p, pipx + pipw) - X(&p, pipx), Y(&p, pipy), p.panel, 1);
    fill(&p, X(&p, pipx), Y(&p, pipy + piph), X(&p, pipx + pipw) - X(&p, pipx), H - Y(&p, pipy + piph), p.panel, 1);
    fill(&p, X(&p, pipx + pipw), 0, W - X(&p, pipx + pipw), H, p.panel, 1);
    const float t = 3 * p.m, rx = X(&p, pipx), ry = Y(&p, pipy), rw = pipw * p.m, rh = piph * p.m;
    fill(&p, rx - t, ry - t, rw + 2 * t, t, p.th.accent, 1);
    fill(&p, rx - t, ry + rh, rw + 2 * t, t, p.th.accent, 1);
    fill(&p, rx - t, ry, t, rh, p.th.accent, 1);
    fill(&p, rx + rw, ry, t, rh, p.th.accent, 1);

    const int fresh = v->any && v->fps_now > 0;
    const char *live = fresh ? "LIVE" : "LAST FRAME";
    const float fp = 8 * p.m, lw = tw(&p, live, 10) + fp; /* 8 m and 10 fs are the same size */
    fill(&p, X(&p, pipx + 4), Y(&p, pipy + 4), lw, fp * 1.5f, fresh ? p.th.accent : p.th.quiet, 0.95f);
    text(&p, live, X(&p, pipx + 4) + fp * 0.5f, Y(&p, pipy + 4) + fp * 1.12f, 10, 0, p.th.ground);
    if (v->video_h > 0) {
        char mode[16];
        snprintf(mode, sizeof mode, "%dp", v->video_h);
        const float mw = tw(&p, mode, 10) + fp;
        fill(&p, X(&p, pipx + pipw - 4) - mw, Y(&p, pipy + 4), mw, fp * 1.5f, p.th.quiet, 0.95f);
        text(&p, mode, X(&p, pipx + pipw - 4) - mw + fp * 0.5f, Y(&p, pipy + 4) + fp * 1.12f, 10, 0, p.th.ground);
    }
    if (!v->any || !sh->any) {
        text(&p, "STATS", X(&p, kx0), Y(&p, 40), 16, 0, p.th.text);
        text(&p, "Waiting for the first pictures", X(&p, kx0), Y(&p, 62), 10, 0, p.th.quiet);
        return;
    }
    header(&p, sh);
    latency_chart(&p, v, sh);
    link_lane(&p, v, sh);
    text(&p, window_s >= 180 ? "-3 min" : window_s >= 60 ? "-1 min" : window_s >= 10 ? "-10 s" : window_s >= 5 ? "-5 s" : "-2 s",
         X(&p, kx0), Y(&p, 370), 11, 0, p.th.quiet);
    text(&p, "now", X(&p, kx1), Y(&p, 370), 11, 2, p.th.quiet);
    right_column(&p, v, sh);
}
