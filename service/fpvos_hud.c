/*
 * fpvos_hud.c — see fpvos_hud.h. Call it only when a value changes: a frame
 * touches the whole picture.
 *
 * The two side panels are fpvOS's "canopy" HUD, ported from kestrel-gnd
 * (github.com/gehee/kestrel-gnd, GPL-3.0): geometry, colours, transparency,
 * readings, icons and animations from hud/hud_canopy.cpp, hud/vec_icons.cpp,
 * ui/canopy.hpp, ui/canopy_slots.cpp, ui/hud_battery.cpp, ui/hud_theme.cpp
 * and render/canvas_gles.cpp, drawn here by the CPU instead of by OpenGL.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <zlib.h>
#undef near /* Android's zconf.h has them as empty words from the 16 bit days */
#undef far

#include "fpvos_hud.h"
#include "fpvos_region.h"
#include "fpvos_layout.h"
#include "fpvos_arena.h"
#include "fpvos_channels.h"
#include "osd_font_bf.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* small and mid: the menu's. The others are fpvOS's HUD sizes (Chakra Petch 40/64 of its text cell). */
enum { F_SMALL, F_MID, F_LABEL, F_NOTE, F_ROW, F_UNIT, F_STATE, F_BIG, F_ARENA, F_S19, F_S20, F_S23, F_S36, F_N };

typedef struct { uint8_t *blob; size_t size; int ascent, count; } font_t;
/* one side panel is drawn flat in kestrel-gnd's 1200x620 design units, then projected */
#define WING_X0 (-60.0f)  /* design x, inward from the panel's own screen edge */
#define WING_X1 320.0f
#define WING_Y0 385.0f    /* design y, down from the top; the side names sit above the top rail */
#define WING_Y1 640.0f    /* ARENA's ground runs to the screen's edge */
#define KX 1.6f           /* pixels of the flat panel per design unit */
#define KY 1.742f
#define WING_W 608
#define WING_H 444

typedef struct { uint32_t *px; int w, h; unsigned veil; } surf_t; /* veil: 0 opaque to 255 gone */

/* what moves on its own: times in microseconds of the caller's clock */
typedef struct {
    int ever, present, linked_prev;
    uint64_t down_us, link_up, link_down;          /* presence and the link sweep */
    int arm_prev;                                  /* -2: none read yet */
    uint64_t arm_change, warn_since, heat_since, rec_since, standby_change;
    int standby_prev;
    float wake;                                    /* before the first link: the panels' fade in with the menu */
    uint64_t wake_us;
    fpvos_hud_hold hold;
    float menu_wake, lift[2], open[2];             /* the menu's side pick (fpvOS ui/canopy.hpp) */
    uint64_t menu_us;
    char tag_shown[16], tag_old[16];
    float edge_a;
    int edge_level;
    uint64_t edge_since, last_us;
    fpvos_hud_data held;                           /* the last readings while linked */
} anim_t;

#define MAP_Y0  (FPVOS_HUD_H / 6) /* as high as the panels can be moved and scaled */
#define MAP_W   FPVOS_PAN_STRIDE /* wider and taller than the screen (fpvos_layers.h): column MX is its column 0 */
#define MAP_MX  FPVOS_PAN_MX
#define MAP_H   FPVOS_PAN_ROWS(MAP_Y0)
#define MAP_N   (MAP_W * MAP_H)
#define MAP_OUT 0xffffffffu

struct fpvos_hud {
    font_t font[F_N];
    uint8_t *osd;    /* osd_fpvos.bin (tools/hud/osd_fpvos), or NULL */
    uint8_t *bg;     /* the idle picture (idle_bg.bin), or NULL: a plain gradient in the theme's ground */
    uint8_t *title; int title_w, title_h; /* its wordmark */
    size_t osd_size;
    anim_t anim;
    fpvos_layout layout;
    int dy[2]; /* each panel's lift or sink now, pixels */
    int layered, live[2]; /* the panels are kept apart from px; live: the last drawing made that side's */
    int arena; /* the map is for ARENA: no slant */
    float ux, uy, ex, by; /* the flat panel in fpvOS's world units */
    float up, inset, scale; /* fpvos_hud_place() */
    uint32_t *map; /* per screen pixel of the lower half: where in the flat panel, 1/16 pixel, x low and y high */
    uint32_t wing[WING_W * WING_H];
    /* each panel's ground as drawn last, and what it was drawn from: most of a panel's cost, and it seldom changes */
    uint32_t ground[2][WING_W * WING_H];
    float ground_of[2][6];
    int ground_made[2];
    /* each panel as last projected, kept while its flat picture stays the same: the projection is the costly part */
    uint32_t drawn[2][WING_W * WING_H], shown[MAP_N];
    uint8_t have[2];
    struct { int16_t from, to; } span[2][MAP_H]; /* the screen's columns of a row the panel reaches */
};

typedef struct { const char *name; uint32_t text, data, accent, ground, quiet, warn, crit; } theme_t;

static const theme_t THEMES[FPVOS_HUD_THEMES] = {
    { "KESTREL", 0xffffff, 0x00e6ff, 0xb3ff00, 0x062033, 0x8c9eb3, 0xffb826, 0xff4d40 },
    { "EMBER",   0xfff5e6, 0xffb021, 0xff6b1a, 0x1a0e06, 0xb3a18f, 0xffe838, 0xff2424 },
    { "ICE",     0xffffff, 0x8fd4ff, 0x00e6ff, 0x06182b, 0x94a8bd, 0xffb826, 0xff4d40 },
    { "MONO",    0xffffff, 0xcfd9de, 0xffffff, 0x101314, 0x808a8f, 0xffb826, 0xff3b30 },
    { "VIOLET",  0xffffff, 0x7dc4ff, 0xd46bff, 0x17082b, 0x9e94b8, 0xffc42e, 0xff3838 },
};

const char *fpvos_hud_theme_name(int theme) {
    return theme >= 0 && theme < FPVOS_HUD_THEMES ? THEMES[theme].name : THEMES[0].name;
}

static unsigned le16(const uint8_t *p) { return p[0] | (unsigned)p[1] << 8; }
static uint32_t le32(const uint8_t *p) { return le16(p) | (uint32_t)le16(p + 2) << 16; }

/* An asset, gzip-compressed or not: all of it, or NULL (not there, cut short, or more than `max`) */
static uint8_t *load_asset(const char *path, size_t max, size_t *size) {
    gzFile f = gzopen(path, "rb");
    if (!f) return NULL;
    uint8_t *p = malloc(max + 1u);
    const int n = p ? gzread(f, p, (unsigned)(max + 1u)) : -1;
    if (gzclose(f) != Z_OK || n <= 0 || (size_t)n > max) {
        free(p);
        return NULL;
    }
    uint8_t *fit = realloc(p, (size_t)n);
    *size = (size_t)n;
    return fit ? fit : p;
}

static int load_font(font_t *f, const char *dir, const char *name) {
    char path[512];
    snprintf(path, sizeof path, "%s/hud_%s.tgf", dir, name);
    size_t n = 0;
    f->blob = load_asset(path, 4u << 20, &n);
    if (f->blob && n >= 16u && !memcmp(f->blob, "TGF1", 4) && le16(f->blob + 10) <= (n - 16u) / 20u) {
        f->size = n;
        f->ascent = (int)le16(f->blob + 8);
        f->count = (int)le16(f->blob + 10);
        return 0;
    }
    return -1;
}

/* 8 bytes of head, 256 x {width, advance x 64, first pixel}, then ARGB4444 pixels */
#define OSD_HEAD (8 + 256 * 8)

static void load_osd(fpvos_hud *h, const char *dir) {
    char path[512];
    snprintf(path, sizeof path, "%s/osd_fpvos.bin", dir);
    size_t n = 0;
    h->osd = load_asset(path, 4u << 20, &n);
    if (h->osd && n >= OSD_HEAD && !memcmp(h->osd, "FOSD", 4) && le32(h->osd + 4) == 54u) h->osd_size = n;
    else free(h->osd), h->osd = NULL;
}

/* The idle screen's picture and wordmark, fpvOS's (tools/hud/bake_bg.py) */
#define BG_HEAD (8 + 256 * 3)
#define BG_SIZE (BG_HEAD + FPVOS_HUD_W * FPVOS_HUD_H)

static void load_bg(fpvos_hud *h, const char *dir) {
    char path[512];
    snprintf(path, sizeof path, "%s/idle_bg.bin", dir);
    size_t n = 0;
    h->bg = load_asset(path, 4u << 20, &n);
    if (!h->bg || n < BG_SIZE || memcmp(h->bg, "FPBG", 4) || le16(h->bg + 4) != FPVOS_HUD_W || le16(h->bg + 6) != FPVOS_HUD_H) {
        free(h->bg), h->bg = NULL;
        return;
    }
    /* the wordmark: its size, then "fpv" and "OS", each a mask of the whole word's size */
    if (n < BG_SIZE + 4u) return;
    const uint8_t *dim = h->bg + BG_SIZE;
    const int w = le16(dim), th = le16(dim + 2);
    if (w <= 0 || w > FPVOS_HUD_W / 2 || th <= 0 || th > FPVOS_HUD_H / 4) return;
    const size_t both = 2u * (size_t)w * (size_t)th;
    if (n - BG_SIZE - 4u < both || (h->title = malloc(both)) == NULL) return;
    memcpy(h->title, dim + 4, both);
    h->title_w = w, h->title_h = th;
}

static void make_map(fpvos_hud *h);

fpvos_hud *fpvos_hud_open(const char *font_dir) {
    static const char *const names[F_N] = { "small", "mid", "label", "note", "row", "unit", "state", "big", "arena",
                                            "s19", "s20", "s23", "s36" };
    fpvos_hud *h = calloc(1, sizeof *h);
    for (int i = 0; h && i < F_N; i++)
        if (load_font(&h->font[i], font_dir, names[i])) { fpvos_hud_close(h); return NULL; }
    if (h) {
        load_osd(h, font_dir);
        load_bg(h, font_dir);
        h->anim.arm_prev = -2;
        h->scale = 1.0f;
        h->layout = fpvos_layout_default();
        h->map = malloc(sizeof *h->map * MAP_N);
        if (!h->map) { fpvos_hud_close(h); return NULL; }
        make_map(h);
    }
    return h;
}

void fpvos_hud_close(fpvos_hud *h) {
    if (!h) return;
    for (int i = 0; i < F_N; i++) free(h->font[i].blob);
    free(h->osd);
    free(h->bg);
    free(h->title);
    free(h->map);
    free(h);
}

/* source over destination, straight alpha */
static void blend(uint32_t *d, uint32_t rgb, unsigned a) {
    if (!a) return;
    const uint32_t s = *d;
    /* onto nothing, or solid: no mixing (the panel ground is most of what is drawn) */
    if (!(s >> 24) || a >= 255) { *d = (rgb & 0xffffffu) | (uint32_t)a << 24; return; }
    const unsigned dw = (s >> 24) * (255 - a) / 255, oa = a + dw;
    uint32_t out = (uint32_t)oa << 24;
    for (int sh = 0; sh < 24; sh += 8)
        out |= ((((rgb >> sh) & 255) * a + ((s >> sh) & 255) * dw + oa / 2) / oa) << sh;
    *d = out;
}

static void pixel(surf_t s, int x, int y, uint32_t rgb, unsigned a) {
    if (x >= 0 && x < s.w && y >= 0 && y < s.h) blend(&s.px[y * s.w + x], rgb, a * (255u - s.veil) / 255u);
}

/* how much of the pixel [p, p + 1] lies in [from, to], 0 to 1 */
static float cover(int p, float from, float to) {
    const float c = fminf((float)p + 1, to) - fmaxf((float)p, from);
    return c > 0 ? c : 0;
}

/* a bar whose ends lean by `lean` pixels over its height, its ends smoothed */
static void slant(surf_t s, int x, int y, int w, int h, int lean, uint32_t rgb, unsigned a) {
    for (int j = 0; j < h; j++) {
        const float left = (float)x + (lean ? (float)lean * ((float)(h - j) - 0.5f) / (float)h : 0), right = left + (float)w;
        for (int i = (int)left; (float)i < right; i++) pixel(s, i, y + j, rgb, (unsigned)((float)a * cover(i, left, right) + 0.5f));
    }
}

static const uint8_t *glyph(const font_t *f, uint32_t cp) {
    for (int i = 0; i < f->count; i++)
        if (le32(f->blob + 16 + i * 20) == cp) return f->blob + 16 + i * 20;
    return NULL;
}

static int text_width(const font_t *f, const char *s) {
    int w = 0;
    for (; *s; s++) {
        const uint8_t *g = glyph(f, (uint8_t)*s);
        if (g) w += (int)le16(g + 12);
    }
    return w;
}

/* bytes are Latin-1; `base` is the baseline; the dark copy under it keeps it readable on a bright sky */
static int text(surf_t s_, const font_t *f, int x, int base, const char *s, uint32_t rgb) {
    const uint8_t *data = f->blob + 16 + f->count * 20;
    const int top = base - f->ascent;
    int pen = x;
    for (; *s; s++) {
        const uint8_t *g = glyph(f, (uint8_t)*s);
        if (!g) continue;
        const int w = (int)le16(g + 4), h = (int)le16(g + 6);
        const int xo = (int16_t)le16(g + 8), yo = (int16_t)le16(g + 10);
        const uint32_t off = le32(g + 16);
        if ((size_t)(data - f->blob) + off + (size_t)w * h > f->size) continue;
        for (int pass = 0; pass < 2; pass++)
            for (int j = 0; j < h; j++)
                for (int i = 0; i < w; i++) {
                    const unsigned cov = data[off + j * w + i];
                    pixel(s_, pen + xo + i + (pass ? 0 : 2), top + yo + j + (pass ? 0 : 2),
                          pass ? rgb : 0x000000, pass ? cov : cov / 2);
                }
        pen += (int)le16(g + 12);
    }
    return pen - x;
}

/* ---- fpvOS's canopy: two panels drawn flat, then turned in perspective ----
 *
 * Positions are kestrel-gnd's: x in design units inward from the panel's own
 * screen edge, y down its 1200x620 frame. One pixel of the flat panel is one
 * screen pixel at the panel's outer edge.
 */

#define FRAME_END 252.0f
#define BLEED     60.0f
#define EDGE      14.0f
#define RAIL_A    0.8f
#define UNIT_X    (10.0f * 1.0891f) /* fpvOS's gap of 10 rows, in columns */
#define BULLET    "\x95"

#define REST  0xa9b4bdu
#define AMBER 0xffb826u
#define RED   0xff4d40u

static float clamp01(float v) { return v < 0 ? 0 : v > 1 ? 1 : v; }

static uint32_t scale_rgb(uint32_t c, float k) {
    k = clamp01(k);
    return (uint32_t)((float)(c >> 16 & 255) * k + 0.5f) << 16 | (uint32_t)((float)(c >> 8 & 255) * k + 0.5f) << 8 |
           (uint32_t)((float)(c & 255) * k + 0.5f);
}

/* flat panel x of a design column; the right panel is mirrored, its glyphs are not */
static float fx_of(int right, float x) { return (right ? WING_X1 - x : x - WING_X0) * KX; }
static float fy_of(float y) { return (y - WING_Y0) * KY; }

/* how much of the pixel at `p` lies in [from, to], with fpvOS's 1.2 pixel feather outside */
static float feather(float p, float from, float to) {
    return clamp01((fminf(p - from, to - p) + 0.6f) / 1.2f);
}

static void fill(surf_t s, float x0, float y0, float x1, float y1, uint32_t rgb, float a) {
    for (int j = (int)floorf(y0 - 1); j <= (int)y1 + 1; j++) {
        const float cy = feather((float)j + 0.5f, y0, y1);
        if (cy <= 0) continue;
        for (int i = (int)floorf(x0 - 1); i <= (int)x1 + 1; i++) {
            const float cx = feather((float)i + 0.5f, x0, x1);
            if (cx > 0) pixel(s, i, j, rgb, (unsigned)(255.0f * a * cx * cy + 0.5f));
        }
    }
}

static int advance(const font_t *f, const char *s) { return text_width(f, s); }

/* fpvOS steps past a number as if every digit were a 0, so what follows holds still */
static int number_advance(const font_t *f, const char *s) {
    char ref[32];
    size_t i = 0;
    for (; s[i] && i < sizeof ref - 1; i++) ref[i] = s[i] >= '0' && s[i] <= '9' ? '0' : s[i];
    ref[i] = 0;
    return text_width(f, ref);
}

/* glyphs with no outline or shadow, as fpvOS draws them; `from`..`to` is the fraction of the word shown */
static void glyphs(surf_t s_, const font_t *f, float x, float base, const char *s, uint32_t rgb, float from, float to) {
    const uint8_t *data = f->blob + 16 + f->count * 20;
    const int top = (int)lroundf(base) - f->ascent, x0 = (int)lroundf(x);
    const int word = text_width(f, s);
    const int lo = from <= 0 ? -100000 : x0 + (int)lroundf((float)word * from);
    const int hi = to >= 1 ? 100000 : x0 + (int)lroundf((float)word * to);
    int pen = x0;
    for (; *s; s++) {
        const uint8_t *g = glyph(f, (uint8_t)*s);
        if (!g) continue;
        const int w = (int)le16(g + 4), h = (int)le16(g + 6);
        const int xo = (int16_t)le16(g + 8), yo = (int16_t)le16(g + 10);
        const uint32_t off = le32(g + 16);
        if ((size_t)(data - f->blob) + off + (size_t)w * h <= f->size)
            for (int j = 0; j < h; j++)
                for (int i = 0; i < w; i++) {
                    const int px = pen + xo + i;
                    if (px >= lo && px < hi) pixel(s_, px, top + yo + j, rgb, data[off + j * w + i]);
                }
        pen += (int)le16(g + 12);
    }
}

/* text `x` design columns in from the panel's edge (its own edge-side end there), baseline at design `y` */
static void wtext(surf_t s, const font_t *f, int right, float x, float y, const char *str, uint32_t rgb) {
    glyphs(s, f, fx_of(right, x) - (right ? (float)advance(f, str) : 0), fy_of(y), str, rgb, 0, 1);
}

/* the panel ground: a blade, full height for most of its length, then a short point */
static void wedge(surf_t s, int right, uint32_t rgb, float k) {
    static const float X[] = { -BLEED, 156, 252, 300 }, TOP[] = { 462, 462, 462, 526 };
    static const float BOT[] = { 590, 590, 590, 526 }, A[] = { 0.66f, 0.34f, 0.11f, 0.0f };
    if (k <= 0) return;
    for (int i = 0; i < s.w; i++) {
        const float x = right ? WING_X1 - ((float)i + 0.5f) / KX : WING_X0 + ((float)i + 0.5f) / KX;
        int n = 0;
        while (n < 3 && x > X[n + 1]) n++;
        if (n == 3) continue;
        const float t = (x - X[n]) / (X[n + 1] - X[n]);
        const float top = fy_of(TOP[n] + t * (TOP[n + 1] - TOP[n])), bot = fy_of(BOT[n] + t * (BOT[n + 1] - BOT[n]));
        const float a = 255.0f * k * (A[n] + t * (A[n + 1] - A[n]));
        for (int j = (int)top - 1; j <= (int)bot + 1; j++) {
            const float c = feather((float)j + 0.5f, top, bot);
            if (c > 0) pixel(s, i, j, rgb, (unsigned)(a * c + 0.5f));
        }
    }
}

/*
 * A rail from design x0 to x1: flat from the edge to half way, then easing out
 * into the point. `front` is where the arm wipe has got to: `head` nearer the
 * edge, `tail` beyond it. `reach` is how far the link sweep has run it in.
 */
typedef struct { float front, reach, dim; uint32_t head, tail; } rail_t;

static void rail(surf_t s, int right, float x0, float x1, float y, const rail_t *r) {
    if (x1 > r->reach) x1 = r->reach;
    if (x0 >= x1) return;
    const float thick = 2.2f * KY, mid = fy_of(y);
    for (int i = 0; i < s.w; i++) {
        const float x = right ? WING_X1 - ((float)i + 0.5f) / KX : WING_X0 + ((float)i + 0.5f) / KX;
        const float end = feather(x * KX, x0 * KX, x1 * KX);
        if (end <= 0) continue;
        const float t = x > FRAME_END / 2 ? clamp01((x - FRAME_END / 2) / (FRAME_END / 2)) : 0.0f;
        const float a = RAIL_A * (1.0f - t * t) * r->dim * end;
        const uint32_t rgb = x < r->front ? r->head : r->tail;
        for (int j = (int)(mid - thick); j <= (int)(mid + thick) + 1; j++) {
            const float c = feather((float)j + 0.5f, mid - thick / 2, mid + thick / 2);
            if (c > 0) pixel(s, i, j, rgb, (unsigned)(255.0f * a * c + 0.5f));
        }
    }
}

/*
 * fpvOS's segment track from design x0 to x1: blocks and gaps 10:3, shrinking
 * by a third from the screen edge inward; lit ones fade from `hi` to `lo`,
 * the rest stay faintly there.
 */
static void track(surf_t s, int right, float x0, float x1, float y, float h, int segs, float level, uint32_t rgb,
                  float lo, float hi, float reveal) {
    if (reveal <= 0 || x1 <= x0) return;
    int shown = (int)(reveal * (float)segs + 0.5f);
    shown = shown < 1 ? 1 : shown > segs ? segs : shown;
    const float pitch = (x1 - x0) / ((float)segs * (1.0f - 0.32f / 2)), w = pitch * 10.0f / 13.0f, gap = pitch * 3.0f / 13.0f;
    const int lit = (int)(clamp01(level) * (float)segs + 0.5f);
    float x = x0;
    for (int i = 0; i < shown; i++) {
        const float t = (float)i / (float)(segs - 1), sc = 1.0f - 0.32f * t;
        const float sw = w * sc, sh = h * sc, a = i < lit ? hi - (hi - lo) * t : 0.13f;
        const float ex = fx_of(right, x), fx = fx_of(right, x + sw), top = fy_of(y + (h - sh) * 0.5f);
        fill(s, fminf(ex, fx), top, fmaxf(ex, fx), top + sh * KY, rgb, a);
        x += sw + gap * sc;
    }
}

/* ---- fpvOS's row icons, stroked as hud/vec_icons.cpp draws them ---- */

enum { ICON_DRONE, ICON_GOGGLES, ICON_DISTANCE, ICON_DEBUG, ICON_CLOCK };

typedef struct { float x0, y0, x1, y1, w; } seg_t;
typedef struct { seg_t at[64]; int n; } strokes_t;

static void stroke(strokes_t *k, float x0, float y0, float x1, float y1, float w) {
    if (k->n < 64) k->at[k->n++] = (seg_t){ x0, y0, x1, y1, w };
}

static void arc(strokes_t *k, float cx, float cy, float r, float from, float to, int n, float w) {
    for (int i = 0; i < n; i++) {
        const float a = from + (to - from) * (float)i / (float)n, b = from + (to - from) * (float)(i + 1) / (float)n;
        stroke(k, cx + r * cosf(a), cy + r * sinf(a), cx + r * cosf(b), cy + r * sinf(b), w);
    }
}

/* the icon's ink box in its 32 x 32 design space */
static void icon_strokes(int which, strokes_t *k, float box[4]) {
    const float pi = 3.14159265f;
    k->n = 0;
    if (which == ICON_DRONE) {
        box[0] = box[1] = 2.1f, box[2] = box[3] = 27.8f;
        stroke(k, 10.5f, 10.5f, 21.5f, 21.5f, 2.6f);
        stroke(k, 21.5f, 10.5f, 10.5f, 21.5f, 2.6f);
        for (int i = 0; i < 4; i++) arc(k, i & 1 ? 24.5f : 7.5f, i & 2 ? 24.5f : 7.5f, 4.2f, 0, 2 * pi, 12, 2.4f);
    } else if (which == ICON_GOGGLES) {
        box[0] = 1.2f, box[1] = 9.2f, box[2] = 29.6f, box[3] = 13.6f;
        for (int i = 0; i < 2; i++) {
            const float x = i ? 17.4f : 2.4f, y = 10.4f, w = 12.2f, h = 11.2f, r = 4.0f;
            arc(k, x + w - r, y + r, r, -pi / 2, 0, 4, 2.4f);
            stroke(k, x + w, y + r, x + w, y + h - r, 2.4f);
            arc(k, x + w - r, y + h - r, r, 0, pi / 2, 4, 2.4f);
            stroke(k, x + w - r, y + h, x + r, y + h, 2.4f);
            arc(k, x + r, y + h - r, r, pi / 2, pi, 4, 2.4f);
            stroke(k, x, y + h - r, x, y + r, 2.4f);
            arc(k, x + r, y + r, r, pi, 3 * pi / 2, 4, 2.4f);
            stroke(k, x + r, y, x + w - r, y, 2.4f);
        }
        stroke(k, 14.6f, 16, 17.4f, 16, 2.4f);
    } else if (which == ICON_DEBUG) { /* ui/status_icons.hpp's bug: a head, a split body, three legs a side */
        static const float legs[3][4] = { { 11.2f, 15, 6.5f, 12 }, { 10.8f, 19.5f, 5.8f, 19.5f }, { 11.2f, 24, 6.5f, 27 } };
        box[0] = 4.7f, box[1] = 6.2f, box[2] = 22.6f, box[3] = 21.9f;
        stroke(k, 16, 8.6f, 16, 8.6f, 4.8f);
        for (int i = 0; i < 20; i++) {
            const float a0 = 2 * pi * (float)i / 20, a1 = 2 * pi * (float)(i + 1) / 20;
            stroke(k, 16 + 5.2f * cosf(a0), 19 + 7 * sinf(a0), 16 + 5.2f * cosf(a1), 19 + 7 * sinf(a1), 2.4f);
        }
        stroke(k, 16, 13.5f, 16, 24.5f, 1.6f);
        for (int i = 0; i < 3; i++) {
            stroke(k, legs[i][0], legs[i][1], legs[i][2], legs[i][3], 2.2f);
            stroke(k, 32 - legs[i][0], legs[i][1], 32 - legs[i][2], legs[i][3], 2.2f);
        }
    } else if (which == ICON_CLOCK) {
        box[0] = box[1] = 3, box[2] = box[3] = 26;
        arc(k, 16, 16, 11.6f, 0, 2 * pi, 28, 2.6f);
        stroke(k, 16, 9, 16, 16, 2.6f);
        stroke(k, 16, 16, 21, 19, 2.6f);
    } else {
        box[0] = 2.4f, box[1] = 8.8f, box[2] = 27.2f, box[3] = 14.4f;
        stroke(k, 3.6f, 10, 3.6f, 22, 2.4f);
        stroke(k, 28.4f, 10, 28.4f, 22, 2.4f);
        stroke(k, 3.6f, 16, 28.4f, 16, 2.2f);
        stroke(k, 10.6f, 11.6f, 6.4f, 16, 2.2f);
        stroke(k, 6.4f, 16, 10.6f, 20.4f, 2.2f);
        stroke(k, 21.4f, 11.6f, 25.6f, 16, 2.2f);
        stroke(k, 25.6f, 16, 21.4f, 20.4f, 2.2f);
    }
}

#define ICON_H 14.0f           /* rows */
#define ICON_W (14.0f * 1.089f * 1.35f) /* the slot both rows share, in columns */

/* centred in the slot whose edge-side end is `x`, the slot's middle at design `y` */
/* `which`, `h` pixels high with its left end and top where asked */
static void icon_at(surf_t s, float left, float top, float h, int which, uint32_t rgb) {
    strokes_t k;
    float box[4];
    icon_strokes(which, &k, box);
    const float w = h * box[2] / box[3], sc = h / box[3];
    for (int j = (int)top - 1; j <= (int)(top + h) + 1; j++)
        for (int i = (int)left - 1; i <= (int)(left + w) + 1; i++) {
            const float u = ((float)i + 0.5f - left) / sc + box[0], v = ((float)j + 0.5f - top) / sc + box[1];
            float cover_ = 0;
            for (int n = 0; n < k.n; n++) {
                const seg_t *g = &k.at[n];
                const float dx = g->x1 - g->x0, dy = g->y1 - g->y0, len = dx * dx + dy * dy;
                const float t = len > 0 ? clamp01(((u - g->x0) * dx + (v - g->y0) * dy) / len) : 0;
                const float d = hypotf(u - g->x0 - t * dx, v - g->y0 - t * dy);
                const float c = clamp01((g->w / 2 - d) * sc + 0.5f);
                if (c > cover_) cover_ = c;
            }
            if (cover_ > 0) pixel(s, i, j, rgb, (unsigned)(255.0f * cover_ + 0.5f));
        }
}

/* centred in the slot whose edge-side end is `x`, the slot's middle at design `y`, `rows` high at most */
static void icon_sized(surf_t s, int right, float x, float y, int which, uint32_t rgb, float rows) {
    strokes_t k;
    float box[4];
    icon_strokes(which, &k, box);
    const float slot = ICON_W * KX;
    float h = rows * KY, w = h * box[2] / box[3];
    if (w > slot) w = slot, h = w * box[3] / box[2];
    icon_at(s, fx_of(right, x) - (right ? slot : 0) + (slot - w) / 2, fy_of(y) - h / 2, h, which, rgb);
}

static void icon(surf_t s, int right, float x, float y, int which, uint32_t rgb) {
    icon_sized(s, right, x, y, which, rgb, ICON_H);
}

/*
 * kestrel-gnd's canopy projection (ui/projective.hpp): each panel is slanted
 * 3.4 degrees, yawed 0.26 rad about a vertical axis so its outer end comes
 * towards the eye, and seen in perspective. Inverse mapping, worked out once.
 */
static void make_map(fpvos_hud *h) {
    uint32_t *map = h->map;
    const float D = 3.2f, fh = tanf(0.785f / 2) * D, fw = fh * FPVOS_HUD_W / FPVOS_HUD_H;
    const float ct = cosf(0.26f), st = sinf(0.26f), tx = fw - 0.02f;
    const float ex = tx * D / (ct * D + tx * st), mag = D / (D - st * ex);
    const float UX = fw * 2 / 1200 / mag, U = fh * 2 / 620 / mag, BY = (-fh + 0.02f) / mag;
    const float py = BY + (620 - 12 - 502) * U;
    h->ux = UX, h->uy = U, h->ex = ex, h->by = BY;
    for (int Y = MAP_Y0; Y < MAP_Y0 + MAP_H; Y++)
        for (int X = -MAP_MX; X < FPVOS_HUD_W + MAP_MX; X++) {
            const int right = X >= FPVOS_HUD_W / 2;
            const float yaw_sin = right ? -st : st, angle = h->arena ? 0.0f : right ? -0.05934f : 0.05934f;
            const float px = right ? ex - 56 * UX : -ex + 56 * UX, ca = cosf(angle), sa = sinf(angle);
            /* the placement undone first, then the size, about the panel's outer bottom corner */
            const float ax = right ? (float)FPVOS_HUD_W : 0.0f;
            const float placed_x = (float)X + 0.5f - (right ? -h->inset : h->inset) * FPVOS_HUD_W;
            const float placed_y = (float)Y + 0.5f + h->up * FPVOS_HUD_H;
            const float at_x = ax + (placed_x - ax) / h->scale;
            const float at_y = FPVOS_HUD_H + (placed_y - FPVOS_HUD_H) / h->scale;
            const float u = (at_x / FPVOS_HUD_W - 0.5f) * 2 * fw;
            const float v = (0.5f - at_y / FPVOS_HUD_H) * 2 * fh;
            const float sx = u * D / (ct * D - u * yaw_sin), sy = v * (D + sx * yaw_sin) / D;
            const float mx = px + (sx - px) * ca + (sy - py) * sa;
            const float my = py - (sx - px) * sa + (sy - py) * ca;
            const float x = right ? (ex - mx) / UX : (mx + ex) / UX, y = 620 - 12 - (my - BY) / U;
            float ox = fx_of(right, x) - 0.5f;
            const float oy = fy_of(y) - 0.5f;
            /* past the flat panel's outer end its ground and lines go on as they end, unless it is set in from the edge */
            if (h->inset == 0) {
                if (!right && ox < 0) ox = 0;
                else if (right && ox > WING_W - 1.0625f) ox = WING_W - 1.0625f; /* mirrored: its outer end is last */
            }
            const int in = ox >= 0 && oy >= 0 && ox < WING_W - 1 && oy < WING_H - 1;
            map[(Y - MAP_Y0) * MAP_W + MAP_MX + X] = in ? (uint32_t)(ox * 16) | (uint32_t)(oy * 16) << 16 : MAP_OUT;
        }
    for (int right = 0; right < 2; right++)
        for (int Y = 0; Y < MAP_H; Y++) {
            const uint32_t *row = map + Y * MAP_W + MAP_MX;
            int from = right ? FPVOS_HUD_W / 2 : -MAP_MX, to = right ? FPVOS_HUD_W + MAP_MX : FPVOS_HUD_W / 2;
            while (from < to && row[from] == MAP_OUT) from++;
            while (to > from && row[to - 1] == MAP_OUT) to--;
            h->span[right][Y].from = (int16_t)from, h->span[right][Y].to = (int16_t)to;
        }
}

void fpvos_hud_layered(fpvos_hud *h, int on) {
    if ((on == 2) != (h->layered == 2)) h->have[0] = h->have[1] = 0; /* the margins are wanted, or no longer */
    h->layered = on;
}

void fpvos_hud_panels(const fpvos_hud *h, uint32_t *to, fpvos_panels *out) {
    memset(out, 0, sizeof *out);
    out->px = to, out->y0 = MAP_Y0, out->mx = MAP_MX, out->rows = MAP_H;
    for (int side = 0; side < 2; side++) {
        out->on[side] = h->live[side], out->dy[side] = h->dy[side];
        for (int r = 0; h->live[side] && r < MAP_H; r++) {
            const int from = h->span[side][r].from, n = h->span[side][r].to - from;
            out->from[side][r] = (int16_t)from, out->to[side][r] = h->span[side][r].to;
            if (n > 0) memcpy(to + r * MAP_W + MAP_MX + from, h->shown + r * MAP_W + MAP_MX + from, (size_t)n * 4u);
        }
    }
}

void fpvos_hud_place(fpvos_hud *h, int up, int inset, int scale) {
    inset = inset < 0 ? 0 : inset > 20 ? 20 : inset;
    up = up < 0 ? 0 : up > 20 ? 20 : up;
    scale = scale < 7 ? 7 : scale > 12 ? 12 : scale;
    const float k = (float)scale / 10.0f;
    /* a panel is 0.317 of the screen wide at size 1: the inset stops where the two would meet */
    const float room = 0.5f - 0.317f * k, asked = (float)inset / 100.0f;
    const float i = asked < room ? asked : room > 0.0f ? room : 0.0f, u = (float)up / 100.0f + i;
    if (u == h->up && i == h->inset && k == h->scale) return;
    h->up = u, h->inset = i, h->scale = k;
    make_map(h);
    memset(h->shown, 0, sizeof h->shown);
    h->have[0] = h->have[1] = 0;
}

void fpvos_hud_corner(fpvos_hud *h, uint32_t *px, int theme, const char *clock, const char *stats) {
    const theme_t *t = &THEMES[theme >= 0 && theme < FPVOS_HUD_THEMES ? theme : 0];
    const surf_t s = { px, FPVOS_HUD_W, FPVOS_HUD_H, 0u };
    if (clock[0]) { /* fpvOS's: the clock mark, a third of its size, the time (hud/hud_strip.cpp) */
        const font_t *f = &h->font[F_STATE];
        const float size = (float)f->ascent, gap = 0.35f * size;
        const int x = (FPVOS_HUD_W - (int)(size + gap + 0.5f) - text_width(f, clock)) / 2;
        icon_at(s, (float)x, 52.0f - size * 0.92f, size * 0.92f, ICON_CLOCK, 0xffffffu);
        text(s, f, x + (int)(size + gap + 0.5f), 52, clock, 0xffffffu);
    }
    if (stats[0]) text(s, &h->font[F_SMALL], 28, 44, stats, t->text);
}

/* h->wing as the panel's ground on a clear panel: the canopy's blade, or ARENA's grid (`arena`) */
static void arena_ground(surf_t s, const fpvos_hud *h, int right, uint32_t ground);
static void wing_ground(fpvos_hud *h, int right, uint32_t rgb, float k, int arena) {
    const float of[6] = { (float)rgb, arena ? -1.0f - h->inset : k, arena ? h->ex : 0.0f, arena ? h->ux : 0.0f,
                          arena ? h->by : 0.0f, arena ? h->uy : 0.0f };
    if (!h->ground_made[right] || memcmp(h->ground_of[right], of, sizeof of)) {
        const surf_t s = { h->ground[right], WING_W, WING_H, 0u };
        memset(h->ground[right], 0, sizeof h->ground[right]);
        if (arena) arena_ground(s, h, right, rgb);
        else wedge(s, right, rgb, k);
        memcpy(h->ground_of[right], of, sizeof of);
        h->ground_made[right] = 1;
    }
    memcpy(h->wing, h->ground[right], sizeof h->wing);
}

/* the flat panel in h->wing, sampled premultiplied, onto its half of the lower screen */
static void project_wing(fpvos_hud *h, uint32_t *screen, int right) {
    const uint32_t *wing = h->wing;
    if (!h->have[right] || memcmp(h->drawn[right], wing, sizeof h->wing)) {
        memcpy(h->drawn[right], wing, sizeof h->wing);
        h->have[right] = 1;
        for (int Y = 0; Y < MAP_H; Y++)
        {
            /* past the screen's edges only when the panels may be moved: it is near half as much again to draw */
            int X = h->span[right][Y].from, end = h->span[right][Y].to;
            if (h->layered != 2 && X < 0) X = 0;
            if (h->layered != 2 && end > FPVOS_HUD_W) end = FPVOS_HUD_W;
            for (; X < end; X++) {
                uint32_t *d = &h->shown[Y * MAP_W + MAP_MX + X];
                const uint32_t m = h->map[Y * MAP_W + MAP_MX + X];
                *d = 0;
                if (m == MAP_OUT) continue;
                const unsigned ix = (m & 0xffff) >> 4, iy = m >> 20, dx = m & 15, dy = m >> 16 & 15;
                const uint32_t *p = &wing[iy * WING_W + ix];
                const uint32_t c0 = p[0], c1 = p[1], c2 = p[WING_W], c3 = p[WING_W + 1];
                if (!((c0 | c1 | c2 | c3) >> 24)) continue;
                const unsigned w0 = (16 - dx) * (16 - dy), w1 = dx * (16 - dy), w2 = (16 - dx) * dy, w3 = dx * dy;
                const unsigned a0 = w0 * (c0 >> 24), a1 = w1 * (c1 >> 24), a2 = w2 * (c2 >> 24), a3 = w3 * (c3 >> 24);
                const unsigned a = a0 + a1 + a2 + a3;
                if (a < 256) continue;
                /* one colour in all four, as over the ground and inside a shape: only the alpha is mixed */
                if (!(((c0 ^ c1) | (c0 ^ c2) | (c0 ^ c3)) & 0xffffff)) {
                    *d = (c0 & 0xffffff) | ((a + 128) >> 8) << 24;
                    continue;
                }
                const uint32_t half = a >> 9;
                const unsigned r = (a0 * (c0 >> 16 & 255) >> 8) + (a1 * (c1 >> 16 & 255) >> 8) +
                                   (a2 * (c2 >> 16 & 255) >> 8) + (a3 * (c3 >> 16 & 255) >> 8);
                const unsigned g = (a0 * (c0 >> 8 & 255) >> 8) + (a1 * (c1 >> 8 & 255) >> 8) +
                                   (a2 * (c2 >> 8 & 255) >> 8) + (a3 * (c3 >> 8 & 255) >> 8);
                const unsigned b = (a0 * (c0 & 255) >> 8) + (a1 * (c1 & 255) >> 8) + (a2 * (c2 & 255) >> 8) +
                                   (a3 * (c3 & 255) >> 8);
                *d = ((r * 256 + half) / a) << 16 | ((g * 256 + half) / a) << 8 | (b * 256 + half) / a |
                     ((a + 128) >> 8) << 24;
            }
        }
    }
    h->live[right] = 1;
    if (h->layered) return;
    /* the screen is clear here and the two panels do not overlap */
    for (int Y = 0; Y < FPVOS_HUD_H - MAP_Y0; Y++) {
        const int from = h->span[right][Y].from > 0 ? h->span[right][Y].from : 0;
        const int to = h->span[right][Y].to < FPVOS_HUD_W ? h->span[right][Y].to : FPVOS_HUD_W;
        const int at = Y + MAP_Y0 + h->dy[right];
        if (to > from && at >= 0 && at < FPVOS_HUD_H)
            memcpy(screen + at * FPVOS_HUD_W + from, h->shown + Y * MAP_W + MAP_MX + from, (size_t)(to - from) * 4);
    }
}

/* ---- the flight controller's OSD ---- */

#define OSD_CW 36 /* a font dot is 3 x 3: the 53 x 20 cells fill the panel */
#define OSD_CH 54

static int osd_dot(int c, int x, int y) { /* 0 black, 2 white, else clear */
    return OSD_FONT_BF[c][(y * 12 + x) >> 2] >> (6 - 2 * (x & 3)) & 3;
}

static float osd_edge(float v) { /* an edge about 1.4 dots wide */
    v = (v - 0.5f) * 2.1f + 0.5f;
    return v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v;
}

/* a character enlarged with smooth edges, straight alpha; made when first shown */
static const uint32_t *osd_glyph(int c) {
    static uint32_t glyph[256][OSD_CH * OSD_CW];
    static uint8_t made[256];
    if (made[c]) return glyph[c];
    for (int y = 0; y < OSD_CH; y++) {
        const float v = ((float)y + 0.5f) / 3.0f + 0.5f; /* (1 more than the dot's middle: never negative) */
        const int y1 = (int)v;
        const float fy = v - (float)y1;
        for (int x = 0; x < OSD_CW; x++) {
            const float u = ((float)x + 0.5f) / 3.0f + 0.5f;
            const int x1 = (int)u;
            const float fx = u - (float)x1;
            float white = 0.0f, ink = 0.0f;
            for (int i = 0; i < 4; i++) {
                int px = i & 1 ? x1 : x1 - 1, py = i & 2 ? y1 : y1 - 1;
                px = px < 0 ? 0 : px > 11 ? 11 : px; /* the cell's rim goes on: the next character joins */
                py = py < 0 ? 0 : py > 17 ? 17 : py;
                const float part = (i & 1 ? fx : 1.0f - fx) * (i & 2 ? fy : 1.0f - fy);
                const int d = osd_dot(c, px, py);
                if (d == 2) white += part;
                if (d == 2 || d == 0) ink += part;
            }
            white = osd_edge(white);
            ink = osd_edge(ink);
            if (ink < white) ink = white;
            const uint32_t grey = ink > 0.0f ? (uint32_t)(255.0f * white / ink + 0.5f) : 0u;
            glyph[c][y * OSD_CW + x] = (uint32_t)(255.0f * ink + 0.5f) << 24 | grey * 0x010101u;
        }
    }
    made[c] = 1;
    return glyph[c];
}

/* whether one of the HUD's panels is under any of this rectangle (the warning glow at the edges does not count) */
static int under_panel(const fpvos_hud *h, int x, int y, int w, int height) {
    for (int Y = y < MAP_Y0 ? MAP_Y0 : y; Y < y + height && Y < FPVOS_HUD_H; Y++)
        for (int side = 0; side < 2; side++) {
            if (!h->have[side]) continue;
            const int r = Y - MAP_Y0;
            const int from = x > h->span[side][r].from ? x : h->span[side][r].from;
            const int to = x + w < h->span[side][r].to ? x + w : h->span[side][r].to;
            for (int X = from; X < to; X++)
                if (h->shown[r * MAP_W + MAP_MX + X] >> 24 > 16) return 1; /* (the ground's faint tips are free) */
        }
    return 0;
}

/* the codes that are plain text in Betaflight's table; every other code there is a symbol and keeps its own picture */
static int osd_is_text(int c) { return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || (c && strchr(".,:-/%+()?!", c)); }

/* a letter or figure for the HD styles: the HUD's font, centred in the cell, with a black rim 2 px wide */
static const uint32_t *osd_text_glyph(const font_t *f, int small, int c) {
    static uint32_t cache[2][128][OSD_CH * OSD_CW];
    static uint8_t made[2][128];
    if (made[small][c]) return cache[small][c];
    const uint8_t *g = glyph(f, (uint32_t)c), *cap = glyph(f, 'H');
    if (!g || !cap) return NULL;
    const uint8_t *data = f->blob + 16 + f->count * 20;
    const int w = (int)le16(g + 4), h = (int)le16(g + 6), yo = (int16_t)le16(g + 10);
    const uint32_t off = le32(g + 16);
    if ((size_t)(data - f->blob) + off + (size_t)w * h > f->size) return NULL;
    const int wide = w > OSD_CW - 4 ? OSD_CW - 4 : w; /* (W and M are narrowed to their cell) */
    const int left = (OSD_CW - wide) / 2;
    const int top = (OSD_CH - (int)le16(cap + 6)) / 2 + yo - (int16_t)le16(cap + 10);
    uint8_t fill[OSD_CH][OSD_CW] = { { 0 } };
    for (int y = 0; y < h; y++)
        for (int x = 0; x < wide; x++)
            if (top + y >= 0 && top + y < OSD_CH) fill[top + y][left + x] = data[off + y * w + x * w / wide];
    for (int y = 0; y < OSD_CH; y++)
        for (int x = 0; x < OSD_CW; x++) {
            unsigned rim = 0;
            for (int j = -2; j <= 2; j++)
                for (int i = -2; i <= 2; i++)
                    if (i * i + j * j <= 5 && y + j >= 0 && y + j < OSD_CH && x + i >= 0 && x + i < OSD_CW && fill[y + j][x + i] > rim)
                        rim = fill[y + j][x + i];
            const unsigned white = fill[y][x], ink = white + rim * (255 - white) / 255 * 7 / 8;
            const unsigned grey = ink ? white * 255 / ink : 0;
            cache[small][c][y * OSD_CW + x] = (uint32_t)ink << 24 | grey * 0x010101u;
        }
    made[small][c] = 1;
    return cache[small][c];
}

/* fpvOS's own OSD: cells that touch are one run, laid out with each letter's width from the run's first cell */
static int fp_advance(const fpvos_hud *f, int c) { return (int)(le16(f->osd + 8 + c * 8 + 2) + 32) / 64; }

static void fp_cell(const surf_t s, const fpvos_hud *f, int c, int x0, int y0, int shadow) {
    const uint8_t *e = f->osd + 8 + c * 8;
    const int w = (int)le16(e);
    const size_t at = OSD_HEAD + (size_t)le32(e + 4) * 2;
    if (at + (size_t)w * OSD_CH * 2 > f->osd_size) return;
    for (int y = 0; y < OSD_CH; y++)
        for (int x = 0; x < w; x++) {
            const unsigned p = le16(f->osd + at + (size_t)(y * w + x) * 2), a = (p >> 12) * 17u;
            if (!a) continue;
            if (shadow)
                pixel(s, x0 + x + 2, y0 + y + 2, 0, a * 140u / 255u);
            else
                pixel(s, x0 + x, y0 + y, (p >> 8 & 15u) * 17u << 16 | (p >> 4 & 15u) * 17u << 8 | (p & 15u) * 17u, a * 235u / 255u);
        }
}

static int fp_text(int c) { return c >= 0x21 && c <= 0x5f && c != '$'; }

static void fp_osd(const fpvos_hud *h, const fpvos_hud *f, const surf_t s, const ar8030_osd_screen *o, int x0, int y0) {
    for (int r = 0; r < AR8030_OSD_ROWS; r++)
        for (int c = 0; c < AR8030_OSD_COLS;) {
            if (!o->cell[r][c] || o->cell[r][c] == ' ') { c++; continue; }
            int run[AR8030_OSD_COLS], n = 0, width = 0;
            const int left = x0 + c * OSD_CW, top = y0 + r * OSD_CH;
            for (; c < AR8030_OSD_COLS; c++) {
                const int v = o->cell[r][c] & 255;
                if (!v || v == ' ') { /* one space between two words stays in the run */
                    if (v != ' ' || !n || !fp_text(run[n - 1]) || c + 1 >= AR8030_OSD_COLS || !fp_text(o->cell[r][c + 1])) break;
                }
                run[n++] = v;
                width += fp_advance(f, v);
            }
            if (h && under_panel(h, left, top, width, OSD_CH)) continue;
            for (int pass = 1; pass >= 0; pass--) /* the whole run's shadow first */
                for (int i = 0, x = left; i < n; x += fp_advance(f, run[i++]))
                    fp_cell(s, f, run[i], x, top, pass);
        }
}

void fpvos_hud_osd(const fpvos_hud *h, const fpvos_hud *fonts, int style, uint32_t *px, const ar8030_osd_screen *o) {
    const surf_t s = { px, FPVOS_HUD_W, FPVOS_HUD_H, 0u };
    const int x0 = (FPVOS_HUD_W - AR8030_OSD_COLS * OSD_CW) / 2, y0 = (FPVOS_HUD_H - AR8030_OSD_ROWS * OSD_CH) / 2;
    if (style == FPVOS_OSD_FPVOS && fonts && fonts->osd) {
        fp_osd(h, fonts, s, o, x0, y0);
        return;
    }
    for (int r = 0; r < AR8030_OSD_ROWS; r++)
        for (int c = 0, end = 0, hidden = 0; c < AR8030_OSD_COLS; c++) {
            const int v = o->cell[r][c];
            if (!v || v == ' ') continue;
            /* a word or a number goes as a whole: half of one would read as another value */
            if (h && c >= end) {
                for (end = c; end < AR8030_OSD_COLS && o->cell[r][end] && o->cell[r][end] != ' '; end++) {}
                hidden = under_panel(h, x0 + c * OSD_CW, y0 + r * OSD_CH, (end - c) * OSD_CW, OSD_CH);
            }
            if (hidden) continue;
            const uint32_t *g = NULL;
            if (fonts && style != FPVOS_OSD_CLASSIC && osd_is_text(v))
                g = osd_text_glyph(&fonts->font[style == FPVOS_OSD_HD_SMALL ? F_STATE : F_MID], style == FPVOS_OSD_HD_SMALL, v);
            if (!g) g = osd_glyph(v);
            for (int y = 0; y < OSD_CH; y++)
                for (int x = 0; x < OSD_CW; x++) {
                    const uint32_t p = g[y * OSD_CW + x];
                    if (p >> 24) pixel(s, x0 + c * OSD_CW + x, y0 + r * OSD_CH + y, p & 0xffffffu, p >> 24);
                }
        }
}

/* ---- the readings, as fpvOS's default layout has them ---- */


typedef struct {
    const theme_t *t;
    const fpvos_hud_data *d;
    const font_t *font;
    float dim, content;      /* link dim; content = dim x the sweep's last phase */
    float fc_dim;            /* 0.75 while the flight controller says nothing */
    int cell_mv, alert;      /* per cell; 0 none, 1 low, 2 critical */
    int blink;               /* the critical headline is in its dark half */
} view_t;

typedef struct { const char *value, *unit; int known, fc, alert; } figure_t; /* value NULL: an empty spot; fc: the flight controller's */

/* the headline: a big figure at the screen edge, smaller ones inboard with a bullet before each; returns the column of
 * the first smaller one, where the state word lines up */
static float figures(surf_t s, const view_t *v, int right, const figure_t *f, int n) {
    const font_t *big = &v->font[F_BIG], *unit = &v->font[F_UNIT], *note = &v->font[F_NOTE];
    const float base = 499.1f;
    float x = EDGE, state_x = EDGE + 46;
    int any = 0, first_small = 1;
    for (int i = 0; i < n; i++) {
        const int is_big = i == 0;
        if (!f[i].value || (!is_big && !f[i].known)) continue;
        const float d = v->content * (f[i].fc ? v->fc_dim : 1.0f);
        if (any) {
            wtext(s, unit, right, x, base, BULLET, scale_rgb(0xffffff, v->content * 0.42f));
            x += (float)advance(unit, BULLET) / KX + UNIT_X;
        }
        any = 1;
        if (!is_big && first_small) state_x = x, first_small = 0;
        if (!f[i].known) {
            wtext(s, big, right, x, base, "--", 0x737373);
            x += (float)advance(big, "--") / KX + UNIT_X;
            continue;
        }
        const font_t *vf = is_big ? big : unit, *uf = is_big && strlen(f[i].unit) <= 2 ? unit : note;
        uint32_t vc = is_big ? scale_rgb(v->t->text, d) : scale_rgb(0xffffff, d * 0.82f);
        uint32_t uc = scale_rgb(v->t->text, d * 0.72f);
        if (f[i].alert)
            vc = uc = scale_rgb(v->alert == 2 ? v->t->crit : v->t->warn, d * (v->blink ? 0.22f : 1.0f));
        const float va = (float)number_advance(vf, f[i].value) / KX, ua = (float)advance(uf, f[i].unit) / KX;
        if (right) {
            wtext(s, uf, right, x, base, f[i].unit, uc);
            wtext(s, vf, right, x + ua, base, f[i].value, vc);
        } else {
            wtext(s, vf, right, x, base, f[i].value, vc);
            wtext(s, uf, right, x + va, base, f[i].unit, uc);
        }
        x += va + ua + UNIT_X;
    }
    return state_x;
}

typedef struct { const char *label; float level; uint32_t colour, name; float dim; int thin; } track_t; /* label NULL: none */

static void tracks(surf_t s, const view_t *v, int right, const track_t *t, float sweep) {
    const font_t *f = &v->font[F_LABEL];
    float wide = 0;
    for (int i = 0; i < 2; i++)
        if (t[i].label) wide = fmaxf(wide, (float)advance(f, t[i].label) / KX);
    const float from = EDGE + wide + 12.0f;
    for (int i = 0; i < 2; i++) {
        const int thin = t[i].thin;
        if (!t[i].label) continue;
        const float lo = i == 0 ? 0.70f : thin ? 0.55f : 0.60f, hi = thin ? 0.85f : 1.0f;
        wtext(s, f, right, EDGE, i == 0 ? 524.2f : 534.2f, t[i].label, scale_rgb(t[i].name, t[i].dim));
        track(s, right, from, 271.0f, i == 0 ? 516.0f : 530.0f, i == 0 ? 9.0f : 4.0f, thin ? 12 : 20, t[i].level,
              t[i].colour, clamp01(lo * t[i].dim), clamp01(hi * t[i].dim), sweep);
    }
}

/* a row's pieces: an icon or a text, `gap` tenths of the icon gap after what is before it */
typedef struct { int icon; const char *text; uint32_t rgb; int gap; } part_t;

/* the row at design `y`, opening with its own icon; on the right the pieces end against it */
static void row(surf_t s, const view_t *v, int right, int which, float y, const part_t *p, int n) {
    const font_t *f = &v->font[F_ROW];
    const float igap = 8.0f, base = y - 4.05f, mid = y - 8.1f;
    const uint32_t white = scale_rgb(v->t->text, v->content);
    float x = EDGE;
    icon(s, right, x, mid, which, white);
    x += ICON_W + igap;
    for (int k = 0; k < n; k++) {
        const part_t *q = &p[right ? n - 1 - k : k];
        const float w = q->text ? (float)advance(f, q->text) / KX : ICON_W;
        if (k) x += igap * (float)p[right ? n - k : k].gap / 10.0f;
        if (!q->text) icon(s, right, x, mid, q->icon, white);
        else wtext(s, f, right, x, base, q->text, q->rgb);
        x += w;
    }
}

/* fpvOS's colour for a temperature: amber from `warn`, red from `hot` */
static uint32_t temp_rgb(int c, int warn, int hot, uint32_t normal) { return c >= hot ? RED : c >= warn ? AMBER : normal; }

static int snapped_fps(int fps) {
    static const int rates[] = { 24, 25, 30, 48, 50, 60, 90, 100, 120 };
    int best = fps, delta = 2;
    for (size_t i = 0; i < sizeof rates / sizeof *rates; i++)
        if (abs(fps - rates[i]) <= delta) delta = abs(fps - rates[i]), best = rates[i];
    return best;
}

/* ---- the frame ---- */

#define WIPE_US   900000u
#define HOLD_US   1800000u
#define SWEEP_US  420000u
#define IDLE_US   800000u
#define DROP_US   1500000u
#define ANIM_US   33000 /* between frames while something moves */

/* the soonest the caller has to draw again; 0: not until a value changes */
static void again(int *next, int us) {
    if (!*next || us < *next) *next = us;
}

/* fpvOS's link warning: a glow along the top and bottom edges, fading in fast, out slowly, breathing */
static void edge_glow(uint32_t *px, anim_t *a, uint64_t now, int level, int *next) {
    static const float INSET[] = { 0.0f, 0.04f, 0.12f, 0.45f, 1.0f }, ALPHA[] = { 1.0f, 1.0f, 0.55f, 0.18f, 0.0f };
    float dt = a->last_us && now > a->last_us ? (float)(now - a->last_us) / 1e6f : 1.0f / 30.0f;
    if (dt > 0.1f) dt = 0.1f;
    if ((a->edge_a <= 0.001f || a->edge_a >= 0.999f) && dt > 1.0f / 30.0f) dt = 1.0f / 30.0f;
    if (level && !a->edge_level) a->edge_since = now;
    const float target = level ? 1.0f : 0.0f, step = dt / (level ? 0.15f : 0.60f);
    a->edge_a = a->edge_a < target ? fminf(target, a->edge_a + step) : fmaxf(target, a->edge_a - step);
    if (level) a->edge_level = level;
    if (a->edge_a <= 0) { a->edge_level = 0; return; }
    again(next, a->edge_a != target ? ANIM_US : 125000); /* the breathing, 8 a second */
    const float t = (float)((now - a->edge_since) % 10000000u) / 1e6f;
    const float breath = floorf((0.65f + 0.35f * (0.5f + 0.5f * sinf(t * 7.54f))) * 24 + 0.5f) / 24;
    const uint32_t rgb = a->edge_level >= 2 ? RED : AMBER;
    const float depth = 0.15f * FPVOS_HUD_H, strength = 0.75f * a->edge_a * breath;
    const surf_t s = { px, FPVOS_HUD_W, FPVOS_HUD_H, 0u };
    uint16_t along[FPVOS_HUD_W];
    for (int x = 0; x < FPVOS_HUD_W; x++) {
        const float u = fabsf(((float)x + 0.5f) / FPVOS_HUD_W * 2 - 1);
        along[x] = (uint16_t)(256.0f * clamp01((0.88f - u) / (0.88f - 0.6336f)));
    }
    for (int j = 0; (float)j < depth; j++) {
        const float in = ((float)j + 0.5f) / depth;
        int k = 0;
        while (k < 3 && in > INSET[k + 1]) k++;
        const float al = ALPHA[k] + (ALPHA[k + 1] - ALPHA[k]) * (in - INSET[k]) / (INSET[k + 1] - INSET[k]);
        const unsigned row_a = (unsigned)(255.0f * strength * al);
        for (int x = 0; x < FPVOS_HUD_W; x++) {
            const unsigned al8 = row_a * along[x] >> 8;
            if (!al8) continue;
            /* mostly over nothing, which needs no blending */
            uint32_t *top = &px[j * FPVOS_HUD_W + x], *bot = &px[(FPVOS_HUD_H - 1 - j) * FPVOS_HUD_W + x];
            if (*top) pixel(s, x, j, rgb, al8);
            else *top = rgb | al8 << 24;
            if (*bot) pixel(s, x, FPVOS_HUD_H - 1 - j, rgb, al8);
            else *bot = rgb | al8 << 24;
        }
    }
}

/* a word's shown fraction once the wipe front is at design column `front` */
static float wiped(float front, float x, float w) { return w <= 0 ? 1.0f : clamp01((front - x) / w); }

/* fpvOS's side pick (ui/canopy.hpp, hud/osd_frame.cpp): the picked panel lifts 3 % of the screen's height and the other
 * sinks by 0.6 of that; the one unfolding into its settings sinks out of the way under them. */
#define WAKE_TAU   0.09f
#define LIFT_TAU   0.08f
#define OPEN_TAU   0.09f
#define LIFT_PX    (0.03f * FPVOS_HUD_H)
#define SINK_PX    (0.45f * FPVOS_HUD_H)

static void ease_to(float *v, float target, float tau, float dt, int *next) {
    *v += (target - *v) * (1.0f - expf(-dt / tau));
    if (fabsf(target - *v) < 0.002f) *v = target;
    else again(next, ANIM_US);
}

static void menu_motion(fpvos_hud *h, const fpvos_hud_data *d, uint64_t now, int *next) {
    anim_t *a = &h->anim;
    /* a step from rest is one frame, not the time since the last drawing */
    float dt = a->menu_us && now > a->menu_us ? (float)(now - a->menu_us) * 1e-6f : 1.0f / 60.0f;
    /* by the time gone: slow drawing gives fewer frames, not a slower opening */
    if (dt > 0.25f) dt = 0.25f;
    int moving = 0;
    ease_to(&a->menu_wake, d->menu != FPVOS_HUD_MENU_SHUT ? 1.0f : 0.0f, WAKE_TAU, dt, &moving);
    for (int i = 0; i < 2; i++) {
        const float to = d->menu == FPVOS_HUD_MENU_PICKING ? d->menu_side == i ? 1.0f : -0.6f : 0.0f;
        ease_to(&a->lift[i], to, LIFT_TAU, dt, &moving);
        ease_to(&a->open[i], d->menu == FPVOS_HUD_MENU_UNFOLDED && d->menu_side == i ? 1.0f : 0.0f, OPEN_TAU, dt, &moving);
        h->dy[i] = (int)lroundf(a->open[i] * SINK_PX - a->lift[i] * LIFT_PX);
    }
    a->menu_us = moving ? now : 0;
    if (moving) again(next, moving);
}

/* ---- what each spot shows (include/fpvos_layout.h; kestrel-gnd ui/canopy_slots.cpp) ---- */

static float spot_figures(surf_t s, const fpvos_hud *h, const view_t *v, const fpvos_hud_data *d, int side) {
    char text[3][24];
    figure_t f[3] = { { 0 } };
    const int shown_mv = v->cell_mv && !d->pack_volts ? v->cell_mv : d->pack_mv;
    for (int i = 0; i < 3; i++) {
        char *t = text[i];
        figure_t *o = &f[i];
        t[0] = 0;
        o->value = t, o->fc = 1;
        switch (h->layout.at[side][FPVOS_SLOT_BIG + i]) {
        case FPVOS_FIELD_VOLTAGE:
            o->unit = "V", o->known = shown_mv > 0, o->alert = o->known && v->alert;
            if (o->known) snprintf(t, sizeof text[i], "%d.%02d", shown_mv / 1000, shown_mv % 1000 / 10);
            break;
        case FPVOS_FIELD_CURRENT:
            o->unit = "A", o->known = d->pack_mv > 0;
            if (o->known) snprintf(t, sizeof text[i], "%d.%d", d->amps_ca / 100, abs(d->amps_ca % 100) / 10);
            break;
        case FPVOS_FIELD_SPEED:
            o->unit = "km/h", o->known = d->speed_kmh >= 0;
            if (o->known) snprintf(t, sizeof text[i], "%d", d->speed_kmh);
            break;
        case FPVOS_FIELD_DISTANCE:
            o->unit = "m", o->fc = 0, o->known = d->dist_m >= 0;
            if (o->known) snprintf(t, sizeof text[i], "%d", d->dist_m);
            break;
        case FPVOS_FIELD_ALTITUDE:
            o->unit = "m", o->known = d->have_alt;
            if (o->known) snprintf(t, sizeof text[i], "%d", d->alt_m);
            break;
        case FPVOS_FIELD_LINK_QUALITY:
            o->unit = "LQ", o->known = d->rc_lq >= 0;
            if (o->known) snprintf(t, sizeof text[i], "%d", d->rc_lq);
            break;
        case FPVOS_FIELD_FLIGHT_TIMER:
            o->unit = "", o->known = d->flight_s >= 0;
            if (o->known) snprintf(t, sizeof text[i], "%d'%02d\"", d->flight_s / 60, d->flight_s % 60);
            break;
        default: o->value = NULL; break;
        }
    }
    view_t here = *v;
    if (d->fc_stale) here.fc_dim = 0.75f;
    return figures(s, &here, side, f, 3);
}

static void spot_tracks(surf_t s, const fpvos_hud *h, const view_t *v, const fpvos_hud_data *d, int present, int side, float sweep) {
    const theme_t *t = v->t;
    const float fcd = v->content * v->fc_dim;
    const uint32_t batt = v->alert == 2 ? t->crit : t->warn;
    const float cell_level = v->cell_mv > 2500 ? clamp01(((float)v->cell_mv - 3300.0f) / 900.0f) : 0;
    const int warn = present ? fpvos_hud_link_warn(d) : 0;
    const uint32_t video = warn == 2 ? RED : warn ? AMBER : t->accent;
    track_t list[2] = { { 0 } };
    for (int i = 0; i < 2; i++) {
        switch (h->layout.at[side][FPVOS_SLOT_BAR1 + i]) {
        case FPVOS_FIELD_CELL:
            list[i] = (track_t){ "CELL", v->alert ? fmaxf(0.12f, cell_level) : cell_level, v->alert ? batt : t->data,
                                 v->alert ? batt : t->text, fcd * (v->blink ? 0.22f : 1.0f), 0 };
            break;
        case FPVOS_FIELD_SAG:
            list[i] = (track_t){ "SAG", v->cell_mv ? clamp01((float)d->sag_mv / 500.0f) : 0, t->accent, t->accent, fcd, 0 };
            break;
        case FPVOS_FIELD_RC: /* the control link's quality as its length, where the OSD shows it */
            list[i] = (track_t){ d->rc_lq >= 0 ? "RC LQ" : "RC --", d->rc_lq > 0 ? clamp01((float)d->rc_lq / 100.0f) : 0,
                                 t->data, t->text, v->content, 0 };
            break;
        case FPVOS_FIELD_VIDEO:
            list[i] = (track_t){ "VIDEO", d->range_blocks > 0 ? (float)d->range_blocks / 12.0f : 0, video, video, v->content, 1 };
            break;
        }
    }
    tracks(s, v, side, list, sweep);
}

static void spot_rows(surf_t s, const fpvos_hud *h, const view_t *v, const fpvos_hud_data *dp, int present, int side) {
    const fpvos_hud_data d = *dp;
    const theme_t *t = v->t;
    const uint32_t white = scale_rgb(t->text, v->content), soft = scale_rgb(t->text, v->content * 0.68f);
    for (int k = 0; k < 2; k++) {
        const float y = k ? 584.0f : 560.0f;
        part_t p[5];
        int n = 0;
        switch (h->layout.at[side][FPVOS_SLOT_ROW1 + k]) {
        case FPVOS_FIELD_FLIGHT: {
            char home[24] = "";
            if (d.mode[0]) p[n++] = (part_t){ 0, d.mode, white, 10 };
            if (d.dist_m >= 0) {
                if (d.dist_m >= 1000) snprintf(home, sizeof home, "%d.%02dkm", d.dist_m / 1000, d.dist_m % 1000 / 10);
                else snprintf(home, sizeof home, "%dm", d.dist_m);
                p[n++] = (part_t){ 0, BULLET, soft, 10 };
                p[n++] = (part_t){ ICON_DISTANCE, NULL, 0, 10 };
                p[n++] = (part_t){ 0, home, white, 10 };
            }
            row(s, v, side, ICON_DRONE, y, p, n);
            break;
        }
        case FPVOS_FIELD_RECEIVER: {
            char gtemp[16] = "--C", gpct[16] = "";
            /* fpvOS's temperature colours: amber from 70, red from 85 */
            if (d.goggles_temp_c != AR8030_NO_TEMP) snprintf(gtemp, sizeof gtemp, "%dC", d.goggles_temp_c);
            p[n++] = (part_t){ 0, gtemp, d.goggles_temp_c != AR8030_NO_TEMP ? scale_rgb(temp_rgb(d.goggles_temp_c, 70, 85, t->text), v->content) : white, 10 };
            if (d.goggles_pct >= 0) {
                snprintf(gpct, sizeof gpct, "%d%%", d.goggles_pct);
                p[n++] = (part_t){ 0, gpct, scale_rgb(d.goggles_pct <= 15 ? RED : d.goggles_pct <= 25 ? AMBER : t->text, v->content), 16 };
            }
            row(s, v, side, ICON_GOGGLES, y, p, n);
            break;
        }
        case FPVOS_FIELD_AIR_UNIT: {
            char head[64] = "", temp[16] = "";
            if (d.mhz > 0) snprintf(head, sizeof head, "VTX %d@%dMHz", d.mhz, d.width_mhz);
            else snprintf(head, sizeof head, "VTX CH%d", fpvos_ch_number(d.channel));
            size_t at = strlen(head);
            const char *cap = d.air_auto ? " (A)" : "";
            if (d.air_mw >= 1000) snprintf(head + at, sizeof head - at, " " BULLET " %d.%dW%s", d.air_mw / 1000, d.air_mw == 2000 ? 5 : d.air_mw % 1000 / 100, cap);
            else if (d.air_mw > 0) snprintf(head + at, sizeof head - at, " " BULLET " %dmW%s", d.air_mw, cap);
            p[n++] = (part_t){ 0, head, white, 10 };
            if (d.air_temp_c != AR8030_NO_TEMP) {
                at = strlen(head);
                snprintf(head + at, sizeof head - at, " " BULLET " ");
                snprintf(temp, sizeof temp, "%dC", d.air_temp_c);
                p[n++] = (part_t){ 0, temp, scale_rgb(temp_rgb(d.air_temp_c, 70, 85, t->text), v->content), 0 };
            }
            row(s, v, side, ICON_DRONE, y, p, n);
            break;
        }
        case FPVOS_FIELD_VIDEO_LINK: {
            char mbps[32] = "--", lat[16] = "--", mode[24] = "--", rate[96];
            if (present) {
                const double video = d.kbps / 1000.0, link = d.link_kbps / 1000.0; /* fpvOS's line (ui/right_panel_text.hpp) */
                if (video > 0.05 && link > 0.05) snprintf(mbps, sizeof mbps, "%.1f/%.1fMbps", video, link);
                else if (video > 0.05) snprintf(mbps, sizeof mbps, "%.1fMbps", video);
                if (d.latency_ms >= 0) snprintf(lat, sizeof lat, "%dms", d.latency_ms);
                const int lines = d.pic_h == 1044 || d.pic_h == 1048 || d.pic_h == 1088 ? 1080 : d.pic_h;
                if (lines > 0 && d.fps > 0) snprintf(mode, sizeof mode, "%dp%d", lines, snapped_fps(d.fps));
                else if (lines > 0) snprintf(mode, sizeof mode, "%dp", lines);
            }
            snprintf(rate, sizeof rate, "%s " BULLET " %s " BULLET " %s", mbps, lat, mode);
            p[0] = (part_t){ 0, rate, white, 10 };
            row(s, v, side, ICON_GOGGLES, y, p, 1);
            break;
        }
        }
    }
}

void fpvos_hud_layout(fpvos_hud *h, const char *text) {
    h->layout = fpvos_layout_parse(text);
    h->have[0] = h->have[1] = 0;
}

/* While a side is being picked: each panel's name over it, on its slant, and under it what it holds (fpvOS
 * hud/hud_menu.cpp draw_canopy_pick). Into the flat panel, so the projection gives it the panel's depth. */
static void pick_names(fpvos_hud *h, surf_t wing, const theme_t *t, const fpvos_hud_data *d, int right) {
    const anim_t *a = &h->anim;
    const float pick = a->menu_wake * (1.0f - fmaxf(a->open[0], a->open[1]));
    if (pick <= 0.003f) return;
    const int on = d->menu_side == right;
    const char *name = right ? "AIR UNIT  >" : "<  GROUND UNIT";
    const char *list = right ? "VIDEO   RADIO   SERIAL   INFO" : "HUD   DISPLAY   DVR   ALERTS   SYSTEM";
    const font_t *fs = &h->font[F_STATE], *fu = &h->font[F_UNIT];
    const float x0 = right ? fx_of(1, EDGE) - (float)advance(fs, name) : fx_of(0, EDGE);
    const float x1 = right ? fx_of(1, EDGE) - (float)advance(fu, list) : fx_of(0, EDGE);
    /* faded by darkening: over the panel's ground and the picture it reads as fpvOS's alpha does */
    glyphs(wing, fs, x0, fy_of(407.0f), name, scale_rgb(on ? t->accent : t->quiet, pick), 0, 1);
    glyphs(wing, fu, x1, fy_of(427.0f), list, scale_rgb(on ? t->text : t->quiet, pick * (on ? 0.85f : 0.6f)), 0, 1);
}

/* ---- fpvOS's ARENA (hud/hud_arena.cpp, render/canvas_gles.cpp hex_panel and stacked_bar): drawn flat in its
 * world units, then yawed by the same projection as the canopy, without the canopy's slant ---- */

#define ARENA_FH 1.32486f /* tan(0.785 / 2) * 3.2 */
#define ARENA_FW (ARENA_FH * FPVOS_HUD_W / FPVOS_HUD_H)

static float arena_x(const fpvos_hud *h, int right, float wx) { return fx_of(right, (right ? h->ex - wx : wx + h->ex) / h->ux); }
static float arena_y(const fpvos_hud *h, float wy) { return fy_of(620 - 12 - (wy - h->by) / h->uy); }

/* how much of the pixel around `p`, `size` wide, lies in [from, from + width] */
static float arena_cover(float p, float size, float from, float width) {
    return clamp01((fminf(p + size / 2, from + width) - fmaxf(p - size / 2, from)) / size);
}

static void arena_ground(surf_t s, const fpvos_hud *h, int right, uint32_t ground) {
    const float x = right ? ARENA_FW - 1.2f - 0.05f : -ARENA_FW, w = 1.2f, tall = 0.9f;
    const float pw = h->ux / KX, ph = h->uy / KY;
    for (int j = 0; j < s.h; j++) {
        const float wy = h->by + (620 - 12 - (WING_Y0 + ((float)j + 0.5f) / KY)) * h->uy;
        const float ry = (wy + ARENA_FH) / tall;
        if (ry < 0 || ry > 1) continue;
        const float sw = w * (1.0f - 0.3f * ry), from = x + (w - sw) / 2;
        for (int i = 0; i < s.w; i++) {
            const float dx = right ? WING_X1 - ((float)i + 0.5f) / KX : WING_X0 + ((float)i + 0.5f) / KX;
            const float wx = right ? h->ex - dx * h->ux : dx * h->ux - h->ex;
            /* unless it is set in from the edge, the ground goes on past its outer side, for when the panel is moved in */
            const int past = h->inset == 0 && (right ? wx > from + sw / 2 : wx < from + sw / 2);
            const float in = past ? 1.0f : arena_cover(wx, pw, from, sw);
            const float rx = past && (right ? wx > from + sw : wx < from) ? (right ? 1.0f : 0.0f) : clamp01((wx - from) / sw);
            if (in <= 0) continue;
            const float fade_x = right ? rx : 1.0f - rx, fade_top = 1.0f - ry;
            pixel(s, i, j, ground, (unsigned)(255.0f * 0.95f * fminf(1.0f, 1.25f * fade_x * fade_top) * in + 0.5f));
            /* the converging grid: 8 rows of it and 10 columns */
            const float a = 255.0f * 0.95f * 0.40f * in;
            const int row = (int)lroundf(ry * 8), col = (int)lroundf(rx * 10);
            const float ly = -ARENA_FH + (float)row / 8 * tall, line_y = arena_cover(wy, ph, ly, 0.003f);
            if (line_y > 0) pixel(s, i, j, 0xffffff, (unsigned)(a * fade_x * (1.0f - (float)row / 8) * line_y + 0.5f));
            const float lx = from + (float)col / 10 * sw, line_x = arena_cover(wx, pw, lx, 0.002f);
            const float cfade = right ? (float)col / 10 : 1.0f - (float)col / 10;
            if (line_x > 0) pixel(s, i, j, 0xffffff, (unsigned)(a * cfade * fade_top * line_x + 0.5f));
        }
    }
}

static void arena_draw(surf_t s, const fpvos_hud *h, int right, const fpvos_arena_panel *p) {
    const float s_y0 = -ARENA_FH + 0.23f; /* margins and slant offsets of hud_arena.cpp, at UI scale 1 */
    const float outer = right ? ARENA_FW - 0.34f : -ARENA_FW + 0.34f;
    const float bar_x = right ? outer - FPVOS_ARENA_WIDTH : outer;
    const int total = (int)(FPVOS_ARENA_WIDTH / (FPVOS_ARENA_SEGMENT + FPVOS_ARENA_SPACING));
    const float step = FPVOS_ARENA_SEGMENT + FPVOS_ARENA_SPACING;
    for (int k = 0; k < p->parts; k++) {
        float value[1] = { p->part[k].value };
        int lit[1];
        fpvos_arena_segments(value, 1, total, lit);
        const float y = s_y0 + p->part[k].y;
        for (int i = 0; i < lit[0]; i++) {
            const float cx = right ? bar_x + FPVOS_ARENA_WIDTH - FPVOS_ARENA_SEGMENT - (float)i * step : bar_x + (float)i * step;
            fill(s, arena_x(h, right, cx), arena_y(h, y + p->part[k].height), arena_x(h, right, cx + FPVOS_ARENA_SEGMENT),
                 arena_y(h, y), p->part[k].rgb, 0.9f);
        }
    }
    for (int k = 0; k < p->rows; k++) {
        const fpvos_arena_row *r = &p->row[k];
        /* fpvOS's text is 40 of the 64 its line is high, its baseline a quarter up */
        const font_t *f = &h->font[r->size > 0.06f ? F_ARENA : F_ROW];
        const float base = arena_y(h, s_y0 + r->y + r->size * 0.25f);
        const float inset = r->size / 32.0f, lead = (float)advance(f, r->lead);
        float x = arena_x(h, right, outer + (right ? 0 : inset));
        if (right) x -= (float)advance(f, r->text);
        else x += lead;
        glyphs(s, f, x, base, r->text, r->rgb, 0, 1);
        if (r->lead[0]) glyphs(s, f, x - lead, base, r->lead, r->lead_rgb, 0, 1);
    }
}

static void arena_input(fpvos_arena_input *in, const fpvos_hud_data *d, const theme_t *t, int present) {
    memset(in, 0, sizeof *in);
    in->full = d->style == 2;
    in->video_active = present && !d->frozen && d->pic_h > 0;
    in->width = d->pic_w, in->height = d->pic_h, in->fps = snapped_fps(d->fps);
    in->mbps = d->kbps > 0 ? (float)d->kbps / 1000.0f : 0.0f;
    in->latency_ms = d->latency_ms > 0 ? (float)d->latency_ms : 0.0f;
    in->connected = present;
    in->mcs = d->mcs;
    in->standby = d->low_power == 1;
    if (d->air_mw >= 1000) snprintf(in->power, sizeof in->power, "%d.%dW%s", d->air_mw / 1000, d->air_mw == 2000 ? 5 : d->air_mw % 1000 / 100, d->air_auto ? " (A)" : "");
    else if (d->air_mw > 0) snprintf(in->power, sizeof in->power, "%dmW%s", d->air_mw, d->air_auto ? " (A)" : "");
    in->rx_mbps = (float)d->link_kbps / 1000.0f;
    in->freq_mhz = d->mhz, in->width_mhz = d->width_mhz;
    in->data = t->data, in->live = t->accent;
}

int fpvos_hud_draw(fpvos_hud *h, uint32_t *px, const fpvos_hud_data *now_d, int theme, uint64_t now) {
    const theme_t *t = &THEMES[theme >= 0 && theme < FPVOS_HUD_THEMES ? theme : 0];
    const surf_t wing = { h->wing, WING_W, WING_H, 0u };
    anim_t *a = &h->anim;
    int next = 0;
    if (!h->layered) memset(px, 0, sizeof *px * FPVOS_HUD_W * FPVOS_HUD_H);
    h->live[0] = h->live[1] = 0;

    /* whether an aircraft is there, held through 1.5 s of silence; its last readings stay while it is not */
    if (now_d->link_pct >= 0) {
        a->down_us = 0, a->present = 1, a->ever = 1;
        a->held = *now_d;
    } else if (a->present) {
        if (!a->down_us) a->down_us = now;
        if (now - a->down_us >= DROP_US) a->present = 0;
        else again(&next, 100000);
    }
    fpvos_hud_data d = a->ever ? a->held : *now_d;
    d.goggles_temp_c = now_d->goggles_temp_c, d.goggles_pct = now_d->goggles_pct;
    d.rec_s = now_d->rec_s, d.channel = now_d->channel;
    d.pack_volts = now_d->pack_volts, d.quiet_alert = now_d->quiet_alert;
    d.quiet_rec = now_d->quiet_rec, d.quiet_edge = now_d->quiet_edge;
    d.menu_awake = now_d->menu_awake, d.debug = now_d->debug, d.rec_stream = now_d->rec_stream;
    memcpy(d.rec_why, now_d->rec_why, sizeof d.rec_why);
    d.menu = now_d->menu, d.menu_side = now_d->menu_side, d.menu_only = now_d->menu_only;
    d.style = now_d->style;
    if (h->arena != (d.style && !d.menu_only)) {
        h->arena = d.style && !d.menu_only;
        h->have[0] = h->have[1] = 0;
        make_map(h);
    }
    if (d.quiet_rec) d.rec_s = -1;
    if (!a->present) d.armed = now_d->armed;

    if (a->present != a->linked_prev) {
        if (a->present) a->link_up = now;
        else a->link_down = now;
        a->linked_prev = a->present;
    }
    if (a->present) {
        const int due = fpvos_hud_hold_apply(&a->hold, &d, now);
        if (due) again(&next, due);
    } else a->hold.at_us = 0;
    float idle_dim = 1, rail_dim = 1, mark = 0, f_rule = 1, f_shade = 1, f_block = 1;
    menu_motion(h, &d, now, &next);
    if (d.menu_only) {
        if (a->menu_wake <= 0) return next;
        for (int i = 0; i < 2; i++) {
            memset(h->wing, 0, sizeof h->wing);
            pick_names(h, wing, t, &d, i);
            project_wing(h, px, i);
        }
        a->last_us = now;
        return next;
    }
    if (d.style) {
        /* fpvOS shows ARENA's panels with or without a link: they say IDLE */
        fpvos_arena_input in;
        fpvos_arena_panel panel;
        arena_input(&in, &d, t, a->present);
        for (int i = 0; i < 2; i++) {
            wing_ground(h, i, t->ground, 0.0f, 1);
            (i ? fpvos_arena_right : fpvos_arena_left)(&in, &panel);
            arena_draw(wing, h, i, &panel);
            pick_names(h, wing, t, &d, i);
            project_wing(h, px, i);
        }
        a->last_us = now;
        return next;
    }
    if (!a->ever) {
        /* as fpvOS: no panels before the first link, unless the menu is open; they fade in and out with it */
        const float to = d.menu_awake ? 1.0f : 0.0f;
        const float dt = a->wake_us && now > a->wake_us ? (float)(now - a->wake_us) * 1e-6f : 0.0f;
        a->wake += (to - a->wake) * (1.0f - expf(-dt / 0.09f));
        if (fabsf(to - a->wake) < 0.02f) a->wake = to;
        a->wake_us = now;
        if (a->wake != to) again(&next, ANIM_US);
        if (a->wake <= 0) {
            h->have[0] = h->have[1] = 0;
            if (!d.menu_awake) a->wake_us = 0;
            a->last_us = now;
            return next;
        }
        idle_dim = rail_dim = 0.65f * a->wake, mark = 1;
    } else if (!a->present) {
        const uint64_t e = now - a->link_down;
        idle_dim = rail_dim = 0.5f, mark = 1;
        if (e < IDLE_US) {
            again(&next, ANIM_US);
            idle_dim = rail_dim = 1 - 0.5f * fminf(1.0f, (float)e / 240000.0f);
            const float pt = ((float)e - 240000.0f) / 360000.0f;
            if (pt > 0 && pt < 1) rail_dim = 0.5f + 0.5f * sinf(pt * 3.14159265f);
            mark = clamp01(((float)e - 440000.0f) / 240000.0f);
        }
    }
    if (a->present && now - a->link_up < SWEEP_US) {
        const float e = (float)(now - a->link_up);
        again(&next, ANIM_US);
        f_rule = fminf(1.0f, e / 120000.0f);
        f_shade = clamp01((e - 120000.0f) / 140000.0f);
        f_block = clamp01((e - 260000.0f) / 160000.0f);
    }

    const int armed = d.armed == 1;
    const int fc = d.pack_mv > 0 || d.mode[0] || d.have_alt || d.speed_kmh >= 0 || d.dist_m >= 0;
    view_t v = { .t = t, .d = &d, .font = h->font, .dim = idle_dim, .content = idle_dim * f_block, .fc_dim = fc && !d.fc_stale ? 1.0f : 0.75f };
    v.cell_mv = d.pack_mv > 0 && d.cells > 0 ? d.pack_mv / d.cells : 0;
    /* the flight controller's warning, as fpvOS: no thresholds of our own */
    v.alert = a->present && !d.fc_stale && !d.quiet_alert ? d.batt_alert : 0;
    v.blink = v.alert == 2 && now / 200000u % 2 == 1;
    if (v.alert == 2) again(&next, 200000);
    else if (v.alert) again(&next, 600000);

    /* arm or disarm: the rails and the state word change from one end over 0.9 s */
    if (d.armed != a->arm_prev) {
        if (armed != (a->arm_prev == 1) || a->arm_prev == -2) {
            a->arm_change = a->arm_prev == -2 ? 0 : now;
            memcpy(a->tag_old, a->tag_shown, sizeof a->tag_old);
        }
        a->arm_prev = d.armed;
    }
    float wipe = 1;
    if (a->arm_change && now - a->arm_change < WIPE_US) wipe = (float)(now - a->arm_change) / WIPE_US, again(&next, ANIM_US);
    const float span = FRAME_END + BLEED, front = armed ? -BLEED + span * wipe : FRAME_END - span * wipe;
    const uint32_t nc = armed ? t->accent : REST, oc = armed ? REST : t->accent;
    const rail_t lr = { .front = front, .reach = FRAME_END * f_rule, .dim = rail_dim, .head = armed ? nc : oc, .tail = armed ? oc : nc };
    const rail_t rr = lr;
    const font_t *fs = &h->font[F_STATE], *frow = &h->font[F_ROW];

    /* ---- the left panel: the aircraft and these goggles ---- */
    wing_ground(h, 0, t->ground, f_shade * idle_dim, 0);

    const float state_x = spot_figures(wing, h, &v, &d, 0);

    /* the top rail, broken around REC and the state word */
    const int hold = a->arm_change && now - a->arm_change < HOLD_US;
    if (hold) again(&next, 100000);
    char tagbuf[16];
    const char *tag = NULL;
    if (armed && d.flight_s >= 0 && !hold) snprintf(tagbuf, sizeof tagbuf, "%d'%02d\"", d.flight_s / 60, d.flight_s % 60), tag = tagbuf;
    else if (armed) tag = "ARMED";
    else if (d.armed == 0) tag = "DISARMED";
    if (!v.alert) a->warn_since = 0;
    else if (!a->warn_since && !(hold && armed)) a->warn_since = now;
    const char *warning = a->warn_since && !(tag && (now - a->warn_since) / 1200000u % 2 == 1)
                              ? v.alert == 2 ? "LAND NOW" : "LOW BATT" : NULL;
    if (warning) tag = warning;

    /* REC, or for a moment why a recording went off; outboard of it, the Debug mark (ui/status_icons.hpp) */
    const int recording = d.rec_s >= 0;
    const int rec = recording || d.rec_why[0];
    if (!recording) a->rec_since = 0;
    else if (!a->rec_since) a->rec_since = now;
    const char *said = recording ? "REC" : d.rec_why;
    const float rec_word = rec ? (float)advance(frow, said) / KX : 0.0f;
    const float bug_w = 12.0f * 22.6f / 21.9f * KY / KX;
    const float icons_w = d.debug ? bug_w + 7.0f : 0.0f;
    const float rec_w = rec ? 8.4f + 6.0f + rec_word : 0.0f;
    const int bar = rec || d.debug;
    const float bar_w = rec ? icons_w + rec_w : d.debug ? bug_w : 0.0f;
    float lx = state_x;
    if (tag && bar) lx += bar_w + 24.0f;

    const char *old = a->tag_old[0] && !warning && wipe < 1 ? a->tag_old : NULL;
    /* the word ends where the flat panel does: with REC and the Debug mark before it, DISARMED would be cut */
    if (tag && bar) lx = fminf(lx, fmaxf(bar_w + 14.0f, WING_X1 - 4.0f - (float)advance(fs, tag) / KX));
    float new_from = 0, new_to = 1, old_from = 1, old_to = 1, new_w = 0, old_w = 0;
    float gap[2][2];
    int gaps = 0;
    if (tag) {
        new_w = (float)advance(fs, tag) / KX;
        if (old) {
            old_w = (float)advance(fs, old) / KX;
            const float fn = wiped(front, lx, new_w), fo = wiped(front, lx, old_w);
            if (armed) new_to = fn, old_from = fo;
            else new_from = fn, old_from = 0, old_to = fo;
        }
        if (new_to > new_from) gap[gaps][0] = lx + new_w * new_from - 8, gap[gaps][1] = lx + new_w * new_to + 10, gaps++;
        if (old && old_to > old_from) gap[gaps][0] = lx + old_w * old_from - 8, gap[gaps][1] = lx + old_w * old_to + 10, gaps++;
        if (gaps == 2 && gap[1][0] < gap[0][0]) {
            const float x0 = gap[0][0], x1 = gap[0][1];
            gap[0][0] = gap[1][0], gap[0][1] = gap[1][1], gap[1][0] = x0, gap[1][1] = x1;
        }
        if (gaps == 2 && gap[1][0] <= gap[0][1]) gap[0][1] = fmaxf(gap[0][1], gap[1][1]), gaps = 1;
    }
    const float rec_b = tag ? lx - 14.0f : lx - 8.0f + bar_w + 18.0f;
    const float rec_a = fmaxf(0.0f, rec_b - bar_w - 18.0f), rec_x = rec_a + 8.0f + icons_w;
    float from = -BLEED;
    if (bar) {
        if (rec_a > from) rail(wing, 0, from, rec_a, 456, &lr);
        from = rec_b;
    }
    for (int i = 0; i < gaps; i++) {
        if (gap[i][0] > from) rail(wing, 0, from, gap[i][0], 456, &lr);
        from = fmaxf(from, gap[i][1]);
    }
    if (from < FRAME_END) rail(wing, 0, from, FRAME_END, 456, &lr);
    if (tag) {
        const float base = 464.7f, x = fx_of(0, lx), y = fy_of(base);
        if (warning) glyphs(wing, fs, x, y, tag, scale_rgb(v.alert == 2 ? t->crit : t->warn, v.content * (v.blink ? 0.30f : 1.0f)), 0, 1);
        else {
            glyphs(wing, fs, x, y, tag, nc, new_from, new_to);
            if (old) glyphs(wing, fs, x, y, old, oc, old_from, old_to);
        }
    }
    if (!warning && wipe >= 1) snprintf(a->tag_shown, sizeof a->tag_shown, "%s", tag ? tag : "");
    /* this unit's state, not the flight controller's: not dimmed with its readings */
    if (d.debug) icon_sized(wing, 0, rec_x - 7.0f - bug_w / 2 - ICON_W / 2, 456, ICON_DEBUG, scale_rgb(AMBER, v.content), 12.0f);
    if (rec) {
        if (recording) again(&next, 500000);
        if (!recording || (now - a->rec_since) / 500000u % 2 == 0) {
            const float cx = fx_of(0, rec_x + 4.2f), cy = fy_of(456), rx = 4.2f * KX, ry = 4.2f * KY;
            const float hole = recording && d.rec_stream ? 1.0f - 1.9f / 4.2f : 0.0f; /* hollow: the stream as it comes */
            for (int j = (int)(cy - ry) - 1; j <= (int)(cy + ry) + 1; j++)
                for (int i = (int)(cx - rx) - 1; i <= (int)(cx + rx) + 1; i++) {
                    const float r = hypotf(((float)i + 0.5f - cx) / rx, ((float)j + 0.5f - cy) / ry);
                    float c = clamp01((1 - r) * rx + 0.5f);
                    if (hole > 0) c = fminf(c, clamp01((r - hole) * rx + 0.5f));
                    if (c > 0) pixel(wing, i, j, scale_rgb(RED, v.content), (unsigned)(255 * c));
                }
        }
        const float wx_ = rec_x + 14.4f, f = wiped(front, wx_, rec_word), x = fx_of(0, wx_), y = fy_of(460.0f);
        if (!recording) glyphs(wing, frow, x, y, said, scale_rgb(AMBER, v.content), 0, 1);
        else {
            if (f > 0) glyphs(wing, frow, x, y, said, scale_rgb(t->accent, v.content), 0, f);
            if (f < 1) glyphs(wing, frow, x, y, said, scale_rgb(t->text, v.content), f, 1);
        }
    }
    rail(wing, 0, -BLEED, FRAME_END, 596, &lr);

    spot_tracks(wing, h, &v, &d, a->present, 0, f_block);
    spot_rows(wing, h, &v, &d, a->present, 0);
    pick_names(h, wing, t, &d, 0);
    project_wing(h, px, 0);

    /* ---- the right panel: the links ---- */
    wing_ground(h, 1, t->ground, f_shade * idle_dim, 0);

    const float disarmed_end = EDGE + 46.0f + (float)advance(fs, "DISARMED") / KX;
    if (d.low_power != a->standby_prev) a->standby_prev = d.low_power, a->standby_change = a->ever ? now : 0;
    float standby = d.low_power == 1 ? 1.0f : 0.0f;
    const float sb_w = (float)advance(fs, "STANDBY") / KX, sb_lx = disarmed_end - sb_w;
    if (a->standby_change && now - a->standby_change < WIPE_US) {
        const float q = (float)(now - a->standby_change) / WIPE_US;
        const float f = d.low_power == 1 ? FRAME_END - span * q : -BLEED + span * q;
        standby = clamp01((sb_lx + sb_w - f) / sb_w);
        again(&next, ANIM_US);
    }
    const int cam_off = a->present && d.camera_off;
    const int hot = cam_off || (a->present && d.air_temp_c != AR8030_NO_TEMP && d.air_temp_c >= 90);
    if (!hot) a->heat_since = 0;
    else if (!a->heat_since) a->heat_since = now;
    if (hot) again(&next, 600000);

    if (hot) {
        /* fpvOS says CAM OFF SOON only of its own air unit's firmware, which alone cuts the camera when warned */
        const char *word = cam_off && (now - a->heat_since) / 1200000u % 2 == 1 ? "CAM OFF" : "VTX HOT";
        const float w = (float)advance(fs, word) / KX, x = fmaxf(EDGE, disarmed_end - w);
        const float end = 200.0f + (FRAME_END - 200.0f) * mark;
        rail(wing, 1, -BLEED, x - 8, 456, &rr);
        if (x + w + 10 < (mark > 0 ? end : FRAME_END)) rail(wing, 1, x + w + 10, mark > 0 ? end : FRAME_END, 456, &rr);
        wtext(wing, fs, 1, x, 464.7f, word, t->crit);
    } else if (mark > 0) {
        const float w = (float)advance(fs, "IDLE") / KX, x = disarmed_end - w, mid = x + w / 2;
        const float ga = mid + (x - 8 - mid) * mark, gb = mid + (x + w + 10 - mid) * mark;
        const float end = 200.0f + (FRAME_END - 200.0f) * mark;
        rail(wing, 1, -BLEED, ga, 456, &rr);
        if (gb < end) rail(wing, 1, gb, end, 456, &rr);
        wtext(wing, fs, 1, x, 464.7f, "IDLE", scale_rgb(t->quiet, mark));
    } else if (standby > 0) {
        const float ga = sb_lx + sb_w * (1 - standby) - 8 * standby, gb = sb_lx + sb_w + 10 * standby;
        rail(wing, 1, -BLEED, ga, 456, &rr);
        if (gb < FRAME_END) rail(wing, 1, gb, FRAME_END, 456, &rr);
        /* the word wipes in from its left end */
        glyphs(wing, fs, fx_of(1, sb_lx) - (float)advance(fs, "STANDBY"), fy_of(464.7f), "STANDBY", REST, 0, standby);
    } else rail(wing, 1, -BLEED, FRAME_END, 456, &rr);
    rail(wing, 1, -BLEED, FRAME_END, 596, &rr);

    spot_figures(wing, h, &v, &d, 1);
    /* fpvOS's warning, off the VIDEO track's own blocks */
    const int link_warn = !a->present ? 0 : fpvos_hud_link_warn(&d);
    spot_tracks(wing, h, &v, &d, a->present, 1, f_block);
    spot_rows(wing, h, &v, &d, a->present, 1);
    pick_names(h, wing, t, &d, 1);
    project_wing(h, px, 1);

    edge_glow(px, a, now, d.quiet_edge ? 0 : link_warn, &next);
    a->last_us = now;
    return next;
}

/* as fpvOS's: 0.34 of the width, from 6 % down, 92 % tall */
#define PANEL_W  652
#define PANEL_Y  65
#define PANEL_H  994
#define ROW_H    38
#define BLADE_W  600 /* about what a side panel of the HUD takes, for the unfold */
#define BLADE_Y  760
#define BLADE_H  280
#define HEAD_H   108 /* the side's name and its tabs */
#define FOOT_H   200 /* what the row does, and what OK would change */
#define ROWS_MAX ((PANEL_H - HEAD_H - FOOT_H) / ROW_H) /* more scroll */

/* ---- with no picture ---- */

#define LINE_W  960
#define LINE_H  64

/* one pixel of a drawn word over an opaque ground */
static uint32_t over(uint32_t ground, uint32_t p) {
    const unsigned a = p >> 24;
    uint32_t out = 0;
    for (int k = 0; k < 24; k += 8) out |= (((p >> k & 255u) * a + (ground >> k & 255u) * (255u - a) + 127u) / 255u) << k;
    return out;
}

/* a colour over `ground`, `a` in 255 */
static uint32_t tint(uint32_t ground, uint32_t rgb, unsigned a) { return a ? over(ground, a << 24 | rgb) : ground; }

/* a ring, or the part of it from `from` through `span` radians, counterclockwise as fpvOS's world has it */
static void lock_ring(surf_t s, float cx, float cy, float r_in, float r_out, float from, float span, uint32_t rgb, float a) {
    const float two = 6.2831853f;
    if (a <= 0.003f || span <= 0) return;
    for (int j = (int)(cy - r_out - 1); j <= (int)(cy + r_out + 1); j++)
        for (int i = (int)(cx - r_out - 1); i <= (int)(cx + r_out + 1); i++) {
            const float dx = (float)i + 0.5f - cx, dy = cy - ((float)j + 0.5f), d2 = dx * dx + dy * dy;
            if (d2 > (r_out + 1) * (r_out + 1) || (r_in > 1 && d2 < (r_in - 1) * (r_in - 1))) continue;
            const float c = feather(sqrtf(d2), r_in, r_out);
            if (c <= 0) continue;
            if (span < two - 0.001f) {
                float at = fmodf(atan2f(dy, dx) - from, two);
                if (at < 0) at += two;
                if (at > span) continue;
            }
            pixel(s, i, j, rgb, (unsigned)(255.0f * a * c + 0.5f));
        }
}

/* kestrel-gnd hud/hud_lock.cpp draw_signal_lock, at the size and place hud_lock.cpp draw_bind gives it */
void fpvos_hud_lock(fpvos_hud *h, uint32_t *px, int theme, float ph, float locked, const char *head, const char *sub) {
    const theme_t *t = &THEMES[theme >= 0 && theme < FPVOS_HUD_THEMES ? theme : 0];
    const surf_t s = { px, FPVOS_HUD_W, FPVOS_HUD_H, 0u };
    const float two = 6.2831853f, unit = FPVOS_HUD_H / 2.0f / ARENA_FH; /* pixels to a world unit */
    const float U = ARENA_FH * 0.34f, cx = FPVOS_HUD_W / 2.0f, cy = FPVOS_HUD_H / 2.0f + ARENA_FH * 0.50f * unit;
    const float glyph_r = 0.085f * U;
    const float lp = locked < 0 ? 0.0f : clamp01(locked / 0.9f), e = lp * lp * (3 - 2 * lp);
    const int landed = lp > 0.75f;

    for (int i = 0; i < 4; i++) { /* rings contracting onto the aircraft */
        const float p = fmodf(ph / 2.6f + (float)i / 4, 1.0f), out = 1 - (1 - p) * (1 - p) * (1 - p);
        const float r = 0.47f * U - out * (0.47f * U - glyph_r);
        lock_ring(s, cx, cy, r * unit, (r + 0.0035f) * unit, 0, two, t->data, fminf(1.0f, p * 5) * (1 - p) * 0.65f);
    }
    /* the sweep, slowing into the lock: its angle is the integral of the slowing rate */
    const float since = locked < 0 ? 0.0f : locked;
    const float turned = 2.3f * (ph - since) + 2.3f * (0.9f * (lp - 0.75f * (lp * lp * lp - lp * lp * lp * lp / 2)) +
                                                      0.25f * fmaxf(since - 0.9f, 0.0f));
    lock_ring(s, cx, cy, 0.37f * U * unit, (0.37f * U + 0.005f) * unit, turned, 0.55f + 0.5f * (1 - e), t->accent,
         0.9f * (1 - clamp01((lp - 0.75f) / 0.25f)));
    const float r = 0.163f * U; /* the ring that fills to the lock */
    lock_ring(s, cx, cy, r * unit, (r + 0.004f) * unit, 0, two, t->quiet, 0.28f);
    if (lp <= 0) lock_ring(s, cx, cy, r * unit, (r + 0.005f) * unit, ph * 1.6f, 1.15f, t->data, 0.9f);
    if (e > 0.001f) lock_ring(s, cx, cy, r * unit, (r + 0.005f) * unit, -two / 4, e * two, landed ? t->accent : t->data, 0.95f);

    /* four brackets hunting round it, then closing */
    const float far = 0.33f * U, near = 0.112f * U;
    const float hunt = (far + near) / 2 + (far - near) / 2 * cosf(ph * (two / 3.4f));
    const float d = hunt + (near - hunt) * e, arm = d * 0.30f, th = fmaxf(0.0060f * U, 0.0030f), half = th / 2;
    for (int i = 0; i < 4; i++) {
        const float qx = i & 1 ? 1.0f : -1.0f, qy = i & 2 ? 1.0f : -1.0f;
        const float x = qx * d, y = qy * d, ox = x + qx * half, oy = y + qy * half;
        const float x0 = fminf(ox, ox - qx * arm), x1 = fmaxf(ox, ox - qx * arm);
        const float y0 = fminf(oy, oy - qy * arm), y1 = fmaxf(oy, oy - qy * arm);
        const uint32_t c = landed ? t->accent : t->text;
        fill(s, cx + x0 * unit, cy - (oy + half) * unit, cx + x1 * unit, cy - (oy - half) * unit, c, 0.95f);
        fill(s, cx + (ox - half) * unit, cy - y1 * unit, cx + (ox + half) * unit, cy - y0 * unit, c, 0.95f);
    }
    icon_at(s, cx - glyph_r * unit, cy - glyph_r * unit, 2 * glyph_r * unit, ICON_DRONE, scale_rgb(0xffffff, 0.55f + 0.45f * e));
    const float fp = clamp01((lp - 0.75f) / 0.25f); /* the flash as it lands */
    if (lp > 0.75f && fp < 1) {
        const float fr = glyph_r + fp * 0.19f * U;
        lock_ring(s, cx, cy, fr * unit, (fr + 0.008f) * unit, 0, two, 0xffffff, (1 - fp) * 0.8f);
    }
    /* the two lines, their baselines a quarter up fpvOS's text quads */
    const float ty = cy + fmaxf(0.40f * U, 0.34f * 1.3f) * unit, sy = ty + fmaxf(0.075f * U, 0.105f * 1.3f) * unit;
    const font_t *fh = &h->font[F_SMALL], *fs = &h->font[F_NOTE];
    glyphs(s, fh, cx - (float)advance(fh, head) / 2, ty - 0.088f * 1.3f * 0.25f * unit, head, t->text, 0, 1);
    glyphs(s, fs, cx - (float)advance(fs, sub) / 2, sy - 0.050f * 1.3f * 0.25f * unit, sub, landed ? t->accent : t->text, 0, 1);
}

void fpvos_hud_backdrop(fpvos_hud *h, uint32_t *px, int theme, unsigned alpha, int side, const char *head, const char *tail) {
    if (!alpha) return;
    const theme_t *t = &THEMES[theme >= 0 && theme < FPVOS_HUD_THEMES ? theme : 0];
    static uint32_t line[LINE_W * LINE_H];
    const font_t *small = &h->font[F_MID];
    memset(line, 0, sizeof line);
    const surf_t ls = { line, LINE_W, LINE_H, 0u };
    const int said = text_width(small, head), all = said + text_width(small, tail), lx = (LINE_W - all) / 2;
    text(ls, small, lx, small->ascent + 2, head, t->text);
    text(ls, small, lx + said, small->ascent + 2, tail, t->accent);

    /* fpvOS's places (hud/hud_idle.cpp): the word's middle 46 % down, the line's baseline 86.7 %; with a blade open both
     * move 0.17 of the width aside, away from it */
    const int centre = FPVOS_HUD_W / 2 + (side == 0 ? FPVOS_HUD_W * 17 / 100 : side == 1 ? -FPVOS_HUD_W * 17 / 100 : 0);
    const int mark_x = centre - h->title_w / 2, mark_y = FPVOS_HUD_H * 46 / 100 - h->title_h / 2;
    const int line_x = centre - LINE_W / 2, line_y = FPVOS_HUD_H * 867 / 1000 - (small->ascent + 2);
    /* darkest at the top and bottom, the theme's ground just above the middle, dithered so that no bands show */
    static const uint8_t dither[2][2] = { { 0, 128 }, { 192, 64 } };
    for (int y = 0; y < FPVOS_HUD_H; y++) {
        const float off = fabsf((float)y - FPVOS_HUD_H * 0.45f) / (FPVOS_HUD_H * 0.55f);
        const float k = 0.3f + 0.7f * (1 - clamp01(off)) * (1 - clamp01(off));
        const unsigned level = (unsigned)(k * 256.0f);
        uint32_t two[2];
        for (int i = 0; i < 2; i++) {
            two[i] = 0;
            for (int c = 0; c < 24; c += 8) two[i] |= (((t->ground >> c & 255u) * level + dither[y & 1][i]) >> 8) << c;
        }
        for (int x = 0; x < FPVOS_HUD_W; x++) {
            uint32_t *p = &px[y * FPVOS_HUD_W + x];
            const unsigned a = *p >> 24;
            if (a == 255u) continue;
            uint32_t ground = two[x & 1];
            if (h->bg) {
                const uint8_t *c = h->bg + 8 + 3 * h->bg[BG_HEAD + y * FPVOS_HUD_W + x];
                ground = (uint32_t)c[0] << 16 | (uint32_t)c[1] << 8 | c[2];
            }
            /* the word over the shadow the whole of it casts, twice; then each half in its colour */
            const int wx = x - mark_x, wy = y - mark_y;
            if (h->title && wx >= 0 && wy >= 0 && wx < h->title_w + 13 && wy < h->title_h + 13) {
                const uint8_t *fpv = h->title, *os = fpv + h->title_w * h->title_h;
                static const struct { int off; uint32_t rgb; } shadow[2] = { { 13, 0x00000du }, { 6, 0x000008u } };
                for (int i = 0; i < 2; i++) {
                    const int sx = wx - shadow[i].off, sy = wy - shadow[i].off;
                    if (sx < 0 || sy < 0 || sx >= h->title_w || sy >= h->title_h) continue;
                    ground = tint(ground, shadow[i].rgb, fpv[sy * h->title_w + sx]);
                    ground = tint(ground, shadow[i].rgb, os[sy * h->title_w + sx]);
                }
                if (wx < h->title_w && wy < h->title_h) {
                    ground = tint(ground, t->text, fpv[wy * h->title_w + wx]);
                    ground = tint(ground, t->accent, os[wy * h->title_w + wx]);
                }
            }
            const int tx = x - line_x, ty = y - line_y;
            if (tx >= 0 && ty >= 0 && tx < LINE_W + 5 && ty < LINE_H + 5) {
                static const struct { int off; unsigned a; uint32_t rgb; } shadow[2] = { { 5, 89, 0x00000du }, { 3, 153, 0x000008u } };
                for (int i = 0; i < 2; i++) {
                    const int sx = tx - shadow[i].off, sy = ty - shadow[i].off;
                    if (sx >= 0 && sy >= 0 && sx < LINE_W && sy < LINE_H)
                        ground = tint(ground, shadow[i].rgb, (line[sy * LINE_W + sx] >> 24) * shadow[i].a / 255u);
                }
                if (tx < LINE_W && ty < LINE_H) ground = over(ground, line[ty * LINE_W + tx]);
            }
            if (!a) {
                *p = alpha << 24 | ground;
                continue;
            }
            /* straight alpha: what is there over the ground */
            const unsigned under = alpha * (255u - a) / 255u, sum = a + under;
            uint32_t out = sum << 24;
            for (int c = 0; c < 24; c += 8) out |= (((*p >> c & 255u) * a + (ground >> c & 255u) * under) / sum) << c;
            *p = out;
        }
    }
}

/* ---- the menu ---- */


static void rect(surf_t s, int x, int y, int w, int h, uint32_t rgb, unsigned a) { slant(s, x, y, w, h, 0, rgb, a); }

static void text_right(surf_t s, const font_t *f, int right, int base, const char *str, uint32_t rgb) {
    text(s, f, right - text_width(f, str), base, str, rgb);
}

/* how far a point is from the segment (ax, ay)-(bx, by) */
static float off_segment(float x, float y, float ax, float ay, float bx, float by) {
    const float dx = bx - ax, dy = by - ay, len = dx * dx + dy * dy;
    const float u = len > 0 ? clamp01(((x - ax) * dx + (y - ay) * dy) / len) : 0.0f;
    const float ex = x - ax - u * dx, ey = y - ay - u * dy;
    return sqrtf(ex * ex + ey * ey);
}

/* A dark film under what `px` holds, over the picture, and a word in the middle */
void fpvos_hud_dim(const fpvos_hud *h, uint32_t *px, int theme, unsigned alpha, const char *word) {
    const theme_t *t = &THEMES[theme >= 0 && theme < FPVOS_HUD_THEMES ? theme : 0];
    const font_t *f = &h->font[F_MID];
    if (word && *word) text((surf_t){ px, FPVOS_HUD_W, FPVOS_HUD_H, 0u }, f, (FPVOS_HUD_W - text_width(f, word)) / 2, FPVOS_HUD_H * 46 / 100, word, t->text);
    if (alpha > 255u) alpha = 255u;
    for (int i = 0; i < FPVOS_HUD_W * FPVOS_HUD_H; i++) {
        const uint32_t p = px[i];
        const unsigned a = p >> 24;
        if (!a) px[i] = alpha << 24;
        else if (a < 255u) {
            const unsigned all = a + (255u - a) * alpha / 255u; /* straight alpha: the colour keeps its share of it */
            px[i] = all << 24 | (p >> 16 & 255u) * a / all << 16 | (p >> 8 & 255u) * a / all << 8 | (p & 255u) * a / all;
        }
    }
}

/* an X of four strokes around a dot, white with a dark rim */
void fpvos_hud_crosshair(uint32_t *px) {
    const float cx = FPVOS_HUD_W / 2.0f, cy = FPVOS_HUD_H / 2.0f;
    const float in = 11.0f, out = 24.0f, half = 1.4f, dot = 2.4f, rim = 1.2f;
    for (int y = (int)(cy - out) - 4; y <= (int)(cy + out) + 4; y++)
        for (int x = (int)(cx - out) - 4; x <= (int)(cx + out) + 4; x++) {
            /* the four strokes are one, folded into a quarter */
            const float fx = fabsf((float)x + 0.5f - cx), fy = fabsf((float)y + 0.5f - cy);
            const float stroke_d = off_segment(fx, fy, in, in, out, out) - half;
            const float d = fminf(stroke_d, sqrtf(fx * fx + fy * fy) - dot);
            const float dark = clamp01(0.5f - (d - rim)), white = clamp01(0.5f - d);
            uint32_t *p = &px[y * FPVOS_HUD_W + x];
            if (dark > 0.0f) blend(p, 0x000000u, (unsigned)(150.0f * dark));
            if (white > 0.0f) blend(p, 0xffffffu, (unsigned)(235.0f * white));
        }
}

/* a filled triangle, 18 wide, pointing up or down */
static void arrow(surf_t s, int cx, int y, int up, uint32_t rgb) {
    for (int j = 0; j < 9; j++) {
        const int half = (up ? j : 8 - j) + 1;
        rect(s, cx - half, y + j, 2 * half, 1, rgb, 255);
    }
}

/* the outline of a box, 2 wide */
static void ring(surf_t s, int x, int y, int w, int h, uint32_t rgb) {
    rect(s, x, y, w, 2, rgb, 255), rect(s, x, y + h - 2, w, 2, rgb, 255);
    rect(s, x, y + 2, 2, h - 4, rgb, 255), rect(s, x + w - 2, y + 2, 2, h - 4, rgb, 255);
}

/* str broken at spaces into lines no wider than `wide`, at most `max` of them; returns the baseline after the last */
static int wrapped(surf_t s, const font_t *f, int x, int base, int wide, int max, const char *str, uint32_t rgb) {
    char line[128] = "";
    for (int lines = 0; *str && lines < max; ) {
        const size_t word = strcspn(str, " "), used = strlen(line);
        if (used + word + 2u < sizeof line) snprintf(line + used, sizeof line - used, "%s%.*s", used ? " " : "", (int)word, str);
        if (used && text_width(f, line) > wide) {
            line[used] = 0; /* without this word, which starts the next line */
        } else {
            str += word;
            while (*str == ' ') str++;
            if (*str) continue;
        }
        text(s, f, x, base, line, rgb);
        line[0] = 0;
        base += 34, lines++;
    }
    return base;
}

/* RADIO > Channel: fpvOS's channel band (hud/osd_channel.cpp), along the foot of the picture. This receiver measures no
 * energy on a channel, so every bar is drawn as fpvOS draws an unmeasured one, and AUTO, which needs that, is greyed. */
#define BAND_X 60
#define BAND_Y 680
#define BAND_W 1800
#define BAND_H 380

/* stripes at 45 degrees, `on` of every `step` pixels */
static void hatch(surf_t s, int x, int y, int w, int h, uint32_t rgb, unsigned a, int step, int on) {
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++)
            if ((i + j) % step < on) rect(s, x + i, y + j, 1, 1, rgb, a);
}

static void text_mid(surf_t s, const font_t *f, int mid, int base, const char *str, uint32_t rgb) {
    text(s, f, mid - text_width(f, str) / 2, base, str, rgb);
}

static void channel_band(const fpvos_hud *h, surf_t s, const fpvos_menu *m, const fpvos_menu_world *w,
                         const fpvos_menu_choices *ch, const theme_t *t) {
    const font_t *fs = &h->font[F_SMALL];
    const int n = ch->n, cur = m->choice;
    const int32_t z = m->want[FPVOS_SET_ZONE];
    const int cc = z >= 0 && z < fpvos_zone_count ? fpvos_zones[z].country : -1;
    const int lic = m->want[FPVOS_SET_LICENCE] == 1, bw = w->width_mhz > 0 ? w->width_mhz : 20;
    const char *cname = cc >= 0 ? fpvos_countries[cc].name : "";
    int mhz[FPVOS_MENU_CHOICES];
    fpvos_verdict vd[FPVOS_MENU_CHOICES];
    int rules = 0;
    for (int r = 0; r < n; r++) {
        mhz[r] = 0;
        for (int i = 0; i < w->channel_count; i++)
            if (w->channels[i] == ch->value[r]) mhz[r] = w->mhz[i];
        vd[r] = fpvos_judge(cc, mhz[r], bw, lic);
        rules |= vd[r].state != FPVOS_NO_RULES;
    }
    rect(s, BAND_X, BAND_Y, BAND_W, BAND_H, t->ground, 235u);
    rect(s, BAND_X, BAND_Y, BAND_W, 4, t->accent, 255);

    /* what the cursor is on, and where the link is */
    char b[200];
    const int link = ch->current;
    snprintf(b, sizeof b, "LINK %d MHz  FIXED%s%s", link >= 0 ? mhz[link] : 0, cc >= 0 ? "   " : "",
             cc >= 0 ? fpvos_countries[cc].code : "");
    text_right(s, fs, BAND_X + BAND_W - 32, BAND_Y + 44, b, t->quiet);
    const fpvos_verdict *v = &vd[cur];
    int x = BAND_X + 32;
    snprintf(b, sizeof b, "%d MHz", mhz[cur]);
    x += text(s, fs, x, BAND_Y + 44, b, t->text) + 28;
    x += text(s, fs, x, BAND_Y + 44, "NOT MEASURED", t->quiet) + 28;
    const uint32_t lc = !rules ? t->quiet : v->state == FPVOS_NOT_ALLOWED ? t->crit : v->state == FPVOS_INDOOR ? t->warn
                        : v->state == FPVOS_LICENCE ? t->data : t->text;
    if (!rules && cc < 0) snprintf(b, sizeof b, "time zone not set");
    else if (!rules) snprintf(b, sizeof b, "no rules known for %s", cname);
    else if (v->state == FPVOS_NOT_ALLOWED) snprintf(b, sizeof b, "not allowed in %s", cname);
    else if (v->state == FPVOS_LICENCE) snprintf(b, sizeof b, "needs an amateur licence in %s", cname);
    else if (v->state == FPVOS_INDOOR) snprintf(b, sizeof b, "indoor only in %s", cname);
    else if (v->amateur) snprintf(b, sizeof b, "allowed with your amateur licence");
    else if (v->cap_mw > 0) {
        char cap[16];
        if (v->cap_mw >= 1000 && v->cap_mw % 1000 == 0) snprintf(cap, sizeof cap, "%d W", v->cap_mw / 1000);
        else snprintf(cap, sizeof cap, "%d mW", v->cap_mw);
        if (w->air->power > v->cap_mw) snprintf(b, sizeof b, "allowed, %s max (TX Power is %d mW)", cap, (int)w->air->power);
        else snprintf(b, sizeof b, "allowed, %s max", cap);
    } else snprintf(b, sizeof b, "allowed");
    text(s, fs, x, BAND_Y + 44, b, lc);
    rect(s, BAND_X + 32, BAND_Y + 62, BAND_W - 64, 2, t->text, 215);

    /* slots: AUTO, a gap, the channels */
    const int x0 = BAND_X + 32, x1 = BAND_X + BAND_W - 32, ry = BAND_Y + 76, rh = 34, top = BAND_Y + 130, foot = BAND_Y + 290;
    const float sw = (float)(x1 - x0) / ((float)n + 2.4f);
    const int bwid = (int)(sw * 0.62f);
#define SLOT_MID(r) (x0 + (int)(sw * (2.9f + (float)(r))))

    /* the rule rail: runs of channels that share a verdict */
    if (!rules) {
        const int xa = SLOT_MID(0) - (int)(sw / 2), xb = SLOT_MID(n - 1) + (int)(sw / 2);
        ring(s, xa, ry, xb - xa, rh, t->quiet);
        if (cc < 0) snprintf(b, sizeof b, "TIME ZONE NOT SET  -  SYSTEM > TIMEZONE");
        else snprintf(b, sizeof b, "NO RULES KNOWN FOR %s", cname);
        text_mid(s, fs, (xa + xb) / 2, ry + 26, b, t->warn);
    } else {
        for (int r = 0; r < n;) {
            int e = r;
            while (e + 1 < n && vd[e + 1].state == vd[r].state && vd[e + 1].cap_mw == vd[r].cap_mw && vd[e + 1].amateur == vd[r].amateur) e++;
            const int xa = SLOT_MID(r) - (int)(sw / 2) + 2, xb = SLOT_MID(e) + (int)(sw / 2) - 2;
            const uint32_t col = vd[r].state == FPVOS_NOT_ALLOWED ? t->crit : vd[r].state == FPVOS_INDOOR ? t->warn
                                 : vd[r].state == FPVOS_LICENCE ? t->data : t->quiet;
            if (vd[r].state == FPVOS_ALLOWED) rect(s, xa, ry, xb - xa, 3, vd[r].amateur ? t->data : t->text, 115);
            else hatch(s, xa, ry, xb - xa, rh, col, 107u, 10, 4);
            fpvos_rule_label(&vd[r], b, sizeof b);
            const int tw = text_width(fs, b);
            rect(s, (xa + xb - tw) / 2 - 8, ry + 5, tw + 16, rh - 6, t->ground, 255);
            text_mid(s, fs, (xa + xb) / 2, ry + 28, b, vd[r].state != FPVOS_ALLOWED ? col : vd[r].amateur ? t->data : t->quiet);
            r = e + 1;
        }
    }

    /* AUTO, greyed; the bars, unknown */
    const int ax = x0 + (int)(sw / 2);
    hatch(s, ax - bwid / 2, top, bwid, foot - top, t->quiet, 25u, 11, 4);
    text_mid(s, fs, ax, foot + 34, "AUTO", t->quiet);
    for (int r = 0; r < n; r++) {
        const int mid = SLOT_MID(r);
        if (rules && vd[r].state == FPVOS_NOT_ALLOWED) hatch(s, mid - (int)(sw / 2), top, (int)sw, foot - top, t->crit, 41u, 10, 4);
        ring(s, mid - bwid / 2, foot - 36, bwid, 36, t->quiet);
        snprintf(b, sizeof b, "%d", mhz[r]);
        text_mid(s, fs, mid, foot + 34, b, r == cur ? t->text : t->quiet);
    }
    /* the link's marker, and the cursor */
    if (link >= 0) {
        const int mid = SLOT_MID(link), tw = text_width(fs, "LINK");
        rect(s, mid - bwid / 2 - 2, foot - 44, bwid + 4, 8, t->accent, 255);
        rect(s, mid - tw / 2 - 10, foot - 84, tw + 20, 32, t->accent, 255);
        text_mid(s, fs, mid, foot - 60, "LINK", t->ground);
    }
    const int cw = (int)(sw * 1.24f), cx = SLOT_MID(cur) - cw / 2;
    rect(s, cx, top - 9, cw, foot - top + 52, t->accent, 18);
    ring(s, cx, top - 9, cw, foot - top + 52, t->accent);
    snprintf(b, sizeof b, "%.1f GHz", (mhz[0] + mhz[n - 1]) / 2000.0);
    text_mid(s, fs, (SLOT_MID(0) + SLOT_MID(n - 1)) / 2, foot + 68, b, t->quiet);
#undef SLOT_MID
    /* where the cursor's rule comes from */
    if (v->note && v->note[0]) {
        char note[96];
        snprintf(note, sizeof note, "Source: %.80s", v->note);
        text_right(s, fs, BAND_X + BAND_W - 32, BAND_Y + BAND_H - 10, note, t->quiet);
    }
}

void fpvos_hud_menu(fpvos_hud *h, uint32_t *px, const fpvos_menu *m, const fpvos_menu_world *w, int theme) {
    if (m->stage == FPVOS_MENU_CLOSED) return;
    const theme_t *t = &THEMES[theme >= 0 && theme < FPVOS_HUD_THEMES ? theme : 0];
    const font_t *fs = &h->font[F_SMALL];
    surf_t s = { px, FPVOS_HUD_W, FPVOS_HUD_H, 0u };
    if (m->stage == FPVOS_MENU_PICK) return; /* the panels name themselves (pick_names) */
    int tabs[FPVOS_MENU_SIDE_TABS];
    const int n_tabs = fpvos_menu_tabs(m, w, m->side, tabs);
    int tab = tabs[0];
    for (int i = 0; i < n_tabs; i++)
        if (tabs[i] == m->tab[m->side]) tab = tabs[i];
    fpvos_menu_row rows[FPVOS_MENU_ROWS];
    const int n = fpvos_menu_rows(m, w, tab, rows);
    const int sel = m->row < 0 ? 0 : m->row >= n ? n - 1 : m->row;
    /* the row being edited opens to three: the choice before, the one shown, the one after */
    fpvos_menu_choices c = { .n = 0, .current = -1 };
    if (n && m->stage == FPVOS_MENU_EDIT) fpvos_menu_list(m, w, rows[sel].id, &c);
    const int editing = m->choice >= 0 && m->choice < c.n;
    const int fit = ROWS_MAX - (editing ? 2 : 0);
    const int shown = n < fit ? n : fit;
    const int first = n <= fit || sel < fit / 2 ? 0 : sel - fit / 2 > n - fit ? n - fit : sel - fit / 2;
    if (m->stage == FPVOS_MENU_EDIT && n && rows[sel].id == FPVOS_SET_CHANNEL && editing) { /* the panel gives way to the band */
        channel_band(h, s, m, w, &c, t);
        return;
    }
    const int x = m->side ? FPVOS_HUD_W - PANEL_W : 0, list = PANEL_Y + HEAD_H, right = x + PANEL_W - 24;

    /* fpvOS unfolds the panel into its settings: it grows from where the panel was, and the words come in the second half */
    const float u = h->anim.open[m->side ? 1 : 0], e = u * u * (3.0f - 2.0f * u);
    if (u <= 0.003f) return;
    const int bx = m->side ? FPVOS_HUD_W - BLADE_W : 0;
    const int gx = bx + (int)lroundf((float)(x - bx) * e), gy = BLADE_Y + (int)lroundf((float)(PANEL_Y - BLADE_Y) * e);
    const int gw = BLADE_W + (int)lroundf((float)(PANEL_W - BLADE_W) * e), gh = BLADE_H + (int)lroundf((float)(PANEL_H - BLADE_H) * e);
    rect(s, gx, gy, gw, gh, t->ground, (unsigned)(240.0f * fminf(1.0f, u * 1.6f)));
    rect(s, gx, gy, gw, 4, t->accent, (unsigned)(255.0f * u));
    if (u <= 0.5f) return;
    s.veil = 255u - (unsigned)(255.0f * fminf(1.0f, (u - 0.5f) * 2.0f));
    text(s, fs, x + 24, PANEL_Y + 38, m->side ? "AIR UNIT" : "GROUND UNIT", t->accent);
    for (int i = 0, at = x + 24; i < n_tabs; i++) {
        const char *name = fpvos_menu_tab_name(tabs[i]);
        const int wide = text(s, fs, at, PANEL_Y + 82, name, tabs[i] == tab ? t->text : t->quiet);
        if (tabs[i] == tab) rect(s, at, PANEL_Y + 92, wide, 4, t->data, 255);
        at += wide + 30;
    }
    int y = list;
    for (int i = 0; i < shown; i++) {
        const fpvos_menu_row *r = &rows[first + i];
        const int on = first + i == sel;
        if (r->heading) {
            text(s, fs, x + 24, y + 29, r->name, t->accent);
            rect(s, x + 24, y + ROW_H - 3, PANEL_W - 48, 2, t->quiet, 110);
            y += ROW_H;
            continue;
        }
        const int open = on && editing, tall = open ? 3 * ROW_H : ROW_H, base = y + (open ? ROW_H : 0) + 29;
        if (on) rect(s, x + 8, y, PANEL_W - 16, tall, t->data, 40), ring(s, x + 8, y, PANEL_W - 16, tall, t->accent);
        text(s, fs, x + 24, base, r->name, r->disabled ? t->quiet : t->text);
        if (open) {
            /* starred while it is not the one in force */
            char value[32];
            snprintf(value, sizeof value, "%s%s", c.label[m->choice], !fpvos_menu_live(r->id) && m->choice != c.current ? " *" : "");
            text_right(s, fs, right, base, value, t->accent);
            if (c.n > 1) {
                text_right(s, fs, right, base - ROW_H, c.label[(m->choice + c.n - 1) % c.n], t->quiet);
                text_right(s, fs, right, base + ROW_H, c.label[(m->choice + 1) % c.n], t->quiet);
            }
        } else {
            text_right(s, fs, right, base, r->value, r->disabled ? t->quiet : t->data);
        }
        y += tall;
    }
    if (first > 0) arrow(s, right - 9, PANEL_Y + 22, 1, t->quiet);
    if (first + shown < n) arrow(s, x + PANEL_W / 2, y + 4, 0, t->quiet);
    if (!n) return;

    const int foot = PANEL_Y + PANEL_H - FOOT_H;
    rect(s, x + 24, foot + 18, PANEL_W - 48, 2, t->quiet, 110);
    int base = foot + 56;
    if (rows[sel].help) base = wrapped(s, fs, x + 24, base, PANEL_W - 48, 3, rows[sel].help, t->quiet);
    if (rows[sel].reason) {
        wrapped(s, fs, x + 24, base, PANEL_W - 48, 2, rows[sel].reason, t->warn);
    } else if (editing && !fpvos_menu_live(rows[sel].id) && c.current >= 0 && m->choice != c.current) {
        char note[80];
        snprintf(note, sizeof note, "Pending: %s -> %s. OK applies it.", c.label[c.current], c.label[m->choice]);
        wrapped(s, fs, x + 24, base, PANEL_W - 48, 2, note, t->warn);
    }
}

/* ---- for the Stats screen (service/fpvos_stats_page.c) ---- */
fpvos_hud_theme_colours fpvos_hud_theme_colours_of(int theme) {
    const theme_t *t = &THEMES[theme >= 0 && theme < FPVOS_HUD_THEMES ? theme : 0];
    return (fpvos_hud_theme_colours){ t->text, t->data, t->accent, t->ground, t->quiet };
}

void fpvos_hud_box(uint32_t *px, int x0, int y0, int x1, int y1, uint32_t rgb, float a) {
    const unsigned al = (unsigned)(255.0f * clamp01(a) + 0.5f);
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > FPVOS_HUD_W) x1 = FPVOS_HUD_W;
    if (y1 > FPVOS_HUD_H) y1 = FPVOS_HUD_H;
    for (int y = y0; y < y1; y++)
        for (int x = x0; x < x1; x++) blend(&px[y * FPVOS_HUD_W + x], rgb, al);
}

static const font_t *sized(const fpvos_hud *h, int size) {
    static const struct { int px, font; } f[] = { { 17, F_NOTE }, { 18, F_ROW }, { 19, F_S19 }, { 20, F_S20 },
                                                  { 21, F_ARENA }, { 23, F_S23 }, { 25, F_UNIT }, { 36, F_S36 } };
    int best = 0;
    for (int i = 1; i < (int)(sizeof f / sizeof f[0]); i++)
        if (abs(f[i].px - size) < abs(f[best].px - size)) best = i;
    return &h->font[f[best].font];
}

float fpvos_hud_advance(const fpvos_hud *h, int size, const char *s) { return (float)text_width(sized(h, size), s); }

void fpvos_hud_label(const fpvos_hud *h, uint32_t *px, int size, float x, float base, int align, const char *s, uint32_t rgb, float a) {
    const font_t *f = sized(h, size);
    const surf_t surf = { px, FPVOS_HUD_W, FPVOS_HUD_H, (unsigned)(255.0f * (1.0f - clamp01(a)) + 0.5f) };
    if (align) x -= (float)text_width(f, s) * (align == 1 ? 0.5f : 1.0f);
    glyphs(surf, f, x, base, s, rgb, 0.0f, 1.0f);
}
