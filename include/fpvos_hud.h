/*
 * fpvos_hud.h — the flight HUD, drawn into an ARGB picture of its own.
 *
 * The side panels are fpvOS's, ported from kestrel-gnd
 * (github.com/gehee/kestrel-gnd, GPL-3.0). Font: Chakra Petch (service/hud_font/OFL.txt).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_HUD_INCLUDED
#define FPVOS_HUD_INCLUDED

#include <stdint.h>

#include "ar8030_osd.h"
#include "fpvos_layers.h"
#include "fpvos_menu.h"

#define FPVOS_HUD_W      1920
#define FPVOS_HUD_H      1080
#define FPVOS_HUD_THEMES 5

/* A negative value (AR8030_NO_TEMP for a temperature) is not known and shown as "--" or left out. */
typedef struct {
    int link_pct, kbps, latency_ms, fps;
    int link_kbps;              /* what the link carries now, 0: not known */
    int air_temp_c, air_mw;
    int air_auto; /* the power set is AUTO, with air_mw its cap */
    int goggles_temp_c, goggles_pct; /* the goggles: their processor chip, degrees C; their battery, percent charged */
    int channel, mhz, width_mhz;
    /* the flight controller's, where the air unit sends them on */
    int armed;                       /* 1: armed, 0: not */
    int pack_mv, cells, amps_ca;     /* amps in 0.01 A, shown with the voltage only */
    int sag_mv;                      /* how far a cell sits under its own 10 s average */
    int batt_alert;                  /* the flight controller's battery warning: 1 low, 2 critical, 0 none */
    int fc_stale;                    /* 1: nothing from the flight controller for 2 s: its readings are dimmed */
    int rc_lq;                       /* the radio control's link quality, percent */
    int have_alt, alt_m, speed_kmh, dist_m;
    char mode[5];
    int flight_s, rec_s;             /* since arming, since the recording began */
    int pic_h;                       /* the picture's lines */
    int low_power;                   /* 1: the air unit says it transmits at its standby level */
    int camera_off;                  /* 1: the air unit has switched its camera off for the heat */
    int menu_awake;                  /* 1: the menu is open: before the first link the panels show only then */
    int debug;                       /* 1: Debug is on */
    int rec_stream;                  /* 1: what records is the camera's stream, not the screen */
    char rec_why[16];                /* why a recording went off, for 5 s */
    uint8_t menu, menu_side;   /* FPVOS_HUD_MENU_*, and the side picked or unfolded */
    uint8_t menu_only;         /* the HUD is off: only the side names while picking */
    uint8_t style;             /* 0: the canopy; 1: ARENA; 2: ARENA FULL */
    int mcs;                   /* the MCS received, as labelled, -1..10; -99: none */
    int pic_w;                 /* the picture's columns */
    int range_blocks;                /* the link's range left, of twelve: fpvos_hud_range() */
    int frozen;                      /* 1: no picture for 400 ms on a link that was delivering them */
    /* what the menu has switched */
    int pack_volts;                  /* 1: the large voltage is the whole pack's */
    int quiet_alert, quiet_rec, quiet_edge; /* 1: no battery warning, no REC, no edge glow */
} fpvos_hud_data;

/* The menu as the panels move with it */
enum { FPVOS_HUD_MENU_SHUT, FPVOS_HUD_MENU_PICKING, FPVOS_HUD_MENU_UNFOLDED };

/* The video link's range left and its warning, as fpvOS has them (kestrel-gnd system/gnd/link_range.hpp, GPL-3.0):
 * what the link can still give up as the signal fades, in dB, of twelve blocks. The rate over the lowest one (the
 * radio's own switching points), 3 dB for each halving of the width down to 5 MHz, and what an air unit on AUTO can
 * still add to its power. `air_set` is the power as the air unit has it (AUTO is the level plus one), `live_dbm` its
 * power now, 0 if not known. -1: no rate, so no verdict. */
static inline int fpvos_hud_range(int mcs, int width_mhz, int air_set, int live_dbm) {
    static const struct { int mcs; float down_db; } rows[] = {
        { -1, -0.9f }, { 0, 2.6f }, { 3, 5.2f }, { 5, 8.3f }, { 6, 11.2f }, { 8, 14.2f }, { 10, 16.1f } };
    static const struct { int set, dbm; } caps[] = { /* the AUTO levels */
        { 26, 13 }, { 101, 19 }, { 151, 21 }, { 201, 22 }, { 317, 24 }, { 401, 25 }, { 501, 26 },
        { 1001, 29 }, { 2001, 32 }, { 4001, 35 } };
    float db = -1.0f, power = 0.0f, full = (14.2f - rows[0].down_db) + 9.0f;
    for (unsigned i = 0; i < sizeof rows / sizeof rows[0]; i++)
        if (mcs >= rows[i].mcs) db = rows[i].down_db - rows[0].down_db;
    if (db < 0.0f) return -1;
    db += width_mhz >= 40 ? 9.0f : width_mhz >= 20 ? 6.0f : width_mhz >= 10 ? 3.0f : 0.0f;
    for (unsigned i = 0; i < sizeof caps / sizeof caps[0]; i++) {
        if (air_set != caps[i].set) continue;
        if (live_dbm > 0 && caps[i].dbm > live_dbm) power = (float)(caps[i].dbm - live_dbm);
        if (caps[i].dbm > 22) full += (float)(caps[i].dbm - 22);
    }
    const float norm = (db + power) / full;
    return (int)((norm > 1.0f ? 1.0f : norm) * 12.0f + 0.5f);
}

/* The air unit's measured dBm as a whole number for the HUD. It wobbles about the level set (21.1 to 22.0 on a P1 at
 * 150 mW), so up to 1 dB over that level reads as the level; more than that is shown as it is. `set_mw` 0: not known */
static inline int fpvos_hud_live_dbm(int set_mw, float dbm) {
    static const int lv[][2] = { { 25, 13 },  { 100, 19 },  { 150, 21 },  { 200, 22 },  { 316, 24 },
                                 { 400, 25 }, { 500, 26 }, { 1000, 29 }, { 2000, 32 }, { 4000, 35 } };
    if (dbm <= 0.0f) return 0;
    for (unsigned i = 0; i < sizeof lv / sizeof lv[0]; i++)
        if (lv[i][0] == set_mw && dbm > (float)lv[i][1] && dbm <= (float)lv[i][1] + 1.0f) return lv[i][1];
    return (int)(dbm + 0.5f);
}

/* The power the air unit transmits now, mW, as fpvOS shows it (kestrel-gnd system/air/power.hpp): from its radio's
 * live dBm, in standby without one the 13 dBm level, else the level set. -1: not known. */
static inline int fpvos_hud_air_mw(int set_mw, int live_dbm, int standby) {
    static const int lv[][2] = { { 13, 25 },  { 19, 100 }, { 21, 150 },  { 22, 200 },  { 24, 316 },
                                 { 25, 400 }, { 26, 500 }, { 29, 1000 }, { 32, 2000 }, { 35, 4000 } };
    if (live_dbm <= 0 && standby) live_dbm = 13;
    if (live_dbm <= 0) return set_mw > 0 ? set_mw : -1;
    for (unsigned i = 0; i < sizeof lv / sizeof lv[0]; i++)
        if (lv[i][0] == live_dbm) return lv[i][1];
    double mw = 1.0; /* 10^((dBm + 1) / 10), without libm */
    for (int i = 0; i < live_dbm + 1 && i < 60; i++) mw *= 1.2589254117941673;
    return (int)(mw + 0.5);
}

/* fpvOS's SAG (ui/hud_battery.cpp): how far the cell sits under its own average, time constant 10 s. The average
 * starts again after 5 s without a reading, or with `at_us` 0. */
typedef struct {
    float    avg_mv;
    uint64_t at_us;
} fpvos_hud_sag;

static inline int fpvos_hud_sag_mv(fpvos_hud_sag *s, float cell_mv, uint64_t now_us) {
    if (s->at_us == 0u || now_us < s->at_us || now_us - s->at_us >= 5000000u) s->avg_mv = cell_mv;
    else {
        const float t = (float)(now_us - s->at_us) * 1e-7f; /* of the 10 s */
        s->avg_mv += t / (1.0f + t) * (cell_mv - s->avg_mv);
    }
    s->at_us = now_us;
    return s->avg_mv > cell_mv ? (int)(s->avg_mv - cell_mv) : 0;
}

/* 0 none, 1 amber (5 to 7 blocks), 2 red (4 or fewer, or the pictures have stopped) */
static inline int fpvos_hud_link_warn(const fpvos_hud_data *d) {
    if (d->frozen) return 2;
    return d->range_blocks < 0 ? 0 : d->range_blocks <= 4 ? 2 : d->range_blocks <= 7 ? 1 : 0;
}

/* fpvOS's FigureHold (kestrel-gnd ui/canopy_slots.cpp): a reading that changes all the time is shown for at least
 * this long. What changes the meaning of a figure (a new kind of reading, a warning) is shown at once. */
#define FPVOS_HUD_HOLD_US 250000u

typedef struct {
    fpvos_hud_data held;
    uint64_t at_us; /* 0: nothing held */
} fpvos_hud_hold;

/* Puts the held readings into `d`. Returns in how many microseconds the newer ones are due, 0: `d` had them already. */
static inline int fpvos_hud_hold_apply(fpvos_hud_hold *h, fpvos_hud_data *d, uint64_t now_us)
{
    const fpvos_hud_data *o = &h->held;
    const int same_kind = o->fc_stale == d->fc_stale && o->pack_volts == d->pack_volts && (o->pack_mv > 0) == (d->pack_mv > 0) &&
                          (o->cells > 0) == (d->cells > 0) && (o->speed_kmh >= 0) == (d->speed_kmh >= 0) &&
                          (o->dist_m >= 0) == (d->dist_m >= 0) && (o->rc_lq >= 0) == (d->rc_lq >= 0) &&
                          o->have_alt == d->have_alt && o->batt_alert == d->batt_alert &&
                          fpvos_hud_link_warn(o) == fpvos_hud_link_warn(d);
    if (!h->at_us || !same_kind || now_us < h->at_us || now_us - h->at_us >= FPVOS_HUD_HOLD_US) {
        h->held = *d;
        h->at_us = now_us ? now_us : 1u;
        return 0;
    }
    int differs = 0;
#define HELD(f) (differs |= d->f != o->f, d->f = o->f)
    HELD(pack_mv); HELD(cells); HELD(amps_ca); HELD(speed_kmh); HELD(alt_m); HELD(sag_mv); HELD(dist_m); HELD(rc_lq);
    HELD(range_blocks); HELD(kbps); HELD(link_kbps); HELD(latency_ms); HELD(fps); HELD(pic_h);
#undef HELD
    return differs ? (int)(h->at_us + FPVOS_HUD_HOLD_US - now_us) : 0;
}

/* nothing known yet */
static inline fpvos_hud_data fpvos_hud_none(void) {
    return (fpvos_hud_data){ .link_pct = -1, .kbps = -1, .latency_ms = -1, .fps = -1, .air_temp_c = AR8030_NO_TEMP,
                             .air_mw = -1, .goggles_temp_c = AR8030_NO_TEMP, .goggles_pct = -1, .armed = -1,
                             .speed_kmh = -1, .dist_m = -1, .flight_s = -1, .rec_s = -1, .rc_lq = -1,
                             .range_blocks = -1, .mcs = -99 };
}

typedef struct fpvos_hud fpvos_hud;

/* fpvOS's pairing figure: rings closing on the aircraft, under the word of the idle screen, with its two lines.
 * `ph`: seconds since the pairing began; `locked`: seconds since it landed, negative while it has not. */
void fpvos_hud_lock(fpvos_hud *h, uint32_t *px, int theme, float ph, float locked, const char *head, const char *sub);

/* The themes by name, in the order of the "Theme" setting; the menu shows the same ones */
#define FPVOS_HUD_THEME_NAMES { "KESTREL", "EMBER", "ICE", "MONO", "VIOLET" }

/* For the Stats screen (fpvos_stats.h): a solid or see-through box, text of a given pixel size, and a theme's colours */
typedef struct { uint32_t text, data, accent, ground, quiet; } fpvos_hud_theme_colours;
fpvos_hud_theme_colours fpvos_hud_theme_colours_of(int theme);
/* [x0, x1) x [y0, y1) of px, straight alpha over what is there */
void        fpvos_hud_box(uint32_t *px, int x0, int y0, int x1, int y1, uint32_t rgb, float a);
/* the width of `s` at `size` pixels: the nearest of 17..21, 23, 25 and 36 */
float       fpvos_hud_advance(const fpvos_hud *h, int size, const char *s);
/* align: 0 from x, 1 centred on it, 2 ending at it; `base` is the baseline */
void        fpvos_hud_label(const fpvos_hud *h, uint32_t *px, int size, float x, float base, int align, const char *s, uint32_t rgb, float a);
struct fpvos_stats_view;
/* The Stats screen over the whole of px. `v` is what the graphs show, `figures` the numbers, taken less often. */
void        fpvos_stats_page(fpvos_hud *h, uint32_t *px, int theme, const struct fpvos_stats_view *v,
                             const struct fpvos_stats_view *figures, int window_s);

fpvos_hud  *fpvos_hud_open(const char *font_dir);
void        fpvos_hud_close(fpvos_hud *h);
const char *fpvos_hud_theme_name(int theme);
/* how the flight controller's OSD is drawn: the menu's "Flight controller OSD" values; 0 is off. `fonts` draws the
 * letters and figures of the HD styles (NULL: Betaflight's). */
enum { FPVOS_OSD_OFF, FPVOS_OSD_HD, FPVOS_OSD_HD_SMALL, FPVOS_OSD_CLASSIC, FPVOS_OSD_FPVOS };
/* The flight controller's OSD with Betaflight's characters, its 53 x 20 cells over the whole panel, on top of what
 * `px` holds. With `h`, the HUD that was just drawn into `px`: a word of the OSD that would fall on one of its panels is
 * left out. NULL when the HUD is not on the screen. One thread only. */
void        fpvos_hud_osd(const fpvos_hud *h, const fpvos_hud *fonts, int style, uint32_t *px, const ar8030_osd_screen *o);
/* A dark film (alpha 0..255) over the picture and under what `px` holds, and a word in the middle: the video starts anew. */
void        fpvos_hud_dim(const fpvos_hud *h, uint32_t *px, int theme, unsigned alpha, const char *word);
/* An X around a dot at the middle of the picture, on top of what `px` holds; with or without the HUD. */
void        fpvos_hud_crosshair(uint32_t *px);
/* What the panels' spots show: the text of fpvOS's settings file (include/fpvos_layout.h), over the default. */
void        fpvos_hud_layout(fpvos_hud *h, const char *text);
/* px is FPVOS_HUD_W x FPVOS_HUD_H, straight alpha; it is cleared first. `now_us` drives the animations (any clock that
 * only goes forward). Returns in how many microseconds it wants drawing again with the same values, because something
 * moves or blinks; 0: only when a value changes. */
int         fpvos_hud_draw(fpvos_hud *h, uint32_t *px, const fpvos_hud_data *d, int theme, uint64_t now_us);
/* 1: fpvos_hud_draw() leaves the side panels out of px and does not clear it (the caller has): they are taken with
 * fpvos_hud_panels() and put under px by fpvos_compose(), where they can be moved without drawing them again.
 * 2: the same, and the panels are also drawn past the screen's edges, so that moving them in from one opens no gap. */
void        fpvos_hud_layered(fpvos_hud *h, int on);
/* Copies the panels of the last drawing into `to` (FPVOS_PAN_STRIDE wide, FPVOS_HUD_H rows), and says where they are. */
void        fpvos_hud_panels(const fpvos_hud *h, uint32_t *to, fpvos_panels *out);
/* Where the panels sit: `up` and `inset` in percent of the screen (the panels never go lower than at 0), `scale` their
 * size in tenths. Cheap while unchanged; a change works the projection out anew. */
void        fpvos_hud_place(fpvos_hud *h, int up, int inset, int scale);
/* The time at the top of the screen and a line of the receiver's own figures in the top left corner; either may be "". */
void        fpvos_hud_corner(fpvos_hud *h, uint32_t *px, int theme, const char *clock, const char *stats);
/* Puts the screen shown with no picture behind what is in px: the theme's ground, the wordmark and one line under it,
 * `head` in the text's colour and `tail` in the accent. alpha: 255 hides the picture, less lets it through (the fade into
 * the first one). side: -1 none, 0 or 1 the side whose menu panel is open, which the wordmark moves away from. */
void        fpvos_hud_backdrop(fpvos_hud *h, uint32_t *px, int theme, unsigned alpha, int side, const char *head, const char *tail);
/* The menu over what is in px; nothing while it is closed. Flat panels, as in fpvOS. */
void        fpvos_hud_menu(fpvos_hud *h, uint32_t *px, const fpvos_menu *m, const fpvos_menu_world *w, int theme);

#endif /* FPVOS_HUD_INCLUDED */
