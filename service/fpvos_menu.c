/*
 * fpvos_menu.c — see fpvos_menu.h.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fpvos_hud.h"
#include "fpvos_channels.h"
#include "fpvos_menu.h"

#include "fpvos_bind.h"
#include "fpvos_stats.h"
#include "fpvos_region.h"
#include "fpvos_rate.h"
#include "tg_fpvos_contract.h"

#define COUNT(a) ((int)(sizeof(a) / sizeof((a)[0])))

/* The air commands that carry a setting */
#define CMD_MODE        0x08u
#define CMD_POWER       0x22u
#define CMD_STANDBY     0x23u

typedef struct {
    int         id;
    const char *name, *key;
    uint8_t     cmd, len;  /* len: bytes of the value; 0: not sent this way */
    uint16_t    cam;       /* the camera setting an air unit must list */
} setting_t;

static const setting_t SETTINGS[] = {
    { FPVOS_SET_HUD, "HUD", "hud", 0, 0, 0 },
    { FPVOS_SET_OSD, "Flight controller OSD", "osd_style", 0, 0, 0 },
    { FPVOS_SET_THEME, "Theme", "theme", 0, 0, 0 },
    { FPVOS_SET_WIDTH, "Max Bandwidth", "width", 0, 0, 0 },
    { FPVOS_SET_MAX_MCS, "Max MCS", "max_mcs", 0, 0, 0 },
    { FPVOS_SET_PROFILE, "Link Profile", "link_profile", 0, 0, 0 },
    { FPVOS_SET_REC_ARM, "Record on Arm", "rec_on_arm", 0, 0, 0 },
    { FPVOS_SET_CROSSHAIR, "Center Crosshair", "crosshair", 0, 0, 0 },
    { FPVOS_SET_NO_SIGNAL, "No Signal", "no_signal", 0, 0, 0 },
    { FPVOS_SET_VOLTS, "Canopy Voltage", "volts", 0, 0, 0 },
    { FPVOS_SET_CLOCK, "Clock", "clock", 0, 0, 0 },
    { FPVOS_SET_HUD_UP, "HUD Height", "hud_height", 0, 0, 0 },
    { FPVOS_SET_HUD_INSET, "HUD Inset", "hud_inset", 0, 0, 0 },
    { FPVOS_SET_HUD_SCALE, "UI Scaling", "ui_scale", 0, 0, 0 },
    { FPVOS_SET_DEBUG, "Debug", "debug", 0, 0, 0 },
    { FPVOS_SET_ALERT_LINK, "Link", "alert_link", 0, 0, 0 },
    { FPVOS_SET_ALERT_AIR, "Battery", "alert_air", 0, 0, 0 },
    { FPVOS_SET_ALERT_GOGGLES, "Battery", "alert_goggles", 0, 0, 0 },
    { FPVOS_SET_ALERT_REC, "Recording", "alert_rec", 0, 0, 0 },
    { FPVOS_SET_ALERT_KEY, "Key Press", "alert_key", 0, 0, 0 },
    { FPVOS_SET_ALERT_PAIR, "Pairing Tones", "alert_pair", 0, 0, 0 },
    { FPVOS_SET_ALERT_START, "Startup Tone", "alert_start", 0, 0, 0 },
    { FPVOS_SET_SOURCE, "Source", "dvr_source", 0, 0, 0 },
    { FPVOS_SET_DYNAMIC, "Dynamic HUD", "dynamic_hud", 0, 0, 0 },
    { FPVOS_SET_PICTURE, "Picture Size", "picture_size", 0, 0, 0 },
    { FPVOS_SET_SYNC, "Refresh Sync", "refresh_sync", 0, 0, 0 },
    { FPVOS_SET_LICENCE, "Amateur Licence", "amateur_licence", 0, 0, 0 },
    { FPVOS_SET_ZONE, "Timezone", "time_zone", 0, 0, 0 },
    { FPVOS_SET_AREA, "Area", "", 0, 0, 0 },
    { FPVOS_SET_COUNTRY, "Country", "", 0, 0, 0 },
    { FPVOS_SET_MAX_KBPS, "Max Bitrate", "max_kbps", 0x40u, 4, 0 },
    { FPVOS_SET_STRIPS, "Strips", "strips", AR8030_CMD_STRIPS, 1, 0 },
    { FPVOS_SET_MAX_EXP, "Max Exposure", "max_exp", 0x43u, 4, 0 },
    { FPVOS_SET_ANTIFLICKER, "Anti-Flicker", "antiflicker", 0x45u, 1, 0 },
    { FPVOS_SET_ROTATE, "Rotate", "rotate", 0x06u, 4, AR8030_CAM_ROTATE },
    { FPVOS_SET_SCENE, "Scene", "scene", 0x01u, 4, AR8030_CAM_SCENE },
    { FPVOS_SET_EV, "EV", "ev", 0x02u, 4, AR8030_CAM_EV },
    { FPVOS_SET_WB, "White Balance", "wb", 0x05u, 4, AR8030_CAM_WB },
    { FPVOS_SET_SAT, "Saturation", "saturation", 0x03u, 4, AR8030_CAM_SAT },
    { FPVOS_SET_CONTRAST, "Contrast", "contrast", 0x27u, 4, AR8030_CAM_CONTRAST },
    { FPVOS_SET_SHARP, "Sharpness", "sharpness", 0x04u, 4, AR8030_CAM_SHARPNESS },
    { FPVOS_SET_DNR, "3D DNR", "dnr", 0x1bu, 4, AR8030_CAM_3DNR },
    { FPVOS_SET_FOCUS, "Focus Mode", "focus", 0x0eu, 2, AR8030_CAM_FOCUS },
    { FPVOS_SET_MODE, "Video Mode", "mode", CMD_MODE, 6, 0 },
    { FPVOS_SET_ASPECT, "Aspect Ratio", "", CMD_MODE, 6, 0 },
    { FPVOS_SET_PWR_MODE, "TX Power Mode", "", CMD_POWER, 2, 0 },
    { FPVOS_SET_PWR, "TX Power", "pwr", CMD_POWER, 2, 0 },
    { FPVOS_SET_STANDBY, "Auto Standby", "standby", CMD_STANDBY, 1, 0 },
    { FPVOS_SET_STRATEGY, "Video Strategy", "strategy", AR8030_CMD_STRATEGY, 1, 0 },
    { FPVOS_SET_CHANNEL, "Channel", "", 0, 0, 0 },
    { FPVOS_SET_CHANNEL_MODE, "Channel Mode", "", 0, 0, 0 },
    { FPVOS_SET_BIND, "Bind", "", 0, 0, 0 },
    { FPVOS_SET_SEARCH, "Find Air Unit", "", 0, 0, 0 },
    { FPVOS_SET_RECORD, "Record", "", 0, 0, 0 },
    { FPVOS_SET_STATS, "Stats", "", 0, 0, 0 },
};

static const char *const R_NO_LINK = "Connect an air unit.";
static const char *const R_NO_REPORT = "Waiting for the air unit's settings.";
static const char *const R_NOT_HERE = "Not on this air unit.";
static const char *const R_ARMED = "Disarm first."; /* it takes the video away, or the air unit */
static const char *const R_NO_TX = "Transmit is off in this build.";
static const char *const R_ONE_MODE = "This air unit has this mode only.";
static const char *const R_LATER = "Not available yet.";
static const char *const R_NO_AREA = "Choose an area first.";

static const setting_t *setting_of(int id) {
    for (int i = 0; i < COUNT(SETTINGS); i++)
        if (SETTINGS[i].id == id) return &SETTINGS[i];
    return NULL;
}

/* ---- video modes ---- */

typedef struct {
    int w, h, fps;
} mode_t_;

/* 120 pictures a second at 720 and 1080 lines is what stock calls 100 */
static int shown_fps(const mode_t_ *m) { return m->fps == 120 && (m->h == 720 || m->h == 1080) ? 100 : m->fps; }
static int shown_lines(const mode_t_ *m) { return m->h == 1044 ? 1080 : m->h; }
static int listed_fps(const mode_t_ *m) { return m->h == 1044 ? 120 : shown_fps(m); }
static int is_4x3(const mode_t_ *m) { return m->w * 3 == m->h * 4; }
static int32_t mode_value(const mode_t_ *m) { return (int32_t)((uint32_t)m->w << 19 | (uint32_t)m->h << 8 | (uint32_t)m->fps); }
static mode_t_ mode_of(int32_t v) {
    mode_t_ m = { (int)((uint32_t)v >> 19), (int)((uint32_t)v >> 8 & 0x7ffu), (int)(v & 0xff) };
    return m;
}

/* 1920x1044@120 is listed as 1080p120, apart from 1080p100 */
static void mode_label(const mode_t_ *m, char *out, size_t cap) {
    snprintf(out, cap, "%dp%d", shown_lines(m), listed_fps(m));
}

/* Every mode the air unit has: what it lists, else the ones all have plus what its flags add */
static int air_modes(const ar8030_air_report *a, mode_t_ *out, int cap) {
    int n = 0, wide = 0;
    for (const char *s = a->modes; *s && n < cap; ) {
        mode_t_ m;
        if (sscanf(s, "%dx%d@%d", &m.w, &m.h, &m.fps) == 3 && m.w > 0 && m.w < 4096 && m.h > 0 && m.h < 2048 && m.fps > 0 && m.fps < 256) {
            wide |= !is_4x3(&m);
            out[n++] = m;
        }
        const char *comma = strchr(s, ',');
        if (!comma) break;
        s = comma + 1;
    }
    if (wide) return n; /* a list of 4:3 ones only (4x3= alone) adds to the ones all have */
    static const mode_t_ all[] = { { 1280, 720, 60 }, { 1280, 720, 120 }, { 1920, 1080, 60 }, { 1920, 1080, 120 } };
    for (int i = 0; i < COUNT(all) && n < cap; i++) out[n++] = all[i];
    const struct { int has; mode_t_ m; } more[] = {
        { a->features & AR8030_FEAT_864P120, { 1536, 864, 120 } }, { a->flags & AR8030_AIR_864P144, { 1536, 864, 144 } },
        { a->flags & AR8030_AIR_1080P120, { 1856, 1044, 120 } }, { a->flags & AR8030_AIR_720P90, { 1280, 720, 90 } },
        { a->flags & AR8030_AIR_50FPS, { 1280, 720, 50 } }, { a->flags & AR8030_AIR_50FPS, { 1920, 1080, 50 } },
    };
    for (int i = 0; i < COUNT(more) && n < cap; i++)
        if (more[i].has) out[n++] = more[i].m;
    return n;
}

/* 1080 lines first, then fastest first within a size */
static int mode_order(const void *a, const void *b) {
    const mode_t_ *x = a, *y = b;
    if (shown_lines(x) != shown_lines(y)) return shown_lines(y) - shown_lines(x);
    return listed_fps(y) != listed_fps(x) ? listed_fps(y) - listed_fps(x) : y->w - x->w;
}

/* ---- transmit power ---- */

/* AUTO at a level is sent as the level plus one; 25 mW AUTO goes as 25 */
static int pwr_top(int mw) { return mw > 0 && mw % 5 == 1 ? mw - 1 : mw; }
static int pwr_auto(int mw) { return mw > 0 && mw % 5 == 1; }

static int power_offer(const ar8030_air_report *a, const int **out) {
    static const int lite[] = { 25, 100, 101 }, plus[] = { 25, 100, 200, 500, 501 };
    static const int lite_fine[] = { 25, 100, 26, 101 };
    static const int plus_fine[] = { 25, 100, 150, 200, 316, 500, 26, 101, 151, 201, 317, 501 };
    static const int plus_400[] = { 25, 100, 150, 200, 316, 400, 500, 26, 101, 151, 201, 317, 401, 501 };
    static const int p1_fine[] = { 25, 100, 150, 200, 26, 101, 151, 201 };
    static const int gt_pro[] = { 25, 100, 200, 500, 1000, 2000, 4000, 26, 101, 201, 501, 1001, 2001, 4001 };
    const int fine = a->features & AR8030_FEAT_PWR_LEVELS ? (a->flags & AR8030_AIR_PWR400 ? 2 : 1) : 0;
    const int prj = ar8030_air_prj(a);
#define OFFER(x) (*out = (x), COUNT(x))
    if (prj == AR8030_PRJ_P1 && fine) return OFFER(p1_fine);
    if (prj == AR8030_PRJ_GT_PRO && fine) return OFFER(gt_pro);
    if (prj == AR8030_PRJ_LITE_PLUS || prj == AR8030_PRJ_NEXUS_X5) return fine >= 2 ? OFFER(plus_400) : fine ? OFFER(plus_fine) : OFFER(plus);
    return fine ? OFFER(lite_fine) : OFFER(lite);
#undef OFFER
}

/* The levels of one mode, lowest first */
static int power_levels(const ar8030_air_report *a, int automatic, int *out) {
    const int *offer;
    const int n = power_offer(a, &offer);
    int k = 0;
    for (int i = 0; i < n; i++)
        if (pwr_auto(offer[i]) == automatic) out[k++] = pwr_top(offer[i]);
    return k;
}

/* The value for a mode at a level; where the mode has not that level, the next one up, else its highest. 0: no such mode. */
static int power_pick(const ar8030_air_report *a, int automatic, int top) {
    int t[16];
    const int n = power_levels(a, automatic, t);
    if (!n) return 0;
    int pick = t[n - 1];
    for (int i = n - 1; i >= 0; i--)
        if (t[i] >= top) pick = t[i];
    return automatic ? pick + 1 : pick;
}

/* The power as set: what was asked, where the report agrees (25 mW AUTO is reported as 25), else what is reported */
static int power_now(const fpvos_menu *m, const ar8030_air_report *a) {
    if (m->want[FPVOS_SET_PWR] == 26 && a->power == 25) return 26;
    return a->power;
}

/* ---- choices ---- */

static void add(fpvos_menu_choices *c, int32_t value, const char *label) {
    if (c->n >= FPVOS_MENU_CHOICES) return;
    c->value[c->n] = value;
    snprintf(c->label[c->n], sizeof c->label[0], "%s", label);
    c->n++;
}

static void add_table(fpvos_menu_choices *c, const int32_t *v, const char *const *l, int n) {
    for (int i = 0; i < n; i++) add(c, v ? v[i] : i, l[i]);
}

static void add_levels(fpvos_menu_choices *c) {
    char t[8];
    add(c, 0, "Auto");
    for (int i = 1; i <= 10; i++) {
        snprintf(t, sizeof t, "%d", i);
        add(c, i, t);
    }
}

/* The time zone chosen, -1: none */
static int zone_of(const fpvos_menu *m) {
    const int32_t z = m->want[FPVOS_SET_ZONE];
    return z >= 0 && z < fpvos_zone_count ? (int)z : -1;
}

/* The value in force, as far as known. The camera's settings are the air unit's: only its report says them. The others:
 * the report, else what was last asked. FPVOS_MENU_UNSET: not known. */
static int32_t value_now(const fpvos_menu *m, const fpvos_menu_world *w, int id) {
    const ar8030_air_report *a = w->air;
    const int rep = w->linked && a->have_settings;
    switch (id) {
    case FPVOS_SET_HUD: case FPVOS_SET_OSD: case FPVOS_SET_THEME: case FPVOS_SET_REC_ARM: case FPVOS_SET_CROSSHAIR:
    case FPVOS_SET_NO_SIGNAL: case FPVOS_SET_ALERT_GOGGLES: case FPVOS_SET_MAX_MCS: case FPVOS_SET_PROFILE:
    case FPVOS_SET_ALERT_KEY: case FPVOS_SET_ALERT_PAIR: case FPVOS_SET_ALERT_START:
    case FPVOS_SET_VOLTS: case FPVOS_SET_CLOCK: case FPVOS_SET_HUD_UP: case FPVOS_SET_HUD_INSET: case FPVOS_SET_HUD_SCALE:
    case FPVOS_SET_DEBUG: case FPVOS_SET_ALERT_LINK: return m->want[id];
    case FPVOS_SET_ALERT_AIR: case FPVOS_SET_ALERT_REC: return w->no_buzzer ? m->want[id] & 2 : m->want[id];
    case FPVOS_SET_WIDTH: return m->want[id] != FPVOS_MENU_UNSET ? m->want[id] : m->width_default;
    case FPVOS_SET_SOURCE: return m->want[id] != FPVOS_MENU_UNSET ? m->want[id] : m->source_default;
    case FPVOS_SET_PICTURE: case FPVOS_SET_LICENCE: case FPVOS_SET_SYNC: case FPVOS_SET_DYNAMIC: return m->want[id];
    case FPVOS_SET_ZONE: return zone_of(m);
    case FPVOS_SET_AREA: return zone_of(m) < 0 ? -1 : fpvos_zones[zone_of(m)].area;
    case FPVOS_SET_COUNTRY: return zone_of(m) < 0 ? -1 : fpvos_zones[zone_of(m)].country;
    case FPVOS_SET_STRIPS: return m->want[id] != FPVOS_MENU_UNSET ? m->want[id] : 1; /* off until chosen */
    case FPVOS_SET_ROTATE: return rep ? a->angle != 0 : FPVOS_MENU_UNSET;
    case FPVOS_SET_SCENE: return rep ? a->scene : FPVOS_MENU_UNSET;
    case FPVOS_SET_EV: return rep ? a->ev_x10 : FPVOS_MENU_UNSET;
    case FPVOS_SET_WB: return rep ? a->awb : FPVOS_MENU_UNSET;
    case FPVOS_SET_SAT: return rep ? a->saturation : FPVOS_MENU_UNSET;
    case FPVOS_SET_CONTRAST: return rep ? a->contrast : FPVOS_MENU_UNSET;
    case FPVOS_SET_SHARP: return rep ? a->sharpness : FPVOS_MENU_UNSET;
    case FPVOS_SET_FOCUS: return rep ? a->focus : FPVOS_MENU_UNSET;
    case FPVOS_SET_DNR: return !rep ? FPVOS_MENU_UNSET : a->dnr == 0 || (a->dnr >= 2 && a->dnr <= 4) ? a->dnr : 5;
    case FPVOS_SET_MODE: {
        const mode_t_ now = { a->width, a->height, a->fps };
        return w->linked && a->width ? mode_value(&now) : FPVOS_MENU_UNSET;
    }
    case FPVOS_SET_ASPECT: return w->linked && a->width ? a->width * 3 == a->height * 4 : FPVOS_MENU_UNSET;
    case FPVOS_SET_PWR_MODE: return a->power ? pwr_auto(power_now(m, a)) : FPVOS_MENU_UNSET;
    case FPVOS_SET_PWR: return a->power ? pwr_top(power_now(m, a)) : FPVOS_MENU_UNSET;
    case FPVOS_SET_STANDBY: return a->low_setting >= 0 ? a->low_setting : FPVOS_MENU_UNSET;
    case FPVOS_SET_STRATEGY: return rep ? a->strategy : FPVOS_MENU_UNSET;
    case FPVOS_SET_CHANNEL: return w->channel;
    case FPVOS_SET_CHANNEL_MODE: return w->channel_mode;
    default: /* the encoder's settings are not reported */
        return m->want[id];
    }
}

void fpvos_menu_list(const fpvos_menu *m, const fpvos_menu_world *w, int id, fpvos_menu_choices *c) {
    static const char *const off_on[] = { "OFF", "ON" };
    static const char *const hud_styles[] = { "OFF", "CANOPY", "ARENA", "ARENA FULL" };
    static const char *const osd_styles[] = { "OFF", "HD", "HD SMALL", "CLASSIC", "FPVOS" };
    static const char *const themes[] = FPVOS_HUD_THEME_NAMES;
    const ar8030_air_report *a = w->air;
    char t[24];
    c->n = 0;
    c->current = -1;
    switch (id) {
    case FPVOS_SET_ALERT_AIR: case FPVOS_SET_ALERT_REC: { /* bit 0: beep, bit 1: on the screen */
        static const char *const ways[] = { "OFF", "BEEP", "SCREEN", "BOTH" };
        if (w->no_buzzer) { add(c, 0, "OFF"); add(c, 2, "SCREEN"); }
        else add_table(c, NULL, ways, 4);
        break;
    }
    case FPVOS_SET_ALERT_LINK: add(c, 0, "OFF"); add(c, 1, "SCREEN"); break;
    case FPVOS_SET_VOLTS: add(c, 0, "PER CELL"); add(c, 1, "PACK"); break;
    case FPVOS_SET_CLOCK: {
        static const char *const l[] = { "OFF", "IDLE ONLY 12H", "IDLE ONLY 24H", "ON 12H", "ON 24H" };
        add_table(c, NULL, l, COUNT(l));
        break;
    }
    case FPVOS_SET_HUD_UP: case FPVOS_SET_HUD_INSET:
        for (int v = 0; v <= 20; v += 2) {
            snprintf(t, sizeof t, !v ? (id == FPVOS_SET_HUD_UP ? "0%%" : "OFF") : id == FPVOS_SET_HUD_UP ? "UP %d%%" : "%d%%", v);
            add(c, v, t);
        }
        break;
    case FPVOS_SET_SOURCE: add(c, 0, "FPV"); add(c, 1, "SCREEN"); break;
    case FPVOS_SET_SYNC: add(c, 0, "OFF"); add(c, 1, "LEAD"); add(c, 2, "LEAD TIGHT"); break;
    case FPVOS_SET_LICENCE: add(c, 0, "NO"); add(c, 1, "YES"); break;
    case FPVOS_SET_AREA:
        add(c, -1, "NOT SET");
        for (int i = 0; i < fpvos_area_count; i++) add(c, i, fpvos_areas[i]);
        break;
    case FPVOS_SET_COUNTRY:
    case FPVOS_SET_ZONE: {
        const int z = zone_of(m);
        if (z < 0) { add(c, -1, "NOT SET"); break; }
        int list[FPVOS_MENU_CHOICES];
        const int k = id == FPVOS_SET_ZONE ? fpvos_zones_in(fpvos_zones[z].area, fpvos_zones[z].country, list, FPVOS_MENU_CHOICES)
                                           : fpvos_countries_in(fpvos_zones[z].area, list, FPVOS_MENU_CHOICES);
        for (int i = 0; i < k; i++) add(c, list[i], id == FPVOS_SET_ZONE ? fpvos_zones[list[i]].city : fpvos_countries[list[i]].name);
        break;
    }
    case FPVOS_SET_DYNAMIC: add(c, 0, "OFF"); add(c, 1, "SMALL"); add(c, 2, "MEDIUM"); add(c, 3, "EXTREME"); break;
    case FPVOS_SET_PICTURE:
        for (int v = 60; v <= 100; v += 5) {
            snprintf(t, sizeof t, "%d%%", v);
            add(c, v, t);
        }
        break;
    case FPVOS_SET_HUD_SCALE:
        for (int v = 6; v <= 12; v++) {
            snprintf(t, sizeof t, "%d.%dx", v / 10, v % 10);
            add(c, v, t);
        }
        break;
    case FPVOS_SET_HUD: add_table(c, NULL, hud_styles, COUNT(hud_styles)); break;
    case FPVOS_SET_DEBUG:
    case FPVOS_SET_ALERT_GOGGLES: case FPVOS_SET_ALERT_KEY:
    case FPVOS_SET_ALERT_PAIR: case FPVOS_SET_ALERT_START:
    case FPVOS_SET_REC_ARM: case FPVOS_SET_CROSSHAIR: case FPVOS_SET_STANDBY: add_table(c, NULL, off_on, 2); break;
    case FPVOS_SET_OSD: add_table(c, NULL, osd_styles, COUNT(osd_styles)); break;
    case FPVOS_SET_NO_SIGNAL: add(c, 0, "IDLE SCREEN"); add(c, 1, "LAST PICTURE"); break;
    case FPVOS_SET_THEME: add_table(c, NULL, themes, COUNT(themes)); break;
    case FPVOS_SET_WIDTH: {
        static const int32_t v[] = { 5, 10, 20, 40 };
        static const char *const l[] = { "5 MHz", "10 MHz", "20 MHz", "40 MHz" };
        add_table(c, v, l, 4);
        break;
    }
    case FPVOS_SET_MAX_MCS: {
        static const int32_t v[] = { 0, 8, 6, 5, 3 };
        static const char *const l[] = { "Auto", "MCS 8", "MCS 6", "MCS 5", "MCS 3" };
        add_table(c, v, l, 5);
        break;
    }
    case FPVOS_SET_PROFILE: {
        static const int32_t v[] = { FPVOS_PROFILE_LOW, FPVOS_PROFILE_BALANCED, FPVOS_PROFILE_QUALITY };
        static const char *const l[] = { "LOW LATENCY", "BALANCED", "QUALITY" };
        add_table(c, v, l, 3);
        break;
    }
    case FPVOS_SET_MAX_KBPS: {
        static const int v[] = { 0, 6, 8, 10, 12, 15, 18, 20, 22, 25, 30, 35, 40 };
        for (int i = 0; i < COUNT(v); i++) {
            snprintf(t, sizeof t, "%d Mbps", v[i]);
            add(c, v[i] * 1000, v[i] ? t : "AUTO");
        }
        break;
    }
    case FPVOS_SET_STRIPS: {
        static const char *const l[] = { "OFF", "2", "3", "4" };
        const int most = a->strips < 4 ? a->strips : 4;
        for (int i = 0; i < most; i++) add(c, i + 1, w->strips_failed == i + 1 ? "FAILED, OFF" : l[i]);
        break;
    }
    case FPVOS_SET_MAX_EXP: {
        static const int32_t v[] = { 1000, 2000, 3000, 4000, 5000, 6000, 8000, 10000, 0 };
        static const char *const l[] = { "1 ms", "2 ms", "3 ms", "4 ms", "5 ms", "6 ms", "8 ms", "10 ms", "OFF" };
        add_table(c, v, l, COUNT(v));
        break;
    }
    case FPVOS_SET_ANTIFLICKER: add(c, 0, "OFF"); add(c, 50, "50 Hz"); add(c, 60, "60 Hz"); break;
    case FPVOS_SET_ROTATE: add(c, 0, "0"); add(c, 1, "180"); break;
    case FPVOS_SET_SCENE: add(c, 0, "Race"); add(c, 2, "Standard"); break;
    case FPVOS_SET_EV: {
        static const int32_t v[] = { -10, -7, -3, 0, 3, 7, 10 };
        static const char *const l[] = { "-1.0 EV", "-0.7 EV", "-0.3 EV", "0 EV", "+0.3 EV", "+0.7 EV", "+1.0 EV" };
        add_table(c, v, l, COUNT(v));
        break;
    }
    case FPVOS_SET_WB:
        add(c, 0, "Auto");
        if (a->camera & AR8030_CAM_WB_KELVIN)
            for (int k = 4000; k <= 7000; k += 100) {
                snprintf(t, sizeof t, "%dK", k);
                add(c, k, t);
            }
        if (a->camera & AR8030_CAM_WB_LOCK) add(c, -1, "Lock");
        break;
    case FPVOS_SET_SAT: case FPVOS_SET_CONTRAST: case FPVOS_SET_SHARP: add_levels(c); break;
    case FPVOS_SET_DNR: {
        static const int32_t v[] = { 0, 2, 3, 4, 5 };
        static const char *const l[] = { "Off", "Low", "Mid", "High", "Auto" };
        add_table(c, v, l, COUNT(v));
        break;
    }
    case FPVOS_SET_STRATEGY: /* fpvOS's names; 1 has none and is listed only while the air unit runs it */
        add(c, 0, "RACE");
        if (value_now(m, w, id) == 1) add(c, 1, "MODE 1");
        add(c, 2, "WING");
        break;
    case FPVOS_SET_FOCUS: add(c, 2, "OFF"); add(c, 0, "AUTO"); add(c, 1, "ON"); break;
    case FPVOS_SET_MODE: {
        mode_t_ all[FPVOS_MENU_CHOICES];
        const int n = air_modes(a, all, FPVOS_MENU_CHOICES);
        const int four_three = a->width && a->width * 3 == a->height * 4;
        const int32_t now = value_now(m, w, id);
        int listed = 0;
        qsort(all, (size_t)n, sizeof all[0], mode_order);
        for (int i = 0; i < n; i++) {
            if (is_4x3(&all[i]) != four_three) continue;
            mode_label(&all[i], t, sizeof t);
            add(c, mode_value(&all[i]), t);
            listed |= mode_value(&all[i]) == now;
        }
        if (!listed && now != FPVOS_MENU_UNSET) { /* the one it runs is always listed */
            const mode_t_ is = mode_of(now);
            mode_label(&is, t, sizeof t);
            add(c, now, t);
        }
        break;
    }
    case FPVOS_SET_ASPECT: add(c, 0, "16:9"); add(c, 1, "4:3"); break;
    case FPVOS_SET_PWR_MODE: {
        int lv[16];
        if (power_levels(a, 0, lv)) add(c, 0, "FIXED");
        if (power_levels(a, 1, lv)) add(c, 1, "AUTO");
        break;
    }
    case FPVOS_SET_PWR: {
        int lv[16];
        const int automatic = a->power && pwr_auto(power_now(m, a));
        const int n = power_levels(a, automatic, lv);
        for (int i = 0; i < n; i++) {
            /* stock calls its 2000 "2.5W" */
            if (lv[i] == 2000) snprintf(t, sizeof t, "2.5W");
            else if (lv[i] >= 1000) snprintf(t, sizeof t, "%dW", lv[i] / 1000);
            else snprintf(t, sizeof t, "%dmW", lv[i]);
            if (automatic) strcat(t, " max");
            add(c, lv[i], t);
        }
        break;
    }
    case FPVOS_SET_CHANNEL:
        for (int i = 0; i < w->channel_count; i++) {
            snprintf(t, sizeof t, "CH %d %u", fpvos_ch_number(w->channels[i]), w->mhz[i]);
            add(c, w->channels[i], t);
        }
        break;
    case FPVOS_SET_CHANNEL_MODE:
        add(c, FPVOS_CH_FIXED, "FIXED");
        add(c, FPVOS_CH_AUTO, "AUTO");
        add(c, FPVOS_CH_HOP, "AUTO HOP");
        break;
    default: break;
    }
    const int32_t now = value_now(m, w, id);
    for (int i = 0; i < c->n; i++)
        if (c->value[i] == now) c->current = i;
}

/* ---- rows ---- */

static fpvos_menu_row *row_new(fpvos_menu_row *out, int *n, const char *name) {
    static fpvos_menu_row spare;
    fpvos_menu_row *r = *n < FPVOS_MENU_ROWS ? &out[(*n)++] : &spare;
    memset(r, 0, sizeof *r);
    r->id = FPVOS_SET_NONE;
    snprintf(r->name, sizeof r->name, "%s", name);
    return r;
}

static void reading(fpvos_menu_row *out, int *n, const char *name, const char *value) {
    fpvos_menu_row *r = row_new(out, n, name);
    snprintf(r->value, sizeof r->value, "%s", value && *value ? value : "--");
}

/* A row with choices. why: it cannot be changed, and this is the reason. */
static fpvos_menu_row *control(const fpvos_menu *m, const fpvos_menu_world *w, fpvos_menu_row *out, int *n, int id, const char *why) {
    const setting_t *s = setting_of(id);
    fpvos_menu_row *r = row_new(out, n, s->name);
    fpvos_menu_choices c;
    r->id = id;
    fpvos_menu_list(m, w, id, &c);
    const int32_t now = value_now(m, w, id);
    if (c.current >= 0) snprintf(r->value, sizeof r->value, "%s", c.label[c.current]);
    else if (now != FPVOS_MENU_UNSET && id == FPVOS_SET_PWR) snprintf(r->value, sizeof r->value, "%dmW", (int)now);
    else snprintf(r->value, sizeof r->value, "--");
    if (!why && s->len) why = !w->linked ? R_NO_LINK : !w->can_send ? R_NO_TX : NULL;
    r->reason = why;
    r->disabled = why != NULL;
    r->editable = !why && c.n > 1;
    return r;
}

/* A row that cannot be used: greyed, with why */
static void greyed(fpvos_menu_row *out, int *n, const char *name, const char *why) {
    fpvos_menu_row *r = row_new(out, n, name);
    snprintf(r->value, sizeof r->value, "--");
    r->disabled = 1;
    r->reason = why;
}

/* rows fpvOS has and this receiver does not yet; a name starting with '#' is a heading */
static void later(fpvos_menu_row *out, int *n, const char *const *names, int count) {
    for (int i = 0; i < count; i++) {
        if (names[i][0] == '#') row_new(out, n, names[i] + 1)->heading = 1;
        else greyed(out, n, names[i], R_LATER);
    }
}
#define LATER(...)                                                      \
    do {                                                                \
        static const char *const names_[] = { __VA_ARGS__ };            \
        later(out, n, names_, COUNT(names_));                           \
    } while (0)

static const char *cam_reason(const fpvos_menu_world *w, uint16_t bit) {
    const ar8030_air_report *a = w->air;
    if (!w->linked) return R_NO_LINK;
    if (!a->have_info || !a->have_settings) return R_NO_REPORT;
    return (a->camera & bit) == bit ? NULL : R_NOT_HERE;
}

static void video_rows(const fpvos_menu *m, const fpvos_menu_world *w, fpvos_menu_row *out, int *n) {
    const ar8030_air_report *a = w->air;
    fpvos_menu_choices c;
    fpvos_menu_list(m, w, FPVOS_SET_MODE, &c);
    control(m, w, out, n, FPVOS_SET_MODE, !w->linked ? R_NO_LINK : !a->have_settings && !a->width ? R_NO_REPORT : c.n <= 1 ? R_ONE_MODE :
            w->armed ? R_ARMED : NULL);
    mode_t_ all[FPVOS_MENU_CHOICES];
    const int count = air_modes(a, all, FPVOS_MENU_CHOICES);
    int four_three = 0;
    for (int i = 0; i < count; i++) four_three |= is_4x3(&all[i]);
    control(m, w, out, n, FPVOS_SET_ASPECT, !w->linked ? R_NO_LINK : !a->have_settings && !a->width ? R_NO_REPORT : !four_three ? R_NOT_HERE : w->armed ? R_ARMED : NULL);
    if (w->linked && a->fov[0] && a->width) { /* "WxH@fps:percent" of the sensor's width each mode takes */
        char key[32];
        snprintf(key, sizeof key, "%ux%u@%u:", a->width, a->height, a->fps);
        const char *p = strstr(a->fov, key);
        int share = p ? atoi(p + strlen(key)) : 0;
        if (a->width * 3 == a->height * 4) share = (share * 4 + 2) / 3;
        char t[8] = "";
        if (share > 0) snprintf(t, sizeof t, "%d%%", share > 100 ? 100 : share);
        reading(out, n, "Field of View", t);
    } else {
        greyed(out, n, "Field of View", w->linked ? R_NOT_HERE : R_NO_LINK);
    }
    control(m, w, out, n, FPVOS_SET_MAX_KBPS, !w->linked ? R_NO_LINK : !a->have_info ? R_NO_REPORT : NULL);
    control(m, w, out, n, FPVOS_SET_STRIPS, !w->linked ? R_NO_LINK : a->strips > 1 ? NULL : R_NOT_HERE);
    control(m, w, out, n, FPVOS_SET_MAX_EXP, !w->linked ? R_NO_LINK : a->flags & AR8030_AIR_MAXEXP ? NULL : R_NOT_HERE);
    control(m, w, out, n, FPVOS_SET_ANTIFLICKER, !w->linked ? R_NO_LINK : a->flags & AR8030_AIR_ANTIFLICKER ? NULL : R_NOT_HERE);
    for (int id = FPVOS_SET_ROTATE; id <= FPVOS_SET_FOCUS; id++) control(m, w, out, n, id, cam_reason(w, setting_of(id)->cam));
}

static void radio_rows(const fpvos_menu *m, const fpvos_menu_world *w, fpvos_menu_row *out, int *n) {
    const ar8030_air_report *a = w->air;
    const char *power = !w->linked ? R_NO_LINK : a->power && a->have_info ? NULL : R_NO_REPORT;
    /* Bind stays in sight while linked, greyed, saying how to get at it */
    fpvos_menu_row *r = row_new(out, n, "Bind");
    r->id = FPVOS_SET_BIND;
    r->action = 1;
    snprintf(r->value, sizeof r->value, "%s", w->binding ? "OK: CANCEL" : "OK: BIND");
    static char left[48];
    snprintf(left, sizeof left, "Binding: %d seconds remaining.", w->bind_s);
    if (w->binding) r->reason = left;
    else if (w->bind_state == FPVOS_BIND_FAILED) r->reason = "No air unit found. Press OK to retry.";
    else if (w->bind_state == FPVOS_BIND_OK) r->reason = "Binding succeeded.";
    if (!w->can_send) { r->disabled = 1; r->action = 0; r->reason = R_NO_TX; }
    else if (w->linked) { r->disabled = 1; r->action = 0; if (!r->reason) r->reason = "Shut down the air unit first."; }
    else if (w->bind_armed && !w->binding) { r->disabled = 1; r->action = 0; r->reason = R_ARMED; }
    if (!w->linked) {
        /* listening only, so also with transmit off; pairing has a channel of its own */
        r = row_new(out, n, "Find Air Unit");
        r->id = FPVOS_SET_SEARCH;
        r->action = !w->binding && !w->searching;
        r->disabled = w->binding;
        if (w->searching) snprintf(r->value, sizeof r->value, "SEARCHING CH %d", w->searching);
        else snprintf(r->value, sizeof r->value, "OK: SEARCH");
    }
    control(m, w, out, n, FPVOS_SET_CHANNEL, !w->linked ? R_NO_LINK : !w->can_send ? R_NO_TX : w->armed ? R_ARMED : NULL);
    control(m, w, out, n, FPVOS_SET_CHANNEL_MODE, w->armed ? R_ARMED : NULL);
    control(m, w, out, n, FPVOS_SET_PWR_MODE, power);
    control(m, w, out, n, FPVOS_SET_PWR, power);
    control(m, w, out, n, FPVOS_SET_MAX_MCS, NULL);
    control(m, w, out, n, FPVOS_SET_WIDTH, w->armed ? R_ARMED : NULL);
    reading(out, n, "VRX Radio Firmware", "OPEN8030"); /* the only one there is here */
    control(m, w, out, n, FPVOS_SET_PROFILE, NULL);
    control(m, w, out, n, FPVOS_SET_STRATEGY, !w->linked ? R_NO_LINK : a->have_settings ? NULL : R_NO_REPORT);
    control(m, w, out, n, FPVOS_SET_STANDBY, !w->linked ? R_NO_LINK : a->low_setting >= 0 ? NULL : R_NO_REPORT);
}

/* The serial's prefix by model number, as stock shows it */
static const char *sn_prefix(int prj) {
    static const char *const names[] = { "Avatar_", "AvatarSE_", "AvatarMini_", "L_Sky_", "H_Sky_", "G_Sky_", "H_Sky_", "H_Sky_", "GR_Sky_" };
    return prj == 100 ? "P1_Sky_" : prj >= 0 && prj < COUNT(names) ? names[prj] : "AvatarX_";
}

#define CAPS_LINE 28 /* characters of capability names on one row */

/* What the air unit has on: the names, wrapped over as few rows as they take */
static void capability_rows(const ar8030_air_report *a, fpvos_menu_row *out, int *n) {
    static const struct {
        uint8_t  feature;
        uint32_t flag;
        const char *name;
    } caps[] = {
        { 0x01, 0, "Air Timing" },     { 0x08, 0, "Radio Clock" },   { 0x02, 0, "Intra Refresh" },
        { 0x04, 0, "Camera IMU" },     { 0x20, 0, "FC IMU" },        { 0x10, 0, "Bandwidth Cap" },
        { 0x40, 0, "864p120" },        { 0, AR8030_AIR_864P144, "864p144" },
        { 0, AR8030_AIR_1080P120, "1080p120" },                      { 0, AR8030_AIR_720P90, "720p90" },
        { 0, AR8030_AIR_50FPS, "50 fps" },                           { 0x80, 0, "TX Power Levels" },
        { 0, AR8030_AIR_PWR400, "TX Power 400mW" },                  { 0, AR8030_AIR_MAXEXP, "Exposure Cap" },
        { 0, AR8030_AIR_ANTIFLICKER, "Anti-Flicker" },
    };
    char line[CAPS_LINE + 1] = "";
    int rows = 0;
    for (int i = 0; i < COUNT(caps); i++) {
        if (!(a->features & caps[i].feature) && !(a->have_info && a->flags & caps[i].flag)) continue;
        const size_t used = strlen(line);
        if (used && used + 2u + strlen(caps[i].name) > CAPS_LINE) {
            reading(out, n, rows++ ? "" : "Capabilities", line);
            line[0] = 0;
        }
        const size_t at = strlen(line);
        snprintf(line + at, sizeof line - at, "%s%s", at ? ", " : "", caps[i].name);
    }
    if (*line || !rows) reading(out, n, rows ? "" : "Capabilities", line);
}

static void info_rows(const fpvos_menu_world *w, fpvos_menu_row *out, int *n) {
    const ar8030_air_report *a = w->air;
    const int info = w->linked && a->have_info;
    char t[48] = "";
    row_new(out, n, "AIR UNIT")->heading = 1;
    reading(out, n, "Model", w->linked ? a->model : "");
    if (w->linked && a->temp_c != AR8030_NO_TEMP) snprintf(t, sizeof t, "%d C", a->temp_c);
    reading(out, n, "Temperature", t);
    const int ver = w->linked && a->have_version && a->hw;
    char hw[24] = "", sn[32] = "", sw[32] = "";
    if (ver && a->have_rf_hw) snprintf(hw, sizeof hw, "%d.%d-%d.%d", a->hw >> 4, a->hw & 15, a->rf_hw >> 4, a->rf_hw & 15);
    const int prj = w->linked ? ar8030_air_prj(a) : 0;
    if (ver && prj > 0 && !(prj == 100 && !a->chipid)) snprintf(sn, sizeof sn, "%s%06X", sn_prefix(prj), (unsigned)(a->chipid & 0xffffffu));
    if (ver) snprintf(sw, sizeof sw, "%u.%u.%u", a->sw[0], a->sw[1], a->sw[2]);
    reading(out, n, "HW Version", hw);
    reading(out, n, "SN", sn);
    reading(out, n, "SW Version", sw);
    row_new(out, n, "FPVOS")->heading = 1;
    reading(out, n, "fpvOS", info ? a->os : "");
    reading(out, n, "kestrel-air", info ? a->version : "");
    char driver[40] = "";
    if (info && a->radio[0]) snprintf(driver, sizeof driver, "ar_libre %s", a->radio);
    reading(out, n, "Radio Driver", driver);
    reading(out, n, "Radio Firmware", info ? a->radio_fw : "");
    reading(out, n, "Kernel", info ? a->kernel : "");
    reading(out, n, "Camera", info ? a->sensor : "");
    if (w->linked) capability_rows(a, out, n);
    else reading(out, n, "Capabilities", "");
}

/* the goggles' tabs, and SERIAL */
static void other_rows(const fpvos_menu *m, const fpvos_menu_world *w, int tab, fpvos_menu_row *out, int *n) {
    switch (tab) {
    case FPVOS_TAB_HUD:
        control(m, w, out, n, FPVOS_SET_HUD, NULL);
        control(m, w, out, n, FPVOS_SET_OSD, NULL);
        control(m, w, out, n, FPVOS_SET_CROSSHAIR, NULL);
        control(m, w, out, n, FPVOS_SET_VOLTS, NULL);
        control(m, w, out, n, FPVOS_SET_CLOCK, NULL);
        control(m, w, out, n, FPVOS_SET_DYNAMIC, NULL);
        LATER("Trick Score", "Trick Library");
        break;
    case FPVOS_TAB_DISPLAY:
        control(m, w, out, n, FPVOS_SET_THEME, NULL);
        LATER("Background Video");
        control(m, w, out, n, FPVOS_SET_PICTURE, NULL);
        control(m, w, out, n, FPVOS_SET_HUD_SCALE, NULL);
        control(m, w, out, n, FPVOS_SET_HUD_UP, NULL);
        control(m, w, out, n, FPVOS_SET_HUD_INSET, NULL);
        control(m, w, out, n, FPVOS_SET_NO_SIGNAL, NULL);
        LATER("#ADVANCED", "Calibrate Screen", "Screen Mode");
        control(m, w, out, n, FPVOS_SET_SYNC, !w->linked ? R_NO_LINK : !w->air->have_info ? R_NO_REPORT :
                w->air->camlock > 0.0f ? NULL : R_NOT_HERE);
        LATER("Sync Margin", "Frame Mode");
        break;
    case FPVOS_TAB_DVR:
        control(m, w, out, n, FPVOS_SET_SOURCE, w->recording ? "Stop recording first." : w->armed ? R_ARMED : NULL);
        {
            fpvos_menu_row *r = row_new(out, n, "Record");
            r->id = FPVOS_SET_RECORD;
            r->action = 1;
            snprintf(r->value, sizeof r->value, "%s", w->recording ? "OK: STOP" : "OK: START");
        }
        control(m, w, out, n, FPVOS_SET_REC_ARM, NULL);
        LATER("Gallery");
        reading(out, n, "Folder", w->folder);
        {
            char room[24] = "";
            if (w->free_mb >= 1024) snprintf(room, sizeof room, "%d.%d GB", w->free_mb / 1024, w->free_mb % 1024 * 10 / 1024);
            else if (w->free_mb >= 0) snprintf(room, sizeof room, "%d MB", w->free_mb);
            reading(out, n, "Space Left", room);
        }
        LATER("USB Storage", "Format DVR", "When Signal Lost");
        break;
    case FPVOS_TAB_ALERTS: {
        const char *const quiet = w->no_buzzer ? "The goggles' buzzer cannot be reached." : NULL;
        row_new(out, n, "AIR UNIT")->heading = 1;
        control(m, w, out, n, FPVOS_SET_ALERT_AIR, NULL);
        row_new(out, n, "GOGGLES")->heading = 1;
        control(m, w, out, n, FPVOS_SET_ALERT_GOGGLES, quiet);
        LATER("Battery Type", "Battery Cells", "Voltage Offset");
        row_new(out, n, "OTHER")->heading = 1;
        control(m, w, out, n, FPVOS_SET_ALERT_LINK, NULL);
        control(m, w, out, n, FPVOS_SET_ALERT_REC, NULL);
        control(m, w, out, n, FPVOS_SET_ALERT_KEY, quiet);
        control(m, w, out, n, FPVOS_SET_ALERT_PAIR, quiet);
        control(m, w, out, n, FPVOS_SET_ALERT_START, quiet);
        break;
    }
    case FPVOS_TAB_SYSTEM:
        LATER("WiFi AP");
        control(m, w, out, n, FPVOS_SET_DEBUG, NULL);
        {
            fpvos_menu_row *r = row_new(out, n, "Stats"); /* fpvOS's latency and link graphs */
            r->id = FPVOS_SET_STATS;
            r->action = 1;
            snprintf(r->value, sizeof r->value, "OK: OPEN");
        }
        row_new(out, n, "WHERE YOU FLY")->heading = 1;
        control(m, w, out, n, FPVOS_SET_LICENCE, NULL);
        control(m, w, out, n, FPVOS_SET_AREA, NULL);
        control(m, w, out, n, FPVOS_SET_COUNTRY, zone_of(m) < 0 ? R_NO_AREA : NULL);
        if (zone_of(m) >= 0) { /* listed only where the country has more than one zone */
            const fpvos_zone *z = &fpvos_zones[zone_of(m)];
            int two[2];
            if (fpvos_zones_in(z->area, z->country, two, 2) > 1) control(m, w, out, n, FPVOS_SET_ZONE, NULL);
        }
        row_new(out, n, "INFO")->heading = 1;
        reading(out, n, "Build", __DATE__);
        reading(out, n, "Version", TG_FPVOS_VERSION);
        reading(out, n, "Decoder", "H.265 hardware");
        break;
    case FPVOS_TAB_SERIAL: {
        const ar8030_air_report *a = w->air;
        char frames[40] = "", data[40] = "";
        if (w->linked) {
            snprintf(frames, sizeof frames, "%u (%u/s)", (unsigned)a->serial_frames, (unsigned)a->serial_fps);
            snprintf(data, sizeof data, "%u KB (%u.%u KB/s)", (unsigned)(a->serial_bytes / 1024u), (unsigned)(a->serial_bps / 1024u),
                     (unsigned)(a->serial_bps % 1024u * 10u / 1024u));
        }
        row_new(out, n, "FLIGHT CONTROLLER")->heading = 1;
        reading(out, n, "Receiving", !w->linked ? "" : a->serial_live ? "MSP" : "NOTHING");
        reading(out, n, "Frames", frames);
        reading(out, n, "Data", data);
        break;
    }
    default: break;
    }
}

/* What each row does, shown at the foot of the panel */
static const char *help_of(const char *name) {
    static const struct {
        const char *name, *text;
    } help[] = {
        { "HUD", "The panels with the link, battery and flight figures, and their style." },
        { "Flight controller OSD", "How the flight controller's own text is drawn over the picture, if at all." },
        { "Center Crosshair", "A mark at the middle of the picture to aim by." },
        { "Theme", "The colours of the HUD and of these menus." },
        { "No Signal", "What shows when the picture stops: the idle screen, or the last picture held." },
        { "Battery", "When this battery is low or critical: beeps, a warning on the screen, or both." },
        { "Recording", "Beeps as a recording starts, stops or fails, REC on the screen, or both." },
        { "Link", "Amber screen edges for a weak link, red for a very weak one or a stopped picture." },
        { "Canopy Voltage", "The large voltage figure: per cell, or the whole pack." },
        { "Clock", "The time at the top of the screen, always or only without a picture." },
        { "UI Scaling", "Size of the HUD's panels." },
        { "HUD Height", "Moves the HUD's panels up the screen." },
        { "HUD Inset", "Brings the HUD's panels in from the edges, for optics that cut them off." },
        { "Source", "What REC captures: the FPV stream, or the screen." },
        { "Refresh Sync", "LEAD: the camera takes its pictures in time with this screen, so each waits less to be shown. TIGHT waits less still, with a few more late." },
        { "Picture Size", "Shrink the whole picture if your optics clip the edges." },
        { "Record", "Starts or stops a recording; the record button does the same." },
        { "Folder", "Where the video as received is written. DJI's recorder has its own place." },
        { "Space Left", "Room left there." },
        { "Debug", "Shows processor, memory and picture rate in the top left corner." },
        { "Amateur Licence", "Whether you hold an amateur radio licence. With it, your region's amateur band reads OK." },
        { "Area", "Where you fly, starting with the part of the world. Sets the clock and the channel rules." },
        { "Country", "The country you fly in: its rules for the radio's channels." },
        { "Timezone", "Which of the country's time zones the clock shows. The channel rules are the country's either way." },
        { "Key Press", "A click for each press in these menus." },
        { "Pairing Tones", "Beeps while pairing waits, a long one once paired, three if it fails." },
        { "Startup Tone", "A short tune when a session starts." },
        { "Record on Arm", "Starts a recording when you arm and stops it when you disarm." },
        { "Video Mode", "Picture height and rate from the camera. A higher rate shows movement sooner." },
        { "Aspect Ratio", "16:9 fills the screen. 4:3 uses more of the sensor, with bars at the sides." },
        { "Field of View", "How much of the sensor's width the current mode takes." },
        { "Max Bitrate", "The most the encoder may send. AUTO follows what the link carries." },
        { "Strips", "Sends each picture in parts, so that decoding starts before the whole of it is in." },
        { "Max Exposure", "The longest the shutter stays open. Shorter is sharper and darker." },
        { "Anti-Flicker", "Matches the shutter to mains lighting so that the picture does not pulse." },
        { "Rotate", "Turns the picture over, for a camera mounted upside down." },
        { "Scene", "The camera's colour and contrast preset." },
        { "EV", "Makes the whole picture darker or brighter." },
        { "White Balance", "Colour of the light. Lock keeps what Auto has found." },
        { "Saturation", "Strength of the colours." },
        { "Contrast", "Difference between dark and light." },
        { "Sharpness", "Edge enhancement. High values show noise." },
        { "3D DNR", "Noise reduction over several pictures. High values smear movement." },
        { "Focus Mode", "How the camera focuses." },
        { "Bind", "Pairs these goggles with an air unit. Put it in pairing mode first: hold its bind button until the LED turns red." },
        { "Find Air Unit", "Listens on each channel for the paired air unit." },
        { "Channel", "Moves the air unit and the goggles to another channel." },
        { "Channel Mode", "AUTO: a quiet channel when linking. AUTO HOP: the air unit chooses." },
        { "TX Power Mode", "FIXED stays at the level. The goggles do not steer AUTO yet." },
        { "Video Strategy", "RACE keeps delay low. WING gives video more of the link: sharper, less margin when weak." },
        { "Max MCS", "The fastest modulation to ask for. Lower holds further and carries less." },
        { "Link Profile", "LOW LATENCY steps down sooner. QUALITY holds high rates longer." },
        { "TX Power", "The air unit's transmit power. More power means more heat." },
        { "Max Bandwidth", "Widest radio channel to use. Wider carries more bitrate and reaches less far." },
        { "VRX Radio Firmware", "The radio program these goggles run." },
        { "Auto Standby", "The air unit sends at low power until you arm." },
    };
    for (int i = 0; i < COUNT(help); i++)
        if (!strcmp(help[i].name, name)) return help[i].text;
    return NULL;
}

int fpvos_menu_rows(const fpvos_menu *m, const fpvos_menu_world *w, int tab, fpvos_menu_row out[FPVOS_MENU_ROWS]) {
    int n = 0;
    switch (tab) {
    case FPVOS_TAB_VIDEO: video_rows(m, w, out, &n); break;
    case FPVOS_TAB_RADIO: radio_rows(m, w, out, &n); break;
    case FPVOS_TAB_INFO: info_rows(w, out, &n); break;
    default: other_rows(m, w, tab, out, &n); break;
    }
    for (int i = 0; i < n; i++)
        if (!out[i].heading) out[i].help = help_of(out[i].name);
    return n;
}

int fpvos_menu_tabs(const fpvos_menu *m, const fpvos_menu_world *w, int side, int out[FPVOS_MENU_SIDE_TABS]) {
    (void)m;
    (void)w;
    static const int goggles[] = { FPVOS_TAB_HUD, FPVOS_TAB_DISPLAY, FPVOS_TAB_DVR, FPVOS_TAB_ALERTS, FPVOS_TAB_SYSTEM };
    static const int air[] = { FPVOS_TAB_VIDEO, FPVOS_TAB_RADIO, FPVOS_TAB_SERIAL, FPVOS_TAB_INFO };
    const int n = side ? COUNT(air) : COUNT(goggles);
    for (int i = 0; i < n; i++) out[i] = side ? air[i] : goggles[i];
    return n;
}

const char *fpvos_menu_tab_name(int tab) {
    static const char *const names[] = { "HUD", "DISPLAY", "DVR", "ALERTS", "SYSTEM", "VIDEO", "RADIO", "SERIAL", "INFO" };
    return tab >= 0 && tab < COUNT(names) ? names[tab] : "";
}

/* ---- what to do ---- */

static void act(fpvos_menu *m, const fpvos_menu_act *a) {
    if (m->act_tail - m->act_head >= FPVOS_MENU_ACTS) return;
    m->act[m->act_tail++ % FPVOS_MENU_ACTS] = *a;
}

int fpvos_menu_take(fpvos_menu *m, fpvos_menu_act *out) {
    if (m->act_head == m->act_tail) return 0;
    *out = m->act[m->act_head++ % FPVOS_MENU_ACTS];
    return 1;
}

static void send_value(fpvos_menu *m, int id, int32_t value) {
    const setting_t *s = setting_of(id);
    fpvos_menu_act a;
    memset(&a, 0, sizeof a);
    a.type = FPVOS_ACT_SEND;
    a.cmd = s->cmd;
    a.len = s->len;
    if (id == FPVOS_SET_FOCUS) a.data[1] = (uint8_t)value; /* channel 0, then the value */
    else
        for (int i = 0; i < s->len && i < 4; i++) a.data[i] = (uint8_t)((uint32_t)value >> (8 * i));
    act(m, &a);
}

static void send_mode(fpvos_menu *m, int32_t value) {
    const mode_t_ v = mode_of(value);
    const fpvos_menu_act a = { FPVOS_ACT_SEND, CMD_MODE, 6, { 0, (uint8_t)v.w, (uint8_t)(v.w >> 8), (uint8_t)v.h, (uint8_t)(v.h >> 8), (uint8_t)v.fps }, 0 };
    m->want[FPVOS_SET_MODE] = value;
    act(m, &a);
    const fpvos_menu_act save = { .type = FPVOS_ACT_SAVE };
    act(m, &save);
}

/* The mode of the other shape: the same number of lines and rate, else the same lines, else that shape's largest */
static int32_t shape_mode(const fpvos_menu_world *w, int four_three) {
    mode_t_ all[FPVOS_MENU_CHOICES];
    const int n = air_modes(w->air, all, FPVOS_MENU_CHOICES);
    qsort(all, (size_t)n, sizeof all[0], mode_order);
    int32_t lines = 0, first = 0;
    for (int i = 0; i < n; i++) {
        if (is_4x3(&all[i]) != four_three) continue;
        if (!first) first = mode_value(&all[i]);
        if (all[i].h != w->air->height) continue;
        if (all[i].fps == w->air->fps) return mode_value(&all[i]);
        if (!lines) lines = mode_value(&all[i]);
    }
    return lines ? lines : first;
}

static void choose(fpvos_menu *m, const fpvos_menu_world *w, int id, int32_t value) {
    const fpvos_menu_act save = { .type = FPVOS_ACT_SAVE };
    if (setting_of(id)->cam) { /* the air unit keeps it; the row shows what it reports */
        send_value(m, id, value);
        return;
    }
    if (id == FPVOS_SET_AREA || id == FPVOS_SET_COUNTRY) {
        const int z = id == FPVOS_SET_AREA ? fpvos_pick_area(zone_of(m), value) : fpvos_pick_country(zone_of(m), value);
        value = z < 0 ? FPVOS_MENU_UNSET : z;
        id = FPVOS_SET_ZONE;
    }
    if (id < FPVOS_SET_KEPT) {
        m->want[id] = value;
        act(m, &save);
        if (setting_of(id)->len) send_value(m, id, value);
        return;
    }
    switch (id) {
    case FPVOS_SET_MODE: send_mode(m, value); break;
    case FPVOS_SET_ASPECT: {
        const int32_t v = shape_mode(w, value != 0);
        if (v) send_mode(m, v);
        break;
    }
    case FPVOS_SET_PWR_MODE:
    case FPVOS_SET_PWR: {
        const int now = power_now(m, w->air);
        const int mw = id == FPVOS_SET_PWR ? power_pick(w->air, pwr_auto(now), value) : power_pick(w->air, value != 0, pwr_top(now));
        if (!mw) break;
        m->want[FPVOS_SET_PWR] = mw;
        send_value(m, FPVOS_SET_PWR, mw == 26 ? 25 : mw);
        act(m, &save);
        break;
    }
    case FPVOS_SET_STANDBY:
        m->want[id] = value;
        send_value(m, id, value);
        act(m, &save);
        break;
    case FPVOS_SET_CHANNEL: {
        const fpvos_menu_act a = { .type = FPVOS_ACT_MOVE, .channel = value };
        if (value != w->channel || w->channel_mode != FPVOS_CH_FIXED) act(m, &a); /* this channel, and no more AUTO */
        break;
    }
    case FPVOS_SET_CHANNEL_MODE: {
        const fpvos_menu_act a = { .type = FPVOS_ACT_CH_MODE, .channel = value };
        if (value != w->channel_mode) act(m, &a);
        break;
    }
    default: break;
    }
}

/* ---- buttons ---- */

int fpvos_menu_live(int id) {
    return id == FPVOS_SET_HUD || id == FPVOS_SET_OSD || id == FPVOS_SET_THEME || id == FPVOS_SET_CROSSHAIR || id == FPVOS_SET_DYNAMIC ||
           (id >= FPVOS_SET_VOLTS && id <= FPVOS_SET_ALERT_LINK);
}

/* puts back the value a live row had before it was stepped */
static void undo(fpvos_menu *m, const fpvos_menu_world *w) {
    if (m->stage != FPVOS_MENU_EDIT) return;
    fpvos_menu_row rows[FPVOS_MENU_ROWS];
    const int n = fpvos_menu_rows(m, w, m->tab[m->side], rows);
    if (m->row >= 0 && m->row < n && fpvos_menu_live(rows[m->row].id)) m->want[rows[m->row].id] = m->before;
}

void fpvos_menu_close(fpvos_menu *m, const fpvos_menu_world *w) {
    undo(m, w);
    m->stats_open = 0;
    m->stage = FPVOS_MENU_CLOSED;
}

/* The nearest row from `from` in the direction `step` that is not a heading, with wrap; `from` itself first if step is 0 */
static int row_step(const fpvos_menu_row *rows, int n, int from, int step) {
    if (n <= 0) return 0;
    int at = from < 0 ? 0 : from >= n ? n - 1 : from;
    if (step) at = (at + step + n) % n;
    for (int i = 0; i < n && rows[at].heading; i++) at = (at + (step ? step : 1) + n) % n;
    return at;
}

/* The tab shown on this side: the one kept, or the side's first if it is gone */
static int shown_tab(fpvos_menu *m, const fpvos_menu_world *w, int *index, int tabs[FPVOS_MENU_SIDE_TABS], int *count) {
    *count = fpvos_menu_tabs(m, w, m->side, tabs);
    for (*index = 0; *index < *count; (*index)++)
        if (tabs[*index] == m->tab[m->side]) return tabs[*index];
    *index = 0;
    m->tab[m->side] = tabs[0];
    return tabs[0];
}

void fpvos_menu_key(fpvos_menu *m, const fpvos_menu_world *w, fpvos_btn key) {
    if (m->stats_open) { /* fpvOS's keys there: BACK or LEFT closes it, UP and DOWN change how long it looks back */
        if (key == FPVOS_KEY_BACK || key == FPVOS_KEY_LEFT) m->stats_open = 0;
        else if (key == FPVOS_KEY_UP && m->stats_window > 0) m->stats_window--;
        else if (key == FPVOS_KEY_DOWN && m->stats_window < FPVOS_STATS_WINDOWS - 1) m->stats_window++;
        return;
    }
    if (m->stage == FPVOS_MENU_CLOSED) {
        if (key == FPVOS_KEY_OK) m->stage = FPVOS_MENU_PICK;
        return;
    }
    if (m->stage == FPVOS_MENU_PICK) {
        if (key == FPVOS_KEY_LEFT) m->side = 0;
        else if (key == FPVOS_KEY_RIGHT) m->side = 1;
        else if (key == FPVOS_KEY_BACK) m->stage = FPVOS_MENU_CLOSED;
        else if (key == FPVOS_KEY_OK) {
            /* with nothing linked the air unit's side opens where Bind is */
            if (m->side && !w->linked && m->tab[1] == FPVOS_TAB_VIDEO) m->tab[1] = FPVOS_TAB_RADIO;
            int index, tabs[FPVOS_MENU_SIDE_TABS], count;
            fpvos_menu_row rows[FPVOS_MENU_ROWS];
            const int tab = shown_tab(m, w, &index, tabs, &count);
            const int n = fpvos_menu_rows(m, w, tab, rows);
            m->row = row_step(rows, n, 0, 0);
            m->stage = FPVOS_MENU_BROWSE;
        }
        return;
    }
    int index, tabs[FPVOS_MENU_SIDE_TABS], count;
    fpvos_menu_row rows[FPVOS_MENU_ROWS];
    int tab = shown_tab(m, w, &index, tabs, &count);
    int n = fpvos_menu_rows(m, w, tab, rows);
    m->row = row_step(rows, n, m->row, 0);
    const fpvos_menu_row *r = n ? &rows[m->row] : NULL;
    if (m->stage == FPVOS_MENU_EDIT) {
        fpvos_menu_choices c;
        if (!r || !r->editable) { /* what was edited is gone */
            m->stage = FPVOS_MENU_BROWSE;
            return;
        }
        fpvos_menu_list(m, w, r->id, &c);
        if (m->choice >= c.n) m->choice = 0;
        if (r->id == FPVOS_SET_CHANNEL && key != FPVOS_KEY_OK && key != FPVOS_KEY_BACK) {
            /* the channel band, as fpvOS: left and right walk and stop at the ends, down goes back to the link's.
             * Up, to the quietest, needs a measurement this receiver does not make. */
            if (key == FPVOS_KEY_LEFT && m->choice > 0) m->choice--;
            else if (key == FPVOS_KEY_RIGHT && m->choice + 1 < c.n) m->choice++;
            else if (key == FPVOS_KEY_DOWN && c.current >= 0) m->choice = c.current;
            return;
        }
        if (key == FPVOS_KEY_UP || key == FPVOS_KEY_DOWN) {
            m->choice = (m->choice + (key == FPVOS_KEY_UP ? c.n - 1 : 1)) % c.n;
            if (fpvos_menu_live(r->id)) m->want[r->id] = c.value[m->choice];
        } else if (key == FPVOS_KEY_BACK || key == FPVOS_KEY_LEFT) {
            undo(m, w);
            m->stage = FPVOS_MENU_BROWSE;
        } else if (key == FPVOS_KEY_OK) {
            choose(m, w, r->id, c.value[m->choice]);
            m->stage = FPVOS_MENU_BROWSE;
        }
        return;
    }
    switch (key) {
    case FPVOS_KEY_UP: m->row = row_step(rows, n, m->row, -1); break;
    case FPVOS_KEY_DOWN: m->row = row_step(rows, n, m->row, 1); break;
    case FPVOS_KEY_LEFT:
    case FPVOS_KEY_RIGHT:
        /* the tabs stop at the ends */
        if (key == FPVOS_KEY_LEFT ? index == 0 : index == count - 1) break;
        index += key == FPVOS_KEY_LEFT ? -1 : 1;
        m->tab[m->side] = tabs[index];
        n = fpvos_menu_rows(m, w, tabs[index], rows);
        m->row = row_step(rows, n, 0, 0);
        break;
    case FPVOS_KEY_BACK: m->stage = FPVOS_MENU_PICK; break;
    case FPVOS_KEY_OK:
        if (r && r->action && r->id == FPVOS_SET_BIND) {
            const fpvos_menu_act a = { .type = FPVOS_ACT_BIND };
            act(m, &a);
        } else if (r && r->action && r->id == FPVOS_SET_SEARCH) {
            const fpvos_menu_act a = { .type = FPVOS_ACT_SEARCH };
            act(m, &a);
        } else if (r && r->action && r->id == FPVOS_SET_STATS) {
            m->stats_open = 1;
        } else if (r && r->action && r->id == FPVOS_SET_RECORD) {
            const fpvos_menu_act a = { .type = FPVOS_ACT_RECORD };
            act(m, &a);
        } else if (r && r->editable) {
            fpvos_menu_choices c;
            fpvos_menu_list(m, w, r->id, &c);
            m->choice = c.current >= 0 ? c.current : 0;
            if (fpvos_menu_live(r->id)) m->before = m->want[r->id];
            m->stage = FPVOS_MENU_EDIT;
        }
        break;
    default: break;
    }
}

void fpvos_menu_tick(fpvos_menu *m, const fpvos_menu_world *w) {
    const ar8030_air_report *a = w->air;
    if (w->armed && !m->was_armed) fpvos_menu_close(m, w); /* at the moment of arming; it can be opened again */
    m->was_armed = w->armed;
    if (!w->linked) {
        m->resent = 0;
        return;
    }
    if (m->resent || !w->can_send || !a->have_info || !a->have_settings) return;
    m->resent = 1;
    for (int id = FPVOS_SET_MAX_KBPS; id < FPVOS_SET_KEPT; id++) {
        const int32_t want = m->want[id];
        if (want == FPVOS_MENU_UNSET) continue;
        if (setting_of(id)->cam) continue; /* reported: the air unit's own stands */
        if (id == FPVOS_SET_STRIPS && a->strips < 2) continue;
        if (id == FPVOS_SET_MAX_EXP && !(a->flags & AR8030_AIR_MAXEXP)) continue;
        if (id == FPVOS_SET_ANTIFLICKER && !(a->flags & AR8030_AIR_ANTIFLICKER)) continue;
        send_value(m, id, want);
    }
}

/* ---- what is kept ---- */

void fpvos_menu_init(fpvos_menu *m) {
    memset(m, 0, sizeof *m);
    m->stats_window = FPVOS_STATS_WINDOW_DEFAULT;
    for (int i = 0; i < FPVOS_SET_COUNT; i++) m->want[i] = FPVOS_MENU_UNSET;
    m->want[FPVOS_SET_HUD] = 1;
    m->want[FPVOS_SET_OSD] = FPVOS_OSD_FPVOS;
    m->want[FPVOS_SET_REC_ARM] = 0;
    m->want[FPVOS_SET_CROSSHAIR] = 0;
    m->want[FPVOS_SET_THEME] = 0;
    m->want[FPVOS_SET_NO_SIGNAL] = 0;
    m->want[FPVOS_SET_MAX_MCS] = 0;
    m->want[FPVOS_SET_PROFILE] = FPVOS_PROFILE_BALANCED;
    for (int id = FPVOS_SET_ALERT_AIR; id <= FPVOS_SET_ALERT_START; id++) m->want[id] = 1;
    m->want[FPVOS_SET_ALERT_KEY] = 0;
    m->want[FPVOS_SET_ALERT_AIR] = m->want[FPVOS_SET_ALERT_REC] = 3;
    for (int id = FPVOS_SET_VOLTS; id <= FPVOS_SET_DEBUG; id++) m->want[id] = 0;
    m->want[FPVOS_SET_HUD_SCALE] = 10;
    m->want[FPVOS_SET_DYNAMIC] = 0;
    m->want[FPVOS_SET_PICTURE] = 100;
    m->want[FPVOS_SET_SYNC] = 1;
    m->want[FPVOS_SET_LICENCE] = 0;
    m->want[FPVOS_SET_ALERT_LINK] = 1;
    m->side = 1;
    m->tab[1] = FPVOS_TAB_VIDEO;
    m->tab[0] = FPVOS_TAB_HUD;
}

int fpvos_menu_save(const fpvos_menu *m, char *out, size_t cap) {
    size_t used = 0;
    if (!cap) return -1;
    out[0] = 0;
    for (int id = 0; id < FPVOS_SET_COUNT; id++) {
        if (m->want[id] == FPVOS_MENU_UNSET || !*setting_of(id)->key || setting_of(id)->cam) continue;
        if (id == FPVOS_SET_ZONE && zone_of(m) < 0) continue;
        const int n = id == FPVOS_SET_ZONE /* by name: the tables' order may change */
            ? snprintf(out + used, cap - used, "%s=%s\n", setting_of(id)->key, fpvos_zones[zone_of(m)].name)
            : snprintf(out + used, cap - used, "%s=%d\n", setting_of(id)->key, (int)m->want[id]);
        if (n < 0 || (size_t)n >= cap - used) return -1;
        used += (size_t)n;
    }
    return (int)used;
}

void fpvos_menu_load(fpvos_menu *m, const char *text) {
    while (text && *text) {
        for (int id = 0; id < FPVOS_SET_COUNT; id++) {
            const char *key = setting_of(id)->key;
            const size_t n = strlen(key);
            if (!n || strncmp(text, key, n) || text[n] != '=') continue;
            if (id == FPVOS_SET_ZONE) {
                char name[48] = "";
                const size_t len = strcspn(text + n + 1, "\r\n");
                if (len < sizeof name) memcpy(name, text + n + 1, len);
                const int z = fpvos_zone_find(name);
                if (z >= 0) m->want[id] = z;
                continue;
            }
            char *end;
            const long v = strtol(text + n + 1, &end, 10);
            if (end != text + n + 1 && v > -100000 && v < INT32_MAX) m->want[id] = (int32_t)v;
        }
        text = strchr(text, '\n');
        if (text) text++;
    }
}
