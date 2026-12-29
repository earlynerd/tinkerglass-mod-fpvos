/*
 * channels.c — the channel list: what the menu and the FPVOS row in Select Aircraft open.
 *
 * As in fpvOS: AUTO, AUTO HOP, or one channel to stay on (fpvos_channels.h). What is picked is kept, and a session that runs takes the link
 * there by itself; else one starts. An air unit begins on 5839 MHz whatever is picked. `channels --last` starts a session without the list,
 * `channels --pair` pairs: a row of its own on the mod's page. `channels --power` and `channels --video` list the air unit's power and
 * its video modes, by what the last one that was linked can do.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "fpvos_air.h"
#include "fpvos_channels.h"
#include "fpvos_session.h"
#include "fpvos_video.h"
#include "preload/fpvos_paths.h"
#include "tg_contract.h"
#include "tg_fpvos_contract.h"
#include "tg_status.h"
#include "tg_ui.h"
#include "tgc.h"

#define STOP_WAIT_S 60
#define NOTE_WAIT_S 5
#define FPVOS_ROWS  20 /* in a list for the air unit, at most */
_Static_assert(FPVOS_ROWS >= FPVOS_VIDEOS && FPVOS_ROWS >= FPVOS_AIR_LEVELS, "they fit");

enum { DO_NOTHING = 0, DO_WATCH, DO_PAIR };

static char g_data[256], g_lock[320], g_leave[320], g_status[320], g_channel[320];

static int runs(void) { return fpvos_lock_held(g_lock); }

/* The air unit's picture is there */
static int linked(void) {
    static struct stat last;
    static tg_status s;
    return tg_status_load(g_status, &last, &s) >= 0 && tg_status_writer_alive(&s) && s.tone == TG_TONE_GREEN;
}

/* What Home says too, in one line. A failure stays there until the next session. */
static const char *status_text(int on) {
    static char text[2 * TG_STATUS_TEXT + 8];
    static struct stat last;
    static tg_status s;
    if (tg_status_load(g_status, &last, &s) < 0 || !tg_status_writer_alive(&s)) return on ? "Starting" : "Off";
    if (s.tone != TG_TONE_RED) return s.detail;
    snprintf(text, sizeof text, "%s  ·  %s", s.value, s.detail);
    return text;
}

/* Pick a channel, FPVOS_CH_AUTO or _HOP: DO_WATCH, and it in *ch. The status, the readings and "on air" are as in the Analog mod's list. */
static int list(tg_ui *ui, int *ch) {
    int sel = 0;
    for (;;) {
        const int on = runs(), there = on ? fpvos_ch_file(g_channel) : -1, up = on && linked(); /* where the link is */
        int pick[2 + FPVOS_NCH + 2] = { 0 }, n = 0;
        char label[FPVOS_NCH][24], now[24];
        tg_ui_item it[2 + FPVOS_NCH + 2];
        memset(it, 0, sizeof it);
        it[n++] = (tg_ui_item){ .label = "The air unit's channel", .kind = TG_ITEM_HEADER };
        pick[n] = FPVOS_CH_AUTO;
        it[n++] = (tg_ui_item){ .label = "AUTO   the quietest, chosen once", .kind = TG_ITEM_ACTION };
        pick[n] = FPVOS_CH_HOP;
        it[n++] = (tg_ui_item){ .label = "AUTO HOP   the air unit changes as it needs", .kind = TG_ITEM_ACTION };
        it[n++] = (tg_ui_item){ .label = "Stay on one", .kind = TG_ITEM_HEADER };
        for (int i = 0; i < FPVOS_NCH; i++) {
            snprintf(label[i], sizeof label[i], "%d MHz", FPVOS_CH[i].mhz);
            pick[n] = FPVOS_CH[i].index;
            it[n++] = (tg_ui_item){ .label = label[i], .kind = TG_ITEM_ACTION };
        }
        for (int i = 0; i < n; i++) {
            if (it[i].kind != TG_ITEM_ACTION) continue;
            if (pick[i] == *ch) it[i].tag = "chosen";
            if (up && pick[i] > 0 && pick[i] == there) it[i].tag = "on air";
            if (!sel && pick[i] == *ch) sel = i;
        }

        if (there > 0) snprintf(now, sizeof now, "%d MHz", fpvos_ch_mhz(there));
        else if (*ch > 0) snprintf(now, sizeof now, "%d MHz", fpvos_ch_mhz(*ch));
        else snprintf(now, sizeof now, "%s", *ch == FPVOS_CH_HOP ? "AUTO HOP" : "AUTO");
        const uint32_t dot = on ? TG_UI_DOT_GREEN : TG_UI_DOT_GREY;
        const tg_ui_tab tab = { .label = "Channels", .icon = TG_ICON_PICTURE, .dot = on ? TG_UI_DOT_GREEN : 0 };
        const tg_ui_line live[2] = { { .label = "Mode", .value = on ? "fpvOS" : "O4", .dot = dot },
                                     { .label = "Channel", .value = now, .dot = dot } };
        const tg_ui_screen s = { .tabs = &tab, .ntabs = 1, .focus = 1,
                                 .head = { .title = "fpvOS channels", .status = status_text(on) },
                                 .live = live, .nlive = 2, .items = it, .n = n, .sel = sel, .hint = "BACK  close" };
        (void)tg_ui_load_palette(ui);
        tg_ui_pane(ui, &s);
        tg_ui_present(ui);
        const int k = tg_ui_key(ui, 1000);
        if (k == TG_UI_BACK || k == TG_UI_EXIT) return DO_NOTHING;
        if (k == TG_UI_UP) sel = tg_ui_move(it, n, sel, -1);
        if (k == TG_UI_DOWN) sel = tg_ui_move(it, n, sel, 1);
        if (k != TG_UI_OK || it[sel].kind != TG_ITEM_ACTION) continue;
        *ch = pick[sel];
        return DO_WATCH;
    }
}

/* Line `n` of a file, from 1 on; "" if there is none */
static void read_line(const char *path, int n, char *out, int cap) {
    FILE *f = fopen(path, "re");
    int there = f != NULL;
    while (there && n-- > 0) there = fgets(out, cap, f) != NULL;
    if (!there) out[0] = 0;
    if (f) fclose(f);
}

/* The power that is set, as fpvos_setting_power() has it: the list's own file, else what an older version's setting says */
static int power_set(const char *file) {
    char line[128];
    const size_t n = sizeof TG_FPVOS_AIR_POWER_KEY;
    int power = TG_FPVOS_AIR_POWER_DEFAULT;
    read_line(file, 1, line, sizeof line);
    if (fpvos_air_level(atoi(line)) >= 0) return atoi(line);
    FILE *f = fopen(TG_PATH_CONFIG "/" TG_FPVOS_SETTINGS_FILE, "re");
    while (f && fgets(line, sizeof line, f))
        if (!strncmp(line, TG_FPVOS_AIR_POWER_KEY "=", n)) power = fpvos_air_parse(line + n, power);
    if (f) fclose(f);
    return power;
}

/* What a list for the air unit has: the labels, the row that is set, -1: none */
typedef struct {
    const char *title, *tab, *status;
    char        label[FPVOS_ROWS][24];
    int         n, is;
} choices;

/* Shows it for a second at most, or until a key. Returns the row that was chosen, -1: none, -2: it is to be closed */
static int choose(tg_ui *ui, const choices *c, const char *model, int *sel) {
    tg_ui_item it[FPVOS_ROWS + 1];
    int n = 0;
    memset(it, 0, sizeof it);
    it[n++] = (tg_ui_item){ .label = model[0] ? model : "Not linked yet: more may follow", .kind = TG_ITEM_HEADER };
    for (int i = 0; i < c->n; i++) it[n++] = (tg_ui_item){ .label = c->label[i], .kind = TG_ITEM_ACTION, .tag = i == c->is ? "set" : NULL };
    if (!*sel || *sel >= n) *sel = 1 + (c->is > 0 ? c->is : 0);
    const int on = runs();
    const uint32_t dot = on ? TG_UI_DOT_GREEN : TG_UI_DOT_GREY;
    const tg_ui_tab tab = { .label = c->tab, .icon = TG_ICON_PICTURE, .dot = on ? TG_UI_DOT_GREEN : 0 };
    const tg_ui_line live[1] = { { .label = "Mode", .value = on ? "fpvOS" : "O4", .dot = dot } };
    const tg_ui_screen s = { .tabs = &tab, .ntabs = 1, .focus = 1, .head = { .title = c->title, .status = c->status },
                             .live = live, .nlive = 1, .items = it, .n = n, .sel = *sel, .hint = "BACK  close" };
    (void)tg_ui_load_palette(ui);
    tg_ui_pane(ui, &s);
    tg_ui_present(ui);
    const int key = tg_ui_key(ui, 1000);
    if (key == TG_UI_BACK || key == TG_UI_EXIT) return -2;
    if (key == TG_UI_UP) *sel = tg_ui_move(it, n, *sel, -1);
    if (key == TG_UI_DOWN) *sel = tg_ui_move(it, n, *sel, 1);
    return key == TG_UI_OK && *sel >= 1 ? *sel - 1 : -1;
}

/* The air unit's power: a running session reads it every second */
static int power(tg_ui *ui, const char *run) {
    char vtx[320], file[320], line[128], model[80];
    int fine, pwr400, sel = 0;
    snprintf(vtx, sizeof vtx, "%s/" TG_FPVOS_VTX_FILE, run);
    snprintf(file, sizeof file, "%s/" TG_FPVOS_POWER_FILE, g_data);
    for (;;) {
        fpvos_air_choice k[FPVOS_AIR_LEVELS];
        choices c = { .title = "Air unit power", .tab = "Power", .status = "When armed, as much as the link needs. Mind what is allowed" };
        read_line(vtx, 1, line, sizeof line);
        fpvos_air_noted(line, &fine, &pwr400, model, sizeof model);
        c.n = fpvos_air_offer(model, fine, pwr400, k);
        c.is = fpvos_air_chosen(k, c.n, power_set(file));
        for (int i = 0; i < c.n; i++)
            snprintf(c.label[i], sizeof c.label[i], "%s%d %s", i ? "Up to " : "", k[i].mw < 1000 ? k[i].mw : k[i].mw / 1000, k[i].mw < 1000 ? "mW" : "W");
        const int got = choose(ui, &c, model, &sel);
        if (got == -2) return 0;
        if (got < 0) continue;
        snprintf(line, sizeof line, "%d\n", k[got].power);
        if (tgc_write_str(file, line) != 0) return 1;
    }
}

/* Its video mode, of those it has. A running session changes to it, but not while armed */
static int video(tg_ui *ui, const char *run) {
    char vtx[320], file[320], line[128], model[80];
    int fine, pwr400, sel = 0, row[FPVOS_ROWS];
    snprintf(vtx, sizeof vtx, "%s/" TG_FPVOS_VTX_FILE, run);
    snprintf(file, sizeof file, "%s/" TG_FPVOS_VIDEO_FILE, g_data);
    for (;;) {
        choices c = { .title = "Video mode", .tab = "Video", .status = "The picture is gone for some seconds. Not while armed", .is = -1 };
        read_line(vtx, 1, line, sizeof line);
        fpvos_air_noted(line, &fine, &pwr400, model, sizeof model);
        read_line(vtx, 2, line, sizeof line);
        uint32_t has = (uint32_t)strtoul(line, NULL, 16);
        read_line(file, 1, line, sizeof line);
        const int set = fpvos_video_parse(line, strcspn(line, "\r\n")), is = set < 0 ? FPVOS_VIDEO_DEFAULT : set;
        if (!model[0]) has = 1u << is | 1u << FPVOS_VIDEO_DEFAULT | 1u << FPVOS_VIDEO_720; /* what it has is not known yet */
        for (int i = 0; i < FPVOS_VIDEOS; i++) {
            if (!(has >> i & 1u)) continue;
            if (i == is) c.is = c.n;
            row[c.n] = i;
            snprintf(c.label[c.n++], sizeof c.label[0], "%s", k_fpvos_video[i].label);
        }
        const int got = choose(ui, &c, model, &sel);
        if (got == -2) return 0;
        if (got < 0) continue;
        const ar8030_picture_mode *m = &k_fpvos_video[row[got]].ask;
        snprintf(line, sizeof line, "%ux%u@%u\n", m->width, m->height, m->fps);
        if (tgc_write_str(file, line) != 0) return 1;
    }
}

/* Pairing is answering the air unit: without transmit, only say so. The row is in mod.json, the same for all goggles. */
static void refuse_pairing(tg_ui *ui) {
    (void)tg_ui_load_palette(ui);
    tg_ui_message(ui, "Pairing is not available", "fpvOS does not transmit on these goggles yet");
    tg_ui_present(ui);
    for (int i = 0; i < NOTE_WAIT_S * 10; i++) {
        const int k = tg_ui_key(ui, 100);
        if (k == TG_UI_BACK || k == TG_UI_EXIT) return;
    }
}

/* End the running session: 0 once it has given the radio back. */
static int stop_session(tg_ui *ui) {
    if (!runs()) return 0;
    if (tgc_write_str(g_leave, "1\n") != 0) return -1;
    if (ui) {
        tg_ui_message(ui, "Stopping fpvOS", "The radio goes back to O4");
        tg_ui_present(ui);
    }
    for (int i = 0; i < STOP_WAIT_S * 10; i++) {
        if (!runs()) return 0;
        if (ui) { if (tg_ui_key(ui, 100) == TG_UI_EXIT) return -1; }
        else usleep(100000);
    }
    return -1;
}

int main(int argc, char **argv) {
    const char *data = getenv("TG_DATA_DIR"), *run = getenv("TG_RUN_DIR");
    snprintf(g_data, sizeof g_data, "%s", data && *data ? data : TG_PATH_DATA "/fpvos");
    if (!run || !*run) run = TG_PATH_RUN "/fpvos";
    snprintf(g_lock, sizeof g_lock, "%s/" TG_FPVOS_LOCK_FILE, run);
    snprintf(g_leave, sizeof g_leave, "%s/" TG_FPVOS_LEAVE_FILE, run);
    snprintf(g_status, sizeof g_status, "%s/" TG_HOME_STATUS, run);
    snprintf(g_channel, sizeof g_channel, "%s/" TG_FPVOS_CHANNEL_FILE, run);

    int ch = fpvos_ch_load(g_data), what = DO_WATCH;
    if (argc > 1 && !strcmp(argv[1], "--last")) {
        if (runs()) return 0;
    } else {
        const int pair = argc > 1 && !strcmp(argv[1], "--pair"), watts = argc > 1 && !strcmp(argv[1], "--power"), mode = argc > 1 && !strcmp(argv[1], "--video");
        tg_ui *ui = tg_ui_open_popup("fpvos_channels");
        if (!ui) return 1;
        tg_ui_key_sounds(ui);
        if (watts || mode) {
            const int rc = watts ? power(ui, run) : video(ui, run);
            tg_ui_close(ui);
            return rc;
        }
        if (pair && !TG_S2DSP_TX_LIVE) refuse_pairing(ui), what = DO_NOTHING;
        else what = pair ? DO_PAIR : list(ui, &ch);
        if (what == DO_PAIR && stop_session(ui) != 0) what = DO_NOTHING;
        tg_ui_close(ui);
        if (what == DO_NOTHING) return 0;
        if (what == DO_WATCH) {
            char path[320], text[32];
            snprintf(path, sizeof path, "%s/" TG_FPVOS_CONF_FILE, g_data);
            fpvos_ch_text(ch, text, sizeof text);
            if (tgc_write_str(path, text) != 0) return 1;
            if (runs()) return 0; /* the session takes it up */
        }
    }
    char mod[256], bin[300];
    snprintf(mod, sizeof mod, "%s/mods/fpvos", fpvos_current_dir());
    execl(fpvos_view_bin(bin, sizeof bin, mod), "fpvos_view", "session", what == DO_PAIR ? "--pair" : (char *)NULL, (char *)NULL);
    return 127;
}
