/*
 * The in-flight menu: what is listed for an air unit, and what the buttons send.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "fpvos_bind.h"
#include "fpvos_menu.h"
#include "fpvos_region.h"

static ar8030_osd_parser p;
static fpvos_menu m;
static fpvos_menu_world w;
static const uint8_t channels[] = { 1, 2, 11 };
static const uint16_t mhz[] = { 5180, 5200, 5745 };

/* a message as the air unit frames it, with valid header checksum and CRC-32C */
static void message(uint8_t type, const uint8_t *payload, size_t n) {
    static uint8_t b[600];
    memset(b, 0, sizeof b);
    const size_t body = n + 1u;
    b[0] = 0xfe, b[1] = 0xa5;
    b[4] = (uint8_t)(body << 4), b[5] = (uint8_t)(body >> 4);
    b[2] = (uint8_t)(b[3] + b[4] + b[5]);
    b[6] = type;
    memcpy(b + 7, payload, n);
    b[6 + body] = 0u;
    const uint32_t crc = ar8030_crc32c_raw(b, 7u + body);
    for (int i = 0; i < 4; i++) b[7u + body + (size_t)i] = (uint8_t)(crc >> (8 * i));
    (void)ar8030_osd_push(&p, b, 11u + body);
}

static void p1(void) {
    static const char info[] = "model=BETAFPV P1 Air\nver=1.2\nmodes=1920x1080@60,1920x1080@120,1856x1044@120,1280x720@60\n"
                               "4x3=960x720@60\ncam_ctrl=rotate,ev,wb,wb_lock,sat,contrast,sharpness,3dnr\nmaxexp=1\nstrips=1/4\n"
                               "fov=1920x1080@60:100,1920x1080@120:73\n";
    static const uint8_t version[20] = { 'K', 'A', 2, AR8030_FEAT_PWR_LEVELS };
    uint8_t set[60] = { 0 };
    uint8_t *body = set; /* after the command byte */
    body[13] = 0, body[14] = 0;
    body[17] = 1920 & 0xff, body[18] = 1920 >> 8, body[19] = 1080 & 0xff, body[20] = 1080 >> 8, body[21] = 60;
    body[35] = 4;
    message(0x50u, (const uint8_t *)info, sizeof info - 1u);
    message(4u, version, sizeof version);
    message(3u, set, sizeof set);
    p.air.power = 25;
    p.air.low_setting = 0;
}

static void start(void) {
    ar8030_osd_init(&p);
    fpvos_menu_init(&m);
    memset(&w, 0, sizeof w);
    w.air = &p.air;
    w.channels = channels, w.mhz = mhz, w.channel_count = 3;
    w.channel = 1;
}

static const fpvos_menu_row *find(int tab, const char *name) {
    static fpvos_menu_row rows[FPVOS_MENU_ROWS];
    const int n = fpvos_menu_rows(&m, &w, tab, rows);
    for (int i = 0; i < n; i++)
        if (!strcmp(rows[i].name, name)) return &rows[i];
    return NULL;
}

static void key(fpvos_btn k, int times) {
    while (times--) fpvos_menu_key(&m, &w, k);
}

/* from closed to the named row of the air unit's side, in a tab so many to the right */
static void go(int right, const char *name) {
    m.stage = FPVOS_MENU_CLOSED;
    m.side = 1;
    m.tab[1] = w.linked ? FPVOS_TAB_VIDEO : FPVOS_TAB_RADIO;
    key(FPVOS_KEY_OK, 2);
    key(FPVOS_KEY_RIGHT, right);
    fpvos_menu_row rows[FPVOS_MENU_ROWS];
    const int n = fpvos_menu_rows(&m, &w, m.tab[1], rows);
    for (int i = 0; i < n; i++) {
        if (!strcmp(rows[m.row].name, name)) return;
        key(FPVOS_KEY_DOWN, 1);
    }
    assert(!"no such row");
}

static fpvos_menu_act take_send(void) {
    fpvos_menu_act a;
    while (fpvos_menu_take(&m, &a))
        if (a.type != FPVOS_ACT_SAVE) return a;
    assert(!"nothing to send");
    return a;
}

static void test_unlinked(void) {
    start();
    w.can_send = 1;
    int tabs[FPVOS_MENU_SIDE_TABS];
    assert(fpvos_menu_tabs(&m, &w, 0, tabs) == 5 && fpvos_menu_tabs(&m, &w, 1, tabs) == 4);
    assert(find(FPVOS_TAB_RADIO, "Bind")->action);
    assert(find(FPVOS_TAB_RADIO, "TX Power")->disabled && find(FPVOS_TAB_VIDEO, "Video Mode")->disabled);
    key(FPVOS_KEY_DOWN, 1); /* with no menu, down is DJI's: its quick bar */
    assert(m.stage == FPVOS_MENU_CLOSED);
    key(FPVOS_KEY_OK, 2); /* the air unit's side opens on RADIO */
    assert(m.tab[1] == FPVOS_TAB_RADIO);
    go(0, "Bind");
    key(FPVOS_KEY_OK, 1);
    assert(take_send().type == FPVOS_ACT_BIND);
    go(0, "Find Air Unit");
    key(FPVOS_KEY_OK, 1);
    assert(take_send().type == FPVOS_ACT_SEARCH);
    w.searching = 9;
    assert(!find(FPVOS_TAB_RADIO, "Find Air Unit")->action && !strcmp(find(FPVOS_TAB_RADIO, "Find Air Unit")->value, "SEARCHING CH 9"));
    w.searching = 0;
    w.can_send = 0;
    assert(find(FPVOS_TAB_RADIO, "Bind")->disabled);
    assert(find(FPVOS_TAB_RADIO, "Find Air Unit")->action); /* it only listens */
    w.can_send = 1, w.linked = 1; /* linked: Bind is there, greyed, and says why */
    const fpvos_menu_row *r = find(FPVOS_TAB_RADIO, "Bind");
    assert(r->disabled && !r->action && !strcmp(r->reason, "Shut down the air unit first."));
}

static void test_rows(void) {
    start();
    w.linked = w.can_send = 1;
    assert(find(FPVOS_TAB_VIDEO, "Video Mode")->disabled);
    assert(find(FPVOS_TAB_VIDEO, "Strips")->disabled);
    p1();
    assert(p.air.have_info && p.air.have_settings && p.air.strips == 4);
    assert(!strcmp(find(FPVOS_TAB_VIDEO, "Video Mode")->value, "1080p60"));
    assert(!strcmp(find(FPVOS_TAB_VIDEO, "Field of View")->value, "100%"));
    assert(find(FPVOS_TAB_VIDEO, "Scene")->disabled);       /* the P1 has none */
    assert(find(FPVOS_TAB_VIDEO, "Focus Mode")->disabled); /* not listed */
    assert(find(FPVOS_TAB_VIDEO, "EV")->editable);
    assert(find(FPVOS_TAB_VIDEO, "Aspect Ratio") && find(FPVOS_TAB_VIDEO, "Strips") && find(FPVOS_TAB_VIDEO, "Max Exposure"));
    assert(find(FPVOS_TAB_VIDEO, "Anti-Flicker")->disabled);
    assert(!strcmp(find(FPVOS_TAB_VIDEO, "3D DNR")->value, "High"));

    fpvos_menu_choices c;
    fpvos_menu_list(&m, &w, FPVOS_SET_MODE, &c);
    assert(c.n == 4 && !strcmp(c.label[0], "1080p120") && !strcmp(c.label[1], "1080p100") && !strcmp(c.label[2], "1080p60") &&
           !strcmp(c.label[3], "720p60") && c.current == 2);
    fpvos_menu_list(&m, &w, FPVOS_SET_PWR, &c);
    assert(c.n == 4 && !strcmp(c.label[0], "25mW") && !strcmp(c.label[3], "200mW") && c.current == 0);
    fpvos_menu_list(&m, &w, FPVOS_SET_WB, &c);
    assert(c.n == 33 && c.value[32] == -1);

    /* every tab has rows that fit, and what is not there is greyed, never changeable */
    for (int side = 0; side < 2; side++) {
        int tabs[FPVOS_MENU_SIDE_TABS];
        const int n_tabs = fpvos_menu_tabs(&m, &w, side, tabs);
        for (int i = 0; i < n_tabs; i++) {
            fpvos_menu_row rows[FPVOS_MENU_ROWS];
            const int n = fpvos_menu_rows(&m, &w, tabs[i], rows);
            assert(n > 0 && n < FPVOS_MENU_ROWS);
            for (int k = 0; k < n; k++) assert(!rows[k].disabled || (!rows[k].editable && !rows[k].action && rows[k].reason));
        }
    }
    assert(find(FPVOS_TAB_DVR, "Record on Arm")->editable && !strcmp(find(FPVOS_TAB_DVR, "Record on Arm")->value, "OFF"));
    assert(find(FPVOS_TAB_DVR, "Gallery")->disabled && find(FPVOS_TAB_SYSTEM, "Country")->disabled);
}

/* what the air unit says of itself, on the INFO, SERIAL and SYSTEM tabs */
static void test_choice_lists(void) {
    start();
    fpvos_menu_choices c;
    static const int off_on[] = { FPVOS_SET_DEBUG, FPVOS_SET_ALERT_GOGGLES, FPVOS_SET_ALERT_KEY, FPVOS_SET_ALERT_PAIR,
                                  FPVOS_SET_ALERT_START, FPVOS_SET_REC_ARM, FPVOS_SET_CROSSHAIR };
    for (unsigned i = 0; i < sizeof off_on / sizeof off_on[0]; i++) {
        fpvos_menu_list(&m, &w, off_on[i], &c);
        assert(c.n == 2 && !strcmp(c.label[0], "OFF") && !strcmp(c.label[1], "ON"));
    }
    fpvos_menu_list(&m, &w, FPVOS_SET_HUD, &c);
    assert(c.n == 4 && !strcmp(c.label[3], "ARENA FULL"));
    fpvos_menu_list(&m, &w, FPVOS_SET_PICTURE, &c);
    assert(c.n == 9 && c.value[0] == 60 && c.value[8] == 100 && c.current == 8);

    /* DVR Source follows tinkerglass's Recorder until one is chosen here */
    assert(!strcmp(find(FPVOS_TAB_DVR, "Source")->value, "FPV"));
    m.source_default = 1;
    assert(!strcmp(find(FPVOS_TAB_DVR, "Source")->value, "SCREEN") && find(FPVOS_TAB_DVR, "Source")->editable);
    m.want[FPVOS_SET_SOURCE] = 0;
    assert(!strcmp(find(FPVOS_TAB_DVR, "Source")->value, "FPV"));
    w.recording = 1;
    assert(find(FPVOS_TAB_DVR, "Source")->disabled);
    w.recording = 0;
}

static void test_info_rows(void) {
    start();
    w.linked = w.can_send = 1;
    assert(!strcmp(find(FPVOS_TAB_INFO, "HW Version")->value, "--") && !strcmp(find(FPVOS_TAB_INFO, "SN")->value, "--"));
    /* a stock version message (after the command byte: chip ID, hw, -, -, -, three LE16), then its settings */
    static const uint8_t version[20] = { 0x56, 0x34, 0x12, 0x00, 0x21, 0, 0, 0, 1, 0, 2, 0, 3, 0 };
    uint8_t set[60] = { 0 };
    set[49] = 3, set[50] = 0x11, set[51] = 7; /* {length, tag, value} at byte 50 of the message */
    set[52] = 3, set[53] = 0x14, set[54] = 0x13;
    message(4u, version, sizeof version);
    message(3u, set, sizeof set);
    assert(!strcmp(find(FPVOS_TAB_INFO, "HW Version")->value, "2.1-1.3"));
    assert(!strcmp(find(FPVOS_TAB_INFO, "SN")->value, "H_Sky_123456"));
    assert(!strcmp(find(FPVOS_TAB_INFO, "SW Version")->value, "1.2.3"));
    static const char info[] = "radio=1.4\nkernel=4.9\nmaxexp=1\n";
    message(0x50u, (const uint8_t *)info, sizeof info - 1u);
    assert(!strcmp(find(FPVOS_TAB_INFO, "Radio Driver")->value, "ar_libre 1.4"));
    assert(!strcmp(find(FPVOS_TAB_INFO, "Kernel")->value, "4.9"));
    assert(strstr(find(FPVOS_TAB_INFO, "Capabilities")->value, "Exposure Cap"));
    assert(!strcmp(find(FPVOS_TAB_SERIAL, "Receiving")->value, "NOTHING"));
    p.air.serial_live = 1;
    assert(!strcmp(find(FPVOS_TAB_SERIAL, "Receiving")->value, "MSP"));
    p.air.serial_frames = 90, p.air.serial_fps = 30, p.air.serial_bytes = 4096, p.air.serial_bps = 1536;
    assert(!strcmp(find(FPVOS_TAB_SERIAL, "Frames")->value, "90 (30/s)"));
    assert(!strcmp(find(FPVOS_TAB_SERIAL, "Data")->value, "4 KB (1.5 KB/s)"));
    assert(find(FPVOS_TAB_SYSTEM, "Build")->value[0] != '-');
}

static void test_send(void) {
    start();
    w.linked = w.can_send = 1;
    p1();
    go(0, "Video Mode");
    key(FPVOS_KEY_OK, 1);
    key(FPVOS_KEY_UP, 1);
    key(FPVOS_KEY_OK, 1);
    fpvos_menu_act a = take_send();
    static const uint8_t mode100[6] = { 0, 0x80, 0x07, 0x38, 0x04, 120 };
    assert(a.cmd == 0x08u && a.len == 6u && !memcmp(a.data, mode100, 6));

    go(0, "EV");
    key(FPVOS_KEY_OK, 1);
    key(FPVOS_KEY_UP, 1);
    key(FPVOS_KEY_OK, 1);
    a = take_send();
    assert(a.cmd == 0x02u && a.len == 4u && a.data[0] == 0xfd && a.data[3] == 0xff); /* -3 */

    go(1, "TX Power Mode");
    key(FPVOS_KEY_OK, 1);
    key(FPVOS_KEY_DOWN, 1);
    key(FPVOS_KEY_OK, 1);
    a = take_send(); /* 25 mW AUTO goes as 25 */
    assert(a.cmd == 0x22u && a.len == 2u && a.data[0] == 25 && !a.data[1]);
    assert(!strcmp(find(FPVOS_TAB_RADIO, "TX Power Mode")->value, "AUTO"));
    go(1, "TX Power");
    key(FPVOS_KEY_OK, 1);
    key(FPVOS_KEY_DOWN, 1);
    key(FPVOS_KEY_OK, 1);
    a = take_send();
    assert(a.cmd == 0x22u && a.data[0] == 101);

    go(1, "Channel");
    key(FPVOS_KEY_OK, 1);
    key(FPVOS_KEY_RIGHT, 5); /* the channel band stops at the ends */
    key(FPVOS_KEY_OK, 1);
    a = take_send();
    assert(a.type == FPVOS_ACT_MOVE && a.channel == 11);

    go(0, "EV"); /* Back while editing sends nothing */
    key(FPVOS_KEY_OK, 1);
    key(FPVOS_KEY_UP, 1);
    key(FPVOS_KEY_BACK, 1);
    assert(!fpvos_menu_take(&m, &a) && m.stage == FPVOS_MENU_BROWSE);
    key(FPVOS_KEY_BACK, 2);
    assert(m.stage == FPVOS_MENU_CLOSED);
    key(FPVOS_KEY_OK, 1);
    w.armed = 1;
    fpvos_menu_tick(&m, &w);
    assert(m.stage == FPVOS_MENU_CLOSED);
}

/* HUD, theme, OSD and crosshair show while stepped; BACK and closing put the old value back */
static void test_live(void) {
    start();
    fpvos_menu_act a;
    m.side = 0, m.tab[0] = FPVOS_TAB_DISPLAY;
    key(FPVOS_KEY_OK, 3); /* open, unfold, edit Theme */
    assert(m.stage == FPVOS_MENU_EDIT);
    key(FPVOS_KEY_DOWN, 1);
    assert(m.want[FPVOS_SET_THEME] == 1 && !fpvos_menu_take(&m, &a));
    key(FPVOS_KEY_BACK, 1);
    assert(m.want[FPVOS_SET_THEME] == 0 && !fpvos_menu_take(&m, &a));
    key(FPVOS_KEY_OK, 1);
    key(FPVOS_KEY_UP, 1);
    fpvos_menu_close(&m, &w);
    assert(m.stage == FPVOS_MENU_CLOSED && m.want[FPVOS_SET_THEME] == 0);
    key(FPVOS_KEY_OK, 3);
    key(FPVOS_KEY_DOWN, 1);
    key(FPVOS_KEY_OK, 1);
    assert(m.want[FPVOS_SET_THEME] == 1 && fpvos_menu_take(&m, &a) && a.type == FPVOS_ACT_SAVE);

    fpvos_menu_choices c;
    fpvos_menu_list(&m, &w, FPVOS_SET_THEME, &c);
    assert(c.n == 5 && !strcmp(c.label[0], "KESTREL") && !strcmp(c.label[4], "VIOLET"));
    assert(find(FPVOS_TAB_DISPLAY, "Theme")->help);

    /* the tabs stop at the ends */
    key(FPVOS_KEY_LEFT, 9);
    assert(m.tab[0] == FPVOS_TAB_HUD);
    key(FPVOS_KEY_RIGHT, 9);
    assert(m.tab[0] == FPVOS_TAB_SYSTEM);

    /* armed: it closes at that moment, and can be opened again */
    fpvos_menu_close(&m, &w);
    fpvos_menu_tick(&m, &w);
    key(FPVOS_KEY_OK, 1);
    w.armed = 1;
    fpvos_menu_tick(&m, &w);
    assert(m.stage == FPVOS_MENU_CLOSED);
    key(FPVOS_KEY_OK, 1);
    fpvos_menu_tick(&m, &w);
    assert(m.stage == FPVOS_MENU_PICK);
}

/* armed: what would take the video or the air unit away is greyed out */
static void test_armed_lock(void) {
    static const struct { int tab; const char *name; } rows[] = { { FPVOS_TAB_VIDEO, "Video Mode" }, { FPVOS_TAB_VIDEO, "Aspect Ratio" },
        { FPVOS_TAB_RADIO, "Channel" }, { FPVOS_TAB_RADIO, "Max Bandwidth" }, { FPVOS_TAB_DVR, "Source" } };
    start();
    w.armed = 1;
    for (unsigned i = 0; i < sizeof rows / sizeof rows[0]; i++) assert(find(rows[i].tab, rows[i].name)->disabled);
    assert(!strcmp(find(FPVOS_TAB_RADIO, "Max Bandwidth")->reason, "Disarm first."));
    w.armed = 0;
    assert(!find(FPVOS_TAB_RADIO, "Max Bandwidth")->disabled && !find(FPVOS_TAB_DVR, "Source")->disabled);
}

/* Stats: the row opens it, Up and Down change its time span, Back closes it, and so does arming */
static void test_stats(void) {
    start();
    go(0, "Bind"); /* any row, to have the menu open */
    m.stage = FPVOS_MENU_CLOSED, m.side = 0, m.tab[0] = FPVOS_TAB_SYSTEM;
    key(FPVOS_KEY_OK, 2);
    fpvos_menu_row rows[FPVOS_MENU_ROWS];
    const int n = fpvos_menu_rows(&m, &w, FPVOS_TAB_SYSTEM, rows);
    for (int i = 0; i < n && strcmp(rows[m.row].name, "Stats"); i++) key(FPVOS_KEY_DOWN, 1);
    assert(!strcmp(rows[m.row].name, "Stats") && !m.stats_open && m.stats_window == 2);
    const int row = m.row;
    key(FPVOS_KEY_OK, 1);
    assert(m.stats_open);
    key(FPVOS_KEY_UP, 9);
    assert(m.stats_window == 0);
    key(FPVOS_KEY_DOWN, 9);
    assert(m.stats_window == 4 && m.row == row);
    key(FPVOS_KEY_BACK, 1);
    assert(!m.stats_open && m.stage != FPVOS_MENU_CLOSED && m.row == row);
    key(FPVOS_KEY_OK, 1);
    assert(m.stats_open);
    w.armed = 1;
    fpvos_menu_tick(&m, &w);
    assert(!m.stats_open && m.stage == FPVOS_MENU_CLOSED);
}

/* Where You Fly: an area lands on a country and zone, and the zone is kept by name */
static void test_region(void) {
    start();
    const int india = fpvos_zone_find("Asia/Kolkata");
    fpvos_menu_load(&m, "time_zone=Asia/Kolkata\namateur_licence=1\n");
    assert(m.want[FPVOS_SET_ZONE] == india && m.want[FPVOS_SET_LICENCE] == 1);
    char text[1024];
    assert(fpvos_menu_save(&m, text, sizeof text) > 0);
    assert(strstr(text, "time_zone=Asia/Kolkata\n"));
    fpvos_menu_choices c;
    fpvos_menu_list(&m, &w, FPVOS_SET_COUNTRY, &c);
    assert(c.n > 1 && c.current >= 0 && !strcmp(c.label[c.current], "India"));
    start();
    fpvos_menu_list(&m, &w, FPVOS_SET_AREA, &c);
    assert(c.n == fpvos_area_count + 1 && c.current == 0);
}

static void test_kept(void) {
    char text[1024];
    start();
    fpvos_menu_load(&m, "theme=2\nev=3\nsaturation=4\nfocus=1\njunk=9\nwidth=x\n");
    assert(m.want[FPVOS_SET_THEME] == 2 && m.want[FPVOS_SET_WIDTH] == FPVOS_MENU_UNSET);
    fpvos_menu_load(&m, "crosshair=1\nmax_kbps=8000\n");
    assert(m.want[FPVOS_SET_CROSSHAIR] == 1);
    assert(fpvos_menu_save(&m, text, sizeof text) > 0 && strstr(text, "crosshair=1\n") && !strstr(text, "ev="));
    assert(fpvos_menu_save(&m, text, 8u) < 0);
    w.linked = w.can_send = 1;
    p1();
    fpvos_menu_tick(&m, &w); /* to the newly linked air unit, what it does not report: none of its camera's */
    fpvos_menu_act a = take_send();
    assert(a.cmd == 0x40u && a.data[0] == 0x40 && a.data[1] == 0x1f);
    assert(!fpvos_menu_take(&m, &a));
    fpvos_menu_tick(&m, &w);
    assert(!fpvos_menu_take(&m, &a));
}

/* ALERTS: what is heard by default, kept when changed, greyed without the buzzer */
static void test_alerts(void) {
    fpvos_menu m;
    fpvos_menu_init(&m);
    assert(m.want[FPVOS_SET_ALERT_KEY] == 0);
    /* the air unit's battery and the recording: bit 0 a tone, bit 1 on the screen */
    assert(m.want[FPVOS_SET_ALERT_AIR] == 3 && m.want[FPVOS_SET_ALERT_REC] == 3 && m.want[FPVOS_SET_ALERT_LINK] == 1);
    assert(m.want[FPVOS_SET_ALERT_GOGGLES] == 1 && m.want[FPVOS_SET_ALERT_PAIR] == 1 && m.want[FPVOS_SET_ALERT_START] == 1);
    assert(m.want[FPVOS_SET_HUD_SCALE] == 10 && m.want[FPVOS_SET_HUD_UP] == 0 && m.want[FPVOS_SET_CLOCK] == 0);
    assert(m.want[FPVOS_SET_NO_SIGNAL] == 0);
    char text[1024];
    m.want[FPVOS_SET_ALERT_REC] = 0, m.want[FPVOS_SET_NO_SIGNAL] = 1;
    m.want[FPVOS_SET_CLOCK] = 4, m.want[FPVOS_SET_HUD_UP] = 8, m.want[FPVOS_SET_HUD_SCALE] = 7;
    assert(fpvos_menu_save(&m, text, sizeof text) > 0);
    fpvos_menu back;
    fpvos_menu_init(&back);
    fpvos_menu_load(&back, text);
    assert(back.want[FPVOS_SET_ALERT_REC] == 0 && back.want[FPVOS_SET_NO_SIGNAL] == 1);
    assert(back.want[FPVOS_SET_CLOCK] == 4 && back.want[FPVOS_SET_HUD_UP] == 8 && back.want[FPVOS_SET_HUD_SCALE] == 7);
}

/* RADIO: Max MCS and Link Profile are the goggles' own, also with nothing linked, and are kept */
static void test_link_rows(void) {
    start();
    assert(!strcmp(find(FPVOS_TAB_RADIO, "Max MCS")->value, "Auto") && !strcmp(find(FPVOS_TAB_RADIO, "Link Profile")->value, "BALANCED"));
    go(0, "Max MCS");
    key(FPVOS_KEY_OK, 1);
    key(FPVOS_KEY_DOWN, 2);
    key(FPVOS_KEY_OK, 1);
    assert(m.want[FPVOS_SET_MAX_MCS] == 6);
    go(0, "Link Profile");
    key(FPVOS_KEY_OK, 1);
    key(FPVOS_KEY_DOWN, 1);
    key(FPVOS_KEY_OK, 1);
    assert(m.want[FPVOS_SET_PROFILE] == 2 && !strcmp(find(FPVOS_TAB_RADIO, "Link Profile")->value, "QUALITY"));
    char text[1024];
    assert(fpvos_menu_save(&m, text, sizeof text) > 0 && strstr(text, "max_mcs=6\n") && strstr(text, "link_profile=2\n"));
}

/* RADIO: Video Strategy is the air unit's: it shows what that reports, is sent as 0x25, and the
 * choice is kept, for the link-up configuration and an air unit that reports another */
static void test_strategy_row(void) {
    start();
    assert(find(FPVOS_TAB_RADIO, "Video Strategy")->disabled);
    w.linked = w.can_send = 1;
    p1();
    assert(!strcmp(find(FPVOS_TAB_RADIO, "Video Strategy")->value, "RACE"));
    assert(find(FPVOS_TAB_RADIO, "Video Strategy")->help);
    fpvos_menu_choices c;
    fpvos_menu_list(&m, &w, FPVOS_SET_STRATEGY, &c);
    assert(c.n == 2 && c.value[0] == 0 && c.value[1] == 2);
    go(1, "Video Strategy");
    key(FPVOS_KEY_OK, 1);
    key(FPVOS_KEY_DOWN, 1);
    key(FPVOS_KEY_OK, 1);
    const fpvos_menu_act a = take_send();
    assert(a.cmd == AR8030_CMD_STRATEGY && a.len == 1 && a.data[0] == 2);
    p.air.strategy = 2;
    assert(!strcmp(find(FPVOS_TAB_RADIO, "Video Strategy")->value, "WING"));
    p.air.strategy = 1;
    assert(!strcmp(find(FPVOS_TAB_RADIO, "Video Strategy")->value, "MODE 1"));
    assert(m.want[FPVOS_SET_STRATEGY] == 2);
    char text[1024];
    assert(fpvos_menu_save(&m, text, sizeof text) > 0 && strstr(text, "strategy=2\n"));
    fpvos_menu back;
    fpvos_menu_init(&back);
    fpvos_menu_load(&back, text);
    assert(back.want[FPVOS_SET_STRATEGY] == 2);
    /* the next link: the air unit reports RACE, the kept WING is sent */
    m = back;
    p.air.strategy = 0;
    fpvos_menu_tick(&m, &w);
    fpvos_menu_act r;
    int sent = 0;
    while (fpvos_menu_take(&m, &r))
        if (r.type == FPVOS_ACT_SEND && r.cmd == AR8030_CMD_STRATEGY) sent = r.data[0];
    assert(sent == 2);
}

/* Bind: no pairing window while armed, or armed a moment ago with the link lost */
static void test_bind_armed(void) {
    start();
    w.can_send = 1;
    assert(!find(FPVOS_TAB_RADIO, "Bind")->disabled);
    w.bind_armed = 1;
    assert(find(FPVOS_TAB_RADIO, "Bind")->disabled && !strcmp(find(FPVOS_TAB_RADIO, "Bind")->reason, "Disarm first."));
    w.binding = 1; /* an open window can still be closed */
    w.bind_s = 87;
    const fpvos_menu_row *r = find(FPVOS_TAB_RADIO, "Bind");
    assert(!r->disabled && r->action && !strcmp(r->value, "OK: CANCEL") && !strcmp(r->reason, "Binding: 87 seconds remaining."));
    w.binding = w.bind_armed = 0;
    w.bind_state = FPVOS_BIND_FAILED;
    r = find(FPVOS_TAB_RADIO, "Bind");
    assert(r->action && !strcmp(r->value, "OK: BIND") && !strcmp(r->reason, "No air unit found. Press OK to retry."));
    w.bind_state = FPVOS_BIND_IDLE;
    assert(!find(FPVOS_TAB_RADIO, "Bind")->reason);
}

/* each air unit's board, and what it offers for TX Power */
static void test_air_units(void) {
    static const struct { const char *info; int prj, top, scale; } units[] = {
        { "model=Ascent\nboard=482\n", AR8030_PRJ_LITE, 100, 0 },
        { "model=Ascent\nboard=472\n", AR8030_PRJ_LITE_PLUS, 500, 0 },
        { "model=Ascent\nboard=4722\n", AR8030_PRJ_NEXUS_X5, 500, 0 },
        { "model=Ascent\nboard=4861\n", AR8030_PRJ_GT_PRO, 4000, 2 },
    };
    static const uint8_t version[20] = { 'K', 'A', 2, AR8030_FEAT_PWR_LEVELS };
    for (unsigned i = 0; i < sizeof units / sizeof units[0]; i++) {
        start();
        message(0x50u, (const uint8_t *)units[i].info, strlen(units[i].info));
        message(4u, version, sizeof version);
        assert(ar8030_air_prj(&p.air) == units[i].prj && ar8030_air_scale_db(&p.air) == units[i].scale);
        static fpvos_menu_choices c;
        fpvos_menu_list(&m, &w, FPVOS_SET_PWR, &c);
        int top = 0;
        for (int k = 0; k < c.n; k++)
            if (c.value[k] > top) top = c.value[k];
        assert(top == units[i].top);
    }
    /* the GT Pro, the last of them, on AUTO: stock's names for its watts */
    static fpvos_menu_choices c;
    p.air.power = 4001;
    fpvos_menu_list(&m, &w, FPVOS_SET_PWR, &c);
    assert(c.n > 2 && !strcmp(c.label[c.n - 1], "4W max") && !strcmp(c.label[c.n - 2], "2.5W max"));
}

int main(void) {
    test_bind_armed();
    test_air_units();
    test_strategy_row();
    test_link_rows();
    test_unlinked();
    test_rows();
    test_choice_lists();
    test_region();
    test_info_rows();
    test_send();
    test_kept();
    test_live();
    test_armed_lock();
    test_alerts();
    test_stats();
    printf("fpvos_menu_test: ok\n");
    return 0;
}
