/*
 * fpvos_menu.h — the in-flight menu: which rows there are, what they show and what the buttons do.
 *
 * Behaves as the menu of kestrel-gnd (github.com/gehee/kestrel-gnd, GPL-3.0), the fpvOS receiver: two sides (goggles, air
 * unit), values as the air unit reports them. All of its tabs and rows are listed; the ones with nothing behind them here
 * are greyed out. The code is new.
 *
 * Pure logic with no drawing, I/O or clock, for the host test. The caller locks.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_MENU_H
#define FPVOS_MENU_H

#include <stddef.h>
#include <stdint.h>

#include "ar8030_osd.h"

#define FPVOS_MENU_ROWS    32
#define FPVOS_MENU_CHOICES 72
#define FPVOS_MENU_ACTS    24
#define FPVOS_MENU_UNSET   INT32_MIN
#define FPVOS_MENU_SIDE_TABS 5

typedef enum { FPVOS_KEY_UP, FPVOS_KEY_DOWN, FPVOS_KEY_LEFT, FPVOS_KEY_RIGHT, FPVOS_KEY_OK, FPVOS_KEY_BACK } fpvos_btn;
typedef enum { FPVOS_MENU_CLOSED, FPVOS_MENU_PICK, FPVOS_MENU_BROWSE, FPVOS_MENU_EDIT } fpvos_menu_stage;
typedef enum { /* goggles */ FPVOS_TAB_HUD, FPVOS_TAB_DISPLAY, FPVOS_TAB_DVR, FPVOS_TAB_ALERTS, FPVOS_TAB_SYSTEM,
               /* air unit */ FPVOS_TAB_VIDEO, FPVOS_TAB_RADIO, FPVOS_TAB_SERIAL, FPVOS_TAB_INFO } fpvos_menu_tab;

/* The rows that hold a choice. The first FPVOS_SET_KEPT are kept on the goggles and sent again. Mode, power and standby
 * are kept too, once chosen: they then count before tinkerglass's settings. */
typedef enum {
    /* goggles */
    FPVOS_SET_HUD, FPVOS_SET_OSD, FPVOS_SET_THEME, FPVOS_SET_WIDTH, FPVOS_SET_MAX_MCS, FPVOS_SET_PROFILE, FPVOS_SET_REC_ARM, FPVOS_SET_CROSSHAIR, FPVOS_SET_NO_SIGNAL,
    FPVOS_SET_VOLTS, FPVOS_SET_CLOCK, FPVOS_SET_HUD_UP, FPVOS_SET_HUD_INSET, FPVOS_SET_HUD_SCALE, FPVOS_SET_DEBUG, FPVOS_SET_ALERT_LINK,
    FPVOS_SET_ALERT_AIR, FPVOS_SET_ALERT_GOGGLES, FPVOS_SET_ALERT_REC, FPVOS_SET_ALERT_KEY, FPVOS_SET_ALERT_PAIR, FPVOS_SET_ALERT_START,
    FPVOS_SET_SOURCE, /* 0: the FPV stream, 1: the screen */
    FPVOS_SET_PICTURE, /* percent */
    FPVOS_SET_SYNC,    /* 1: the air unit's camera follows the screen (fpvos_lead.h) */
    FPVOS_SET_DYNAMIC, /* Dynamic HUD: 0 off, 1 small, 2 medium, 3 extreme (fpvos_motion.h) */
    FPVOS_SET_LICENCE, FPVOS_SET_ZONE, /* fpvos_region.h; the zone is kept by its name */
    FPVOS_SET_AREA, FPVOS_SET_COUNTRY,  /* the zone's: not kept */
    /* camera and encoder: sent once, kept here and sent again to an air unit that reports another value */
    FPVOS_SET_MAX_KBPS, FPVOS_SET_STRIPS, FPVOS_SET_MAX_EXP, FPVOS_SET_ANTIFLICKER, FPVOS_SET_ROTATE, FPVOS_SET_SCENE,
    FPVOS_SET_EV, FPVOS_SET_WB, FPVOS_SET_SAT, FPVOS_SET_CONTRAST, FPVOS_SET_SHARP, FPVOS_SET_DNR, FPVOS_SET_FOCUS,
    FPVOS_SET_STRATEGY,
    FPVOS_SET_KEPT,
    /* kept by the air unit itself */
    FPVOS_SET_MODE = FPVOS_SET_KEPT, FPVOS_SET_ASPECT, FPVOS_SET_PWR_MODE, FPVOS_SET_PWR, FPVOS_SET_STANDBY,
    FPVOS_SET_CHANNEL, FPVOS_SET_CHANNEL_MODE, FPVOS_SET_BIND, FPVOS_SET_SEARCH, FPVOS_SET_RECORD, FPVOS_SET_STATS,
    FPVOS_SET_COUNT,
    FPVOS_SET_NONE = -1
} fpvos_menu_set;

/* What the menu asks of its owner */
typedef enum { FPVOS_ACT_SEND, FPVOS_ACT_BIND, FPVOS_ACT_MOVE, FPVOS_ACT_SAVE, FPVOS_ACT_SEARCH, FPVOS_ACT_RECORD, FPVOS_ACT_CH_MODE } fpvos_act_type;
typedef struct {
    uint8_t type, cmd, len, data[6]; /* SEND: an air command */
    int     channel;                 /* MOVE; CH_MODE: FPVOS_CH_* */
} fpvos_menu_act;

typedef struct {
    int  id; /* fpvos_menu_set, or FPVOS_SET_NONE for a heading or a reading */
    int  heading, disabled, editable, action;
    char name[24], value[48];
    const char *reason; /* why it is disabled, or how it goes; NULL */
    const char *help;   /* what the row does, or NULL */
} fpvos_menu_row;

typedef struct {
    int     n, current; /* current: the index of the value in force, -1: not known or not listed */
    int32_t value[FPVOS_MENU_CHOICES];
    char    label[FPVOS_MENU_CHOICES][24];
} fpvos_menu_choices;

/* What the goggles know; the owner sets it before each use. */
typedef struct {
    int linked, can_send, binding, armed;
    int bind_s;     /* the pairing window's seconds left */
    int bind_state; /* FPVOS_BIND_* (fpvos_bind.h): a result is shown for a moment */
    int bind_armed; /* armed, or armed until the link was lost a moment ago: no pairing window is opened */
    int no_buzzer; /* DJI's buzzer was not found */
    int recording;                      /* a recording is being written */
    const char *folder;                 /* where recordings go, or NULL */
    int free_mb;                        /* room left there, -1: not known */
    int searching;                      /* the number of the channel a search is listening on, 0: none */
    int channel;                        /* the one in use */
    int channel_mode;                   /* FPVOS_CH_*: fixed, AUTO or AUTO HOP */
    int width_mhz;                      /* the link's, 0: not known */
    const uint8_t *channels;            /* the ones it can move to */
    const uint16_t *mhz;
    int channel_count;
    const ar8030_air_report *air;
    int strips_failed; /* a number of strips that is not tried again, 0: none */
} fpvos_menu_world;

typedef struct {
    fpvos_menu_stage stage;
    int     side;          /* 0: goggles, 1: air unit */
    int     tab[2];        /* the tab of each side, kept */
    int     row, choice;   /* choice: the one shown while editing */
    int32_t before;        /* a live row being edited: the value BACK puts back */
    int     was_armed;
    int32_t want[FPVOS_SET_COUNT];
    int     resent;        /* the kept values went to this link's air unit */
    int     width_default; /* Max Bandwidth until one is chosen here */
    int     source_default; /* DVR Source until one is chosen here: tinkerglass's Recorder setting */
    int     stats_open;     /* fpvOS's Stats screen, over the menu: it takes the keys */
    int     stats_window;   /* its time span, fpvos_stats_window_s() */
    fpvos_menu_act act[FPVOS_MENU_ACTS];
    unsigned act_head, act_tail;
} fpvos_menu;

void fpvos_menu_init(fpvos_menu *m);
/* The tabs of a side as they are now. Returns how many. */
int  fpvos_menu_tabs(const fpvos_menu *m, const fpvos_menu_world *w, int side, int out[FPVOS_MENU_SIDE_TABS]);
int  fpvos_menu_rows(const fpvos_menu *m, const fpvos_menu_world *w, int tab, fpvos_menu_row out[FPVOS_MENU_ROWS]);
void fpvos_menu_list(const fpvos_menu *m, const fpvos_menu_world *w, int id, fpvos_menu_choices *out);
const char *fpvos_menu_tab_name(int tab);
void fpvos_menu_key(fpvos_menu *m, const fpvos_menu_world *w, fpvos_btn key);
/* Closes it; a value only tried out goes back */
void fpvos_menu_close(fpvos_menu *m, const fpvos_menu_world *w);
/* 1: the row changes the screen while its values are stepped through, before OK */
int  fpvos_menu_live(int id);
/* About once a second: closes on arming, and brings a newly linked air unit to the kept values. */
void fpvos_menu_tick(fpvos_menu *m, const fpvos_menu_world *w);
/* 1 and the next thing to do, or 0 */
int  fpvos_menu_take(fpvos_menu *m, fpvos_menu_act *out);
/* "key=value" lines of the kept values. save returns the length, or -1 if it does not fit. */
int  fpvos_menu_save(const fpvos_menu *m, char *out, size_t cap);
void fpvos_menu_load(fpvos_menu *m, const char *text);

#endif /* FPVOS_MENU_H */
