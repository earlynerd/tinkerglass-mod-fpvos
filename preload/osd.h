/* SPDX-License-Identifier: AGPL-3.0-or-later */
#ifndef FPVOS_PRELOAD_OSD_H
#define FPVOS_PRELOAD_OSD_H

#include "tg.h"

/* osd_feed.c: takes the screens of fpvos_view and hands them to DJI's overlay, on a thread of its own */
void osd_feed_start(const tg_host *host);

/* stock_osd.c: DJI's UI while it shows over our picture. Call set() about four times a second, also for a while
 * after the end; layout() is the overlay's canvas setting (TG_OSD_UI_LAYOUT_HD: 53x20), 0 until it is known. */
int  stock_osd_start(const tg_host *host);
void stock_osd_set(int on);
int  stock_osd_settled(void);
int  stock_osd_layout(void);
/* The link in DJI's own bitrate and signal elements, from any thread; they are shown from the first call on. */
void stock_osd_link(int kbps, int quality);

/* A message of ours in DJI's box for some seconds while a session or the OSD is on (feed thread): FPVOS_AIR_SAY_* and its
 * value. One of DJI's own goes first. */
void stock_osd_say(int what, int value);

/* Look for an armed O4 aircraft (after start; about twice a second), and whether there was one: connected with its motors
 * on, or it was when its link went less than 10 s ago. Always 0 when this UI does not tell. */
void stock_osd_watch(void);
int  stock_osd_flying(void);

/* The same for a whole session, with an OSD or without (guard thread, every round), and whether one runs (any thread). */
void stock_osd_session(int on);
int  stock_osd_in_session(void);

/* record.c: the goggles' recorder during a session. step(): every round. armed(): FPVOS_ARMED_* (fpvos_rec.h), any thread */
void record_start(const tg_host *host);
void record_armed(int armed);
int  record_runs(void);
void record_step(int on);
void record_toggle(void);
int  record_failed(void);

/* clip_poll.c: DJI's question for the last background clip, answered from memory during a session */
void clip_poll_start(const tg_host *host);

/* aircraft.c: the FPVOS row in Select Aircraft */
void aircraft_start(const tg_host *host);

/* beep.c: DJI's buzzer, on a thread of its own. start(): 0, or -1 without it. play(): an FPVOS_TONE_*, from any thread */
int  beep_start(const tg_host *host);
void beep_play(int tone);

/* guard.c */
void guard_start(const tg_host *host);

#endif
