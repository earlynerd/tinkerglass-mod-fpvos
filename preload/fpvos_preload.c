/*
 * fpvos_preload.c — dji_glasses preload of the fpvOS mod.
 *
 * Shows the air unit's OSD in DJI's overlay (osd_feed.c), adds FPVOS to Select Aircraft (aircraft.c), fits DJI's UI to a
 * session (stock_osd.c, record.c, clip_poll.c) and looks after the radio when a session cannot (guard.c).
 * Everything else is done by fpvos_view, a process of its own, so UI threads are never blocked.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "osd.h"
#include "tg.h"
#include "tg_fpvos_contract.h"

TG_MOD("fpvos");

__attribute__((visibility("default"))) int tg_mod_init(const tg_host *host) {
    if (TG_OSD_UI_ENABLED) {
        osd_feed_start(host);
        clip_poll_start(host);
    }
    aircraft_start(host);
    guard_start(host);
    TG_LOG(host, TG_INFO, "ready");
    return 0;
}
