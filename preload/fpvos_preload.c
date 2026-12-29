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
#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>

#include "tg.h"
#include "tg_fpvos_contract.h"

TG_MOD("fpvos");

/* Starts the buzzer and leaves a file for fpvos_view when it is not there, which greys the ALERTS rows */
static void beeper_check(const tg_host *host) {
    char run[200], path[260];
    const int ok = beep_start(host) == 0;
    if (host->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) <= 0) return;
    snprintf(path, sizeof path, "%s/" TG_FPVOS_NO_BUZZER_FILE, run);
    if (ok) {
        (void)unlink(path);
    } else {
        const int fd = open(path, O_WRONLY | O_CREAT | O_CLOEXEC, 0644);
        if (fd >= 0) close(fd);
    }
}

__attribute__((visibility("default"))) int tg_mod_init(const tg_host *host) {
    if (TG_OSD_UI_ENABLED) {
        beeper_check(host);
        osd_feed_start(host);
        clip_poll_start(host);
    }
    aircraft_start(host);
    guard_start(host);
    TG_LOG(host, TG_INFO, "ready");
    return 0;
}
