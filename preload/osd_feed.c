/*
 * osd_feed.c — the air unit's OSD in DJI's own overlay.
 *
 * fpvos_view sends every screen over a socket (fpvos_osd_link.h). A thread here turns it into the events an O4 air
 * unit would send and calls DisplayPortProcess with them, which queues the picture for the UI thread itself. No O4
 * events come meanwhile: fpvos_view has the radio.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <errno.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "displayport_feed.h"
#include "fpvos_osd_link.h"
#include "fpvos_sym.h"
#include "osd.h"
#include "tg_fpvos_contract.h"

#define TICK_MS 250

static const tg_host *H;
static int g_sock = -1;

static int64_t mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static void *feed_thread(void *arg) {
    (void)arg;
    static fpvos_osd_msg m;
    dp_process_fn process = NULL;
    int on = 0, ui = 0, told = 0;
    int pending = 0;                    /* m holds a screen that is not drawn yet; short messages leave it alone */
    int64_t heard = 0, ticked = 0, began = 0;
    for (;;) {
        struct pollfd p = { .fd = g_sock, .events = POLLIN };
        const int busy = on || (ui && !stock_osd_settled());
        const int ready = poll(&p, 1, busy ? TICK_MS : -1);
        const int64_t now = mono_ms();
        int end = on && now - heard > FPVOS_OSD_LOST_MS;
        const ssize_t n = ready > 0 ? recv(g_sock, &m, sizeof m, MSG_DONTWAIT) : 0;
        if (n >= (ssize_t)FPVOS_OSD_HEADER && m.magic == FPVOS_OSD_MAGIC) {
            const int screen = m.type == FPVOS_OSD_SCREEN && n == (ssize_t)sizeof m;
            heard = now;
            end = on && m.type == FPVOS_OSD_BYE;
            if (on && m.type == FPVOS_OSD_ALIVE) stock_osd_link(m.kbps, m.quality);
            if (m.type == FPVOS_OSD_SAY) stock_osd_say(m.kbps, m.quality);
            if (m.type == FPVOS_OSD_ARMED) record_armed(m.kbps);
            if (m.type == FPVOS_OSD_BEEP) beep_play(m.kbps);
            if (screen && !on) {
                if (!process) *(void **)&process = tg_sym("DisplayPortProcess");
                if (!ui) ui = stock_osd_start(H) == 0;
                if (!process || !ui) {
                    if (!told) TG_LOG(H, TG_WARN, "no OSD: this UI lacks %s", process ? "its symbols" : "DisplayPortProcess");
                    told = 1;
                    continue;
                }
                on = 1;
                told = 0;
                began = now;
                TG_LOG(H, TG_INFO, "OSD: started");
            }
            if (screen) pending = 1;
        }
        if (on && !end && pending) {
            /* The UI asks for the canvas setting only when the overlay opens, which the first heartbeat does */
            const int layout = stock_osd_layout();
            if (layout == TG_OSD_UI_LAYOUT_HD) {
                dp_screen(process, m.cell, m.page);
                pending = 0;
            } else if (!layout) {
                dp_command(process, DP_HEARTBEAT);
                if (!told && now - began > FPVOS_OSD_LOST_MS) {
                    TG_LOG(H, TG_WARN, "no OSD: the UI does not tell its canvas layout");
                    told = 1;
                }
            } else if (!told) {
                TG_LOG(H, TG_WARN, "no OSD: set the goggles' canvas layout to HD (53x20), it is %d", layout);
                told = 1;
            }
        }
        if (end) {
            on = pending = 0;
            /* Empty it; without heartbeats it closes after 5 s. Not DP_RELEASE: that waits for the overlay's timer thread
             * while it holds the lock that thread takes at each tick, and once in a while neither ever goes on. */
            dp_command(process, DP_CLEAR);
            dp_command(process, DP_DRAW);
            stock_osd_link(0, 0);
            TG_LOG(H, TG_INFO, "OSD: ended");
        }
        if (ui && (end || now - ticked >= TICK_MS)) {
            ticked = now;
            stock_osd_set(on);
        }
    }
    return NULL;
}

void osd_feed_start(const tg_host *host) {
    H = host;
    char run[200];
    struct sockaddr_un a = { .sun_family = AF_UNIX };
    if (H->path(TG_PATH_KIND_RUN, NULL, run, sizeof run) <= 0) return;
    int n = snprintf(a.sun_path, sizeof a.sun_path, "%s/" TG_OSD_UI_SOCKET_FILE, run);
    if (n < 0 || (size_t)n >= sizeof a.sun_path) return;
    (void)unlink(a.sun_path);
    g_sock = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    pthread_t t;
    if (g_sock < 0 || bind(g_sock, (struct sockaddr *)&a, sizeof a) < 0 || pthread_create(&t, NULL, feed_thread, NULL) != 0) {
        TG_LOG(H, TG_WARN, "no OSD: %s: %s", a.sun_path, strerror(errno));
        if (g_sock >= 0) close(g_sock);
        return;
    }
    pthread_detach(t);
}
