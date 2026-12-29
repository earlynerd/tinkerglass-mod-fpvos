/*
 * fpvos_osd_link.c — sends OSD screens to the preload in dji_glasses (fpvos_osd_link.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "fpvos_osd_link.h"

#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "tg_fpvos_contract.h"

static int64_t mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

int fpvos_osd_link_open(fpvos_osd_link *l, const char *run_root) {
    memset(l, 0, sizeof *l);
    pthread_mutex_init(&l->mu, NULL);
    l->to.sun_family = AF_UNIX;
    int n = snprintf(l->to.sun_path, sizeof l->to.sun_path, "%s/fpvos/" TG_OSD_UI_SOCKET_FILE, run_root);
    l->fd = (n > 0 && (size_t)n < sizeof l->to.sun_path) ? socket(AF_UNIX, SOCK_DGRAM, 0) : -1;
    if (l->fd < 0) return -1;
    (void)fcntl(l->fd, F_SETFD, FD_CLOEXEC);
    const int room = 4 * (int)sizeof(fpvos_osd_msg); /* macOS (host test) allows 2 KB otherwise */
    (void)setsockopt(l->fd, SOL_SOCKET, SO_SNDBUF, &room, sizeof room);
    return 0;
}

static int post(fpvos_osd_link *l, const fpvos_osd_msg *m, size_t len) {
    return l->fd >= 0 && sendto(l->fd, m, len, MSG_DONTWAIT, (const struct sockaddr *)&l->to, sizeof l->to) == (ssize_t)len;
}

void fpvos_osd_link_screen(fpvos_osd_link *l, const ar8030_osd_screen *s) {
    fpvos_osd_msg m = { .magic = FPVOS_OSD_MAGIC, .type = FPVOS_OSD_SCREEN };
    memcpy(m.cell, s->cell, sizeof m.cell);
    for (int r = 0; r < AR8030_OSD_ROWS; r++)
        for (int c = 0; c < AR8030_OSD_COLS; c++) m.page[r][c] = s->attr[r][c] & 3u;
    pthread_mutex_lock(&l->mu);
    const int64_t now = mono_ms();
    if ((!l->last_ms || now - l->last_ms >= 1000 || memcmp(&m, &l->last, sizeof m) != 0) && post(l, &m, sizeof m)) {
        l->last = m;
        l->last_ms = now;
    }
    pthread_mutex_unlock(&l->mu);
}

int fpvos_osd_link_tick(fpvos_osd_link *l, int kbps, int quality) {
    const fpvos_osd_msg m = { .magic = FPVOS_OSD_MAGIC, .type = FPVOS_OSD_ALIVE, .kbps = kbps, .quality = quality };
    pthread_mutex_lock(&l->mu);
    if (l->last_ms && !post(l, &m, FPVOS_OSD_HEADER)) l->last_ms = 0; /* the UI restarted: begin again */
    const int on = l->last_ms != 0;
    pthread_mutex_unlock(&l->mu);
    return on;
}

static int post_short(fpvos_osd_link *l, uint32_t type, int first, int second) {
    const fpvos_osd_msg m = { .magic = FPVOS_OSD_MAGIC, .type = type, .kbps = first, .quality = second };
    pthread_mutex_lock(&l->mu);
    const int ok = post(l, &m, FPVOS_OSD_HEADER);
    pthread_mutex_unlock(&l->mu);
    return ok;
}

int fpvos_osd_link_say(fpvos_osd_link *l, int what, int value) { return post_short(l, FPVOS_OSD_SAY, what, value); }
int fpvos_osd_link_armed(fpvos_osd_link *l, int armed) { return post_short(l, FPVOS_OSD_ARMED, armed, 0); }
void fpvos_osd_link_beep(fpvos_osd_link *l, int tone) { (void)post_short(l, FPVOS_OSD_BEEP, tone, 0); }

void fpvos_osd_link_close(fpvos_osd_link *l) {
    const fpvos_osd_msg m = { .magic = FPVOS_OSD_MAGIC, .type = FPVOS_OSD_BYE };
    if (l->last_ms) (void)post(l, &m, FPVOS_OSD_HEADER);
    if (l->fd >= 0) close(l->fd);
    l->fd = -1;
    pthread_mutex_destroy(&l->mu);
}
