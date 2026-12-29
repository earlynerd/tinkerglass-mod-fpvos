/*
 * beep.c — the goggles' buzzer for fpvOS's tones.
 *
 * fpvos_view names a tone over the OSD socket (osd_feed.c). A thread here plays it through DJI's BuzzerManager, as the
 * SDK's sounds mod does: nothing is opened or written that DJI's UI does not already, and its mute and lock still apply.
 * One tone waits at a time: a newer one replaces it, a click never replaces anything.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <pthread.h>
#include <unistd.h>

#include "fpvos_beep.h"
#include "fpvos_sym.h"
#include "osd.h"

typedef void *(*get_instance_fn)(void);
typedef int (*play_back_fn)(void *, int, int, int);

static get_instance_fn g_instance;
static play_back_fn g_play_back;
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_cv = PTHREAD_COND_INITIALIZER;
static int g_tone, g_on;

static void *beep_thread(void *arg) {
    (void)arg;
    for (;;) {
        pthread_mutex_lock(&g_mu);
        while (!g_tone) pthread_cond_wait(&g_cv, &g_mu);
        const fpvos_note *n = fpvos_tone_notes(g_tone);
        g_tone = 0;
        pthread_mutex_unlock(&g_mu);
        void *mgr = g_instance();
        for (; mgr && n->ms; n++) {
            if (n->duty) g_play_back(mgr, n->hz, n->duty, n->ms); /* blocks for the note */
            else usleep((useconds_t)n->ms * 1000u);
        }
    }
    return NULL;
}

void beep_play(int tone) {
    if (!g_on) return;
    pthread_mutex_lock(&g_mu);
    if (!g_tone || tone != FPVOS_TONE_CLICK) g_tone = tone;
    pthread_cond_signal(&g_cv);
    pthread_mutex_unlock(&g_mu);
}

int beep_start(const tg_host *host) {
    /* C++ members of DJI's BuzzerManager (libapp_util.so), by their mangled names */
    *(void **)&g_instance = tg_sym("_ZN13BuzzerManager11getInstanceEv");
    *(void **)&g_play_back = tg_sym("_ZN13BuzzerManager8playBackEiii");
    pthread_t t;
    if (!g_instance || !g_play_back || pthread_create(&t, NULL, beep_thread, NULL) != 0) {
        TG_LOG(host, TG_WARN, "no tones: DJI's buzzer is not there");
        return -1;
    }
    pthread_detach(t);
    g_on = 1;
    return 0;
}
