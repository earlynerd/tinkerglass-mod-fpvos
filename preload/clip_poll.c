/*
 * clip_poll.c — DJI's question for the last background clip (Goggles 3, fw 01.00.1600).
 *
 * While O4 background recording is idle, RecordManager::bgRecTask queries dji_media_server once a second
 * for its last clip (~5-7% across all 4 A55 cores). Caching the first answer while a session runs
 * eliminates that CPU load. From OpenOFDM (clip_poll.c), which has it from the Analog mod.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <pthread.h>
#include <stdint.h>
#include <string.h>
#include <time.h>

#include "fpvos_sym.h"
#include "osd.h"

#define CLIP_PARAM    600
#define CLIP_MASK     0x10u
#define CLIP_RECORDER 1u
#define CLIP_GAP_MS   10000

typedef int (*clip_get_t)(void *, void *);

static const tg_host *g_clip_host;
static struct {
    pthread_mutex_t mu;
    int known;
    void *handle;
    int64_t last;
    uint8_t answer[CLIP_PARAM];
} K = { .mu = PTHREAD_MUTEX_INITIALIZER };

static int clip_ask(clip_get_t real, void *handle, void *param, int64_t now)
{
    uint32_t head[2];
    const tg_host *H = __atomic_load_n(&g_clip_host, __ATOMIC_ACQUIRE);
    if (!H || !param) return real(handle, param);
    memcpy(head, param, sizeof head);
    if (head[0] != CLIP_MASK || head[1] != CLIP_RECORDER) return real(handle, param);

    const int active = stock_osd_in_session();
    pthread_mutex_lock(&K.mu);
    const int kept = active && K.known && K.handle == handle && now - K.last <= CLIP_GAP_MS;
    if (kept) { memcpy(param, K.answer, sizeof K.answer); K.last = now; }
    else K.known = 0;
    pthread_mutex_unlock(&K.mu);
    if (kept) return 0;

    const int r = real(handle, param);
    if (r || !active) return r;
    pthread_mutex_lock(&K.mu);
    memcpy(K.answer, param, sizeof K.answer);
    K.handle = handle; K.last = now; K.known = 1;
    pthread_mutex_unlock(&K.mu);
    TG_LOG(H, TG_INFO, "the last background clip: asked once, kept while fpvOS runs");
    return 0;
}

__attribute__((visibility("default")))
int media_recorder_get_param(void *handle, void *param)
{
    static clip_get_t found;
    clip_get_t real = __atomic_load_n(&found, __ATOMIC_ACQUIRE);
    struct timespec t;
    if (!real) {
        real = (clip_get_t)tg_sym_next("media_recorder_get_param", NULL);
        if (!real) return -1;
        __atomic_store_n(&found, real, __ATOMIC_RELEASE);
    }
    clock_gettime(CLOCK_MONOTONIC, &t);
    return clip_ask(real, handle, param, (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000);
}

void clip_poll_start(const tg_host *host)
{
    __atomic_store_n(&g_clip_host, host, __ATOMIC_RELEASE);
}
