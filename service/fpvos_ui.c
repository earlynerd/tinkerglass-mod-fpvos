/*
 * fpvos_ui.c — Native fpvOS in-goggle HUD, Dynamic HUD, Menu, Stats, and buzzer runtime.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "fpvos_ui.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <sys/statvfs.h>
#include <time.h>
#include <unistd.h>
#ifdef __linux__
#include <linux/input.h>
#include <sys/sysinfo.h>
#endif

#include "fpvos_apply.h"
#include "fpvos_beep.h"
#include "fpvos_bind.h"
#include "fpvos_channels.h"
#include "fpvos_cpu_account.h"
#include "fpvos_hud.h"
#include "fpvos_layers.h"
#include "fpvos_menu.h"
#include "fpvos_motion.h"
#include "fpvos_picture.h"
#include "fpvos_rate.h"
#include "fpvos_region.h"
#include "fpvos_stats.h"
#include "fpvos_view_internal.h"
#include "open8030_dev.h"
#include "tg_contract.h"
#include "tg_fpvos_contract.h"

/* Provided by fpvos_session.c; declared here so fpvos_air_set.h is not pulled into this TU. */
int fpvos_run_file(char *out, size_t cap, const char *name);

#define UI_HUD_FRAME_US   100000u  /* at most 10 drawings a second for changing figures */
#define UI_HUD_SLOW_US    500000u  /* back off if drawing takes longer */
#define UI_APPLY_MAX_US   15000000u /* max "Applying..." hold before fade out */
#define UI_BAR_US         5000000u /* DJI quick bar idle hold */
#define UI_NO_PICTURE_US  1500000u /* idle screen covers video after this long without pictures */
#define UI_FADE_US        400000u  /* idle screen fade-out duration */

static uint64_t ui_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)(ts.tv_nsec / 1000);
}

struct fpvos_ui {
    fpvos_ui_config cfg;
    fpvos_video_out *vout;
    fpvos_hud       *hud;

    pthread_t        hud_thr;
    int              hud_thr_ok;
    int              hud_done;     /* __atomic */
    int              hud_on;       /* __atomic */

    pthread_mutex_t  menu_mu;
    fpvos_menu       menu;
    ar8030_air_report menu_air;
    fpvos_hud_data   hud_data;
    ar8030_osd_screen osd_screen;
    uint32_t         osd_seq;
    int              menu_linked;
    uint8_t          channel;
    int              channel_mode;
    int              strips_failed;
    int              bind_state;
    int              bind_s;
    int              fc_armed;
    int              armed_last;
    uint64_t         armed_us;
    int              no_buzzer;
    int              free_mb;
    uint32_t         ap_peer;
    uint64_t         last_video_us; /* __atomic */
    int              again;         /* __atomic: video restarting */
    uint64_t         again_us;      /* __atomic: when video restart began */
    uint32_t         again_from;    /* __atomic: decoded count before new video */
    int              picture_pct;   /* __atomic: target picture size 60..100 */
    int              searching;     /* __atomic: channel number or 0 */
    int              stop_req;      /* __atomic: BACK pressed on closed menu */
    int              pair_failed;   /* __atomic: passed to fpvos_ui_stop */
    int              rec_arm_file;  /* last written TG_FPVOS_ARMED_FILE state */
    uint64_t         osd_screens, osd_bad_screens, osd_bad_other;

    /* Dynamic HUD motion */
    pthread_mutex_t  motion_mu;
    fpvos_motion_in  motion_in;
    int              motion_on;    /* __atomic */
    int              motion_cam;   /* __atomic: 0=none, 1=upright, 2=rotated 180 */

    /* Stats page history */
    pthread_mutex_t  stats_mu;
    fpvos_stats      history;
    fpvos_stats_frame stats_link;
    uint32_t         skipped_seen;

    /* Cached FC telemetry timestamps */
    uint64_t         heard_us[5];
    uint64_t         flight_armed_us;
    uint64_t         rec_us;
    fpvos_hud_sag    sag;
};

/* Armed by what the flight controller draws, for a link that carries no MSP_STATUS: its OSD says DISARMED until it
 * arms. -1: that word has not been seen, so its absence says nothing. */
static int osd_armed(const ar8030_osd_screen *o) {
    static int seen;
    int words = 0;
    for (int r = 0; r < AR8030_OSD_ROWS; r++) {
        char line[AR8030_OSD_COLS + 1];
        for (int i = 0; i < AR8030_OSD_COLS; i++) line[i] = o->cell[r][i] ? (char)o->cell[r][i] : ' ';
        line[AR8030_OSD_COLS] = 0;
        if (strstr(line, "DISARMED") || strstr(line, "STATS") || strstr(line, "MENU")) return seen = 1, 0;
        words |= (int)(strspn(line, " ") < AR8030_OSD_COLS);
    }
    return seen && words ? 1 : -1;
}

/* menu_mu is held. */
static fpvos_menu_world ui_world(fpvos_ui *u) {
    static uint8_t ch[FPVOS_NCH];
    static uint16_t mhz[FPVOS_NCH];
    for (int i = 0; i < FPVOS_NCH; i++) ch[i] = (uint8_t)FPVOS_CH[i].index, mhz[i] = (uint16_t)FPVOS_CH[i].mhz;
    const ar8030_air_report *a = &u->menu_air;
    const fpvos_menu_world w = {
        .linked = u->menu_linked,
        .can_send = u->cfg.live_tx,
        .binding = u->bind_state == FPVOS_BIND_RUNNING && !u->menu_linked,
        .bind_s = u->bind_s,
        .bind_state = u->bind_state,
        .searching = __atomic_load_n(&u->searching, __ATOMIC_RELAXED),
        .armed = u->menu_linked && (u->fc_armed >= 0 ? u->fc_armed : a->low_setting == 1 && a->low_power == 0),
        .bind_armed = !u->menu_linked && u->armed_last && ui_now_us() - u->armed_us < 30000000u,
        .channel = u->channel,
        .channel_mode = u->channel_mode,
        .width_mhz = u->hud_data.width_mhz,
        .no_buzzer = u->no_buzzer,
        .recording = u->hud_data.rec_s >= 0,
        .folder = TG_FPVOS_CARD_MEDIA_DIR,
        .free_mb = u->free_mb,
        .channels = ch,
        .mhz = mhz,
        .channel_count = FPVOS_NCH,
        .air = a,
        .strips_failed = u->strips_failed,
    };
    return w;
}

static void ui_menu_save(fpvos_ui *u) {
    char path[384], tmp[400], text[1024];
    if (!u->cfg.session || !u->cfg.data_dir) return;
    const int n = fpvos_menu_save(&u->menu, text, sizeof text);
    if (n < 0) return;
    snprintf(path, sizeof path, "%s/hud.conf", u->cfg.data_dir);
    snprintf(tmp, sizeof tmp, "%s.new", path);
    FILE *f = fopen(tmp, "we");
    if (!f) return;
    const int ok = fwrite(text, 1u, (size_t)n, f) == (size_t)n;
    if (fclose(f) != 0 || !ok || rename(tmp, path) != 0) printf("join: menu: the settings were not saved\n");
}

static void ui_sync_rec_arm_file(fpvos_ui *u, int on) {
    if (!u->cfg.session || on == u->rec_arm_file) return;
    char path[320];
    if (fpvos_run_file(path, sizeof path, TG_FPVOS_ARMED_FILE) != 0) return;
    if (!on) {
        (void)unlink(path);
    } else if (access(path, F_OK) != 0) {
        FILE *f = fopen(path, "we");
        if (f) (void)fclose(f);
    }
    u->rec_arm_file = on;
}

/* The goggles' battery, percent charged, from dji_sys blackbox log. -1: not known. */
static int ui_goggles_battery(void) {
    static char buf[256 * 1024 + 1];
    FILE *f = fopen(TG_PATH_BLACKBOX_LOG, "re");
    if (!f) return -1;
    size_t got = 0;
    if (fseek(f, 0, SEEK_END) == 0) {
        const long n = ftell(f), take = n > (long)sizeof buf - 1 ? (long)sizeof buf - 1 : n;
        if (take > 0 && fseek(f, n - take, SEEK_SET) == 0) got = fread(buf, 1, (size_t)take, f);
    }
    fclose(f);
    for (size_t i = 0; i < got; i++)
        if (!buf[i]) buf[i] = ' ';
    while (got && buf[got - 1] != '\n') got--;
    buf[got] = 0;
    const char *last = NULL;
    for (const char *q = strstr(buf, "real_soc:"); q; q = strstr(q + 1, "real_soc:")) last = q;
    int v = 0;
    return last && sscanf(last, "real_soc:%d", &v) == 1 && v >= 0 && v <= 100 ? v : -1;
}

static int ui_goggles_temp(void) {
    int hottest = AR8030_NO_TEMP;
    for (int i = 0; i < 5; i++) {
        char path[128];
        snprintf(path, sizeof path, TG_FPVOS_SOC_TEMP_PATH, i);
        FILE *f = fopen(path, "re");
        if (!f) continue;
        int v = 0;
        if (fscanf(f, "%d", &v) == 1 && v > -40000 && v < 150000 && (hottest == AR8030_NO_TEMP || v / 1000 > hottest))
            hottest = v / 1000;
        fclose(f);
    }
    return hottest;
}

static int ui_card_room(void) {
    struct statvfs v;
    if (access(TG_FPVOS_CARD_MOUNT, F_OK) != 0 || statvfs(TG_FPVOS_CARD_MOUNT, &v) != 0) return -1;
    return (int)((uint64_t)v.f_bavail * v.f_frsize / (1024u * 1024u));
}

static void ui_zone(int zone) {
    static int applied = -1;
    if (zone == applied || zone >= fpvos_zone_count) return;
    applied = zone;
    if (zone >= 0) setenv("TZ", fpvos_zones[zone].posix, 1);
    else unsetenv("TZ");
    tzset();
}

static void ui_clock(int mode, int idle, char *out, size_t cap) {
    out[0] = 0;
    if (mode < 1 || mode > 4 || (mode < 3 && !idle)) return;
    const time_t now = time(NULL);
    struct tm t;
    if (!localtime_r(&now, &t)) return;
    if (mode & 1) snprintf(out, cap, "%d:%02d %s", t.tm_hour % 12 ? t.tm_hour % 12 : 12, t.tm_min, t.tm_hour < 12 ? "AM" : "PM");
    else snprintf(out, cap, "%02d:%02d", t.tm_hour, t.tm_min);
}

static void ui_debug_stats(int fps, char *out, size_t cap) {
    static unsigned long long was_busy, was_all;
    unsigned long long n[8] = { 0 }, all = 0;
    FILE *f = fopen("/proc/stat", "re");
    int cpu = -1;
    if (f) {
        if (fscanf(f, "cpu %llu %llu %llu %llu %llu %llu %llu %llu",
                   &n[0], &n[1], &n[2], &n[3], &n[4], &n[5], &n[6], &n[7]) >= 4) {
            for (int i = 0; i < 8; i++) all += n[i];
            const unsigned long long busy = all - n[3] - n[4];
            if (was_all && all > was_all && busy >= was_busy) cpu = (int)((busy - was_busy) * 100u / (all - was_all));
            was_busy = busy, was_all = all;
        }
        fclose(f);
    }
    long total = 0, available = 0;
    f = fopen("/proc/meminfo", "re");
    if (f) {
        char line[96];
        while (fgets(line, sizeof line, f)) {
            (void)sscanf(line, "MemTotal: %ld", &total);
            (void)sscanf(line, "MemAvailable: %ld", &available);
        }
        fclose(f);
    }
    int at = 0;
    if (cpu >= 0) at = snprintf(out, cap, "CPU %d%%   ", cpu);
    else out[0] = 0;
    if (total > 0 && at >= 0 && (size_t)at < cap)
        at += snprintf(out + at, cap - (size_t)at, "MEM %ld/%ld MB   ", (total - available) / 1024, total / 1024);
    if (fps >= 0 && at >= 0 && (size_t)at < cap) snprintf(out + at, cap - (size_t)at, "%d FPS", fps);
}

/* ---- Dynamic HUD double-buffered compositor + mover thread ---- */

typedef struct {
    pthread_mutex_t mu;
    fpvos_ui       *u;
    uint32_t       *out;
    uint32_t       *fixed[2], *pan[2];
    fpvos_ink       ink[2];
    fpvos_panels    panels[2];
    int             front;
    fpvos_composed  composed;
    fpvos_motion    motion;
    float           scale;
    int             live;
    int             ox, oy;
    int             done; /* __atomic */
    unsigned        moves;
    uint64_t        move_us;
} ui_screen;

static void *ui_screen_mover(void *ctx) {
    ui_screen *s = (ui_screen *)ctx;
    fpvos_ui *u = s->u;
    uint64_t next = ui_now_us();
    while (!__atomic_load_n(&s->done, __ATOMIC_ACQUIRE)) {
        next += FPVOS_MOTION_STEP_US;
        const uint64_t at = ui_now_us();
        if (next <= at) next = at + FPVOS_MOTION_STEP_US;
        usleep((useconds_t)(next - at));
        if (!__atomic_load_n(&u->motion_on, __ATOMIC_RELAXED)) continue;
        pthread_mutex_lock(&u->motion_mu);
        fpvos_motion_in in = u->motion_in;
        pthread_mutex_unlock(&u->motion_mu);
        pthread_mutex_lock(&s->mu);
        if (s->live && s->scale > 0.0f) {
            const uint64_t now = ui_now_us(), last = __atomic_load_n(&u->last_video_us, __ATOMIC_RELAXED);
            if (!last || (now > last && now - last > 400000u)) in.cam_us = in.fc_us = 0u;
            int ox, oy;
            fpvos_motion_step(&s->motion, &in, s->scale, now, &ox, &oy);
            if (ox != s->ox || oy != s->oy) {
                fpvos_ink dirty;
                s->ox = ox, s->oy = oy;
                fpvos_compose(&s->composed, s->out, &s->panels[s->front], s->fixed[s->front],
                              &s->ink[s->front], ox, oy, 0, &dirty);
                (void)fpvos_video_overlay_show_dirty(u->vout, s->out, &dirty);
                s->moves++, s->move_us += ui_now_us() - now;
            }
        }
        pthread_mutex_unlock(&s->mu);
    }
    return NULL;
}

static ui_screen *ui_screen_new(fpvos_ui *u) {
    const size_t bytes = (size_t)FPVOS_HUD_W * FPVOS_HUD_H * 4u;
    ui_screen *s = calloc(1, sizeof *s);
    if (!s) return NULL;
    s->u = u;
    s->out = calloc(1, bytes);
    s->fixed[0] = calloc(1, bytes);
    if (!s->out || !s->fixed[0]) {
        free(s->out);
        free(s->fixed[0]);
        free(s);
        return NULL;
    }
    pthread_mutex_init(&s->mu, NULL);
    return s;
}

/* Lazily allocate double-buffered fixed[1] + pan[0..1] (~28.7 MB) only while Dynamic HUD is active. */
static int ui_screen_set_dynamic(ui_screen *s, int want) {
    if (!s) return 0;
    if (want) {
        if (s->fixed[1] && s->pan[0] && s->pan[1]) return 1;
        const size_t fbytes = (size_t)FPVOS_HUD_W * FPVOS_HUD_H * 4u;
        const size_t pbytes = (size_t)FPVOS_PAN_STRIDE * (size_t)FPVOS_PAN_ROWS(FPVOS_HUD_H / 6) * 4u;
        uint32_t *f1 = calloc(1, fbytes);
        uint32_t *p0 = calloc(1, pbytes);
        uint32_t *p1 = calloc(1, pbytes);
        if (!f1 || !p0 || !p1) {
            free(f1), free(p0), free(p1);
            return 0;
        }
        pthread_mutex_lock(&s->mu);
        s->fixed[1] = f1;
        s->pan[0] = p0;
        s->pan[1] = p1;
        fpvos_ink_reset(&s->ink[1]);
        memset(&s->panels[0], 0, sizeof s->panels[0]);
        memset(&s->panels[1], 0, sizeof s->panels[1]);
        pthread_mutex_unlock(&s->mu);
        return 1;
    }
    if (!s->fixed[1] && !s->pan[0] && !s->pan[1]) return 0;
    pthread_mutex_lock(&s->mu);
    s->live = 0;
    s->scale = 0.0f;
    s->ox = s->oy = 0;
    if (s->front != 0 && s->fixed[1]) {
        uint32_t *tmp = s->fixed[0];
        s->fixed[0] = s->fixed[1];
        s->fixed[1] = tmp;
        s->ink[0] = s->ink[1];
        s->front = 0;
    }
    fpvos_ink_reset(&s->ink[1]);
    memset(&s->panels[0], 0, sizeof s->panels[0]);
    memset(&s->panels[1], 0, sizeof s->panels[1]);
    uint32_t *f1 = s->fixed[1], *p0 = s->pan[0], *p1 = s->pan[1];
    s->fixed[1] = s->pan[0] = s->pan[1] = NULL;
    pthread_mutex_unlock(&s->mu);
    free(f1), free(p0), free(p1);
    return 0;
}

static void ui_screen_free(ui_screen *s) {
    if (!s) return;
    pthread_mutex_destroy(&s->mu);
    free(s->out);
    for (int i = 0; i < 2; i++) free(s->fixed[i]), free(s->pan[i]);
    free(s);
}

static void *ui_hud_worker(void *ctx) {
    fpvos_ui *u = (fpvos_ui *)ctx;
    static const char *const dev[2] = { "/dev/input/" TG_KEY_OK_DEV, "/dev/input/" TG_KEY_UP_DEV };
    struct pollfd fd[2];
    for (int i = 0; i < 2; i++) fd[i] = (struct pollfd){ .fd = open(dev[i], O_RDONLY | O_NONBLOCK | O_CLOEXEC), .events = POLLIN };
    if (fd[0].fd < 0 || fd[1].fd < 0) printf("join: hud: the buttons cannot be read: no menu\n");
    const int keys_ok = fd[0].fd >= 0 && fd[1].fd >= 0;
    char busy[320];
    snprintf(busy, sizeof busy, "%s/%s", fpvos_run_root(), TG_FILE_UI_BUSY);
    const size_t bytes = (size_t)FPVOS_HUD_W * FPVOS_HUD_H * 4u;
    int picture_pct = u->cfg.picture_size > 0 && u->cfg.picture_size < 100 ? u->cfg.picture_size : 100;
    uint32_t *small = picture_pct < 100 ? malloc(bytes) : NULL;
    if (picture_pct < 100 && !small) picture_pct = 100;
    uint64_t apply_seen = 0u, applied_at = 0u;
    int applying = 0;

    ui_screen *sc = ui_screen_new(u);
    pthread_t mover;
    const int moving_thr = sc && pthread_create(&mover, NULL, ui_screen_mover, sc) == 0;
    uint32_t *const px = sc ? sc->out : NULL;
    int shown_small = 0;
    unsigned draws = 0u, shows = 0u;
    uint64_t draw_us = 0u, draw_max = 0u, show_us = 0u, said_at = 0u;
    uint64_t frame_us = UI_HUD_FRAME_US;

    static struct {
        fpvos_menu menu;
        fpvos_hud_data data;
        ar8030_air_report air;
        int linked, can_send, binding, armed, channel, dji, searching;
        unsigned veil, dim;
        uint32_t osd_seq;
        char clock[12], stats[80];
        int bound, bind_s, bind_state;
        uint32_t peer;
    } was, is, hud_is;
    memset(&was, 0, sizeof was);
    static fpvos_menu was_menu;
    memset(&was_menu, 0, sizeof was_menu);

    int stats_up = 0, drawn = 0, bar_busy = 0, move_us = 0;
    uint64_t drawn_at = 0u, linked_at = 0u, temp_at = 0u, bar_until = 0u;
    static ar8030_osd_screen osd;
    fpvos_beep_state beeps;
    memset(&beeps, 0, sizeof beeps);
    int tune = !getenv("FPVOS_RESTARTED");
    char path[320];
    if (fpvos_run_file(path, sizeof path, TG_FPVOS_NO_BUZZER_FILE) == 0) u->no_buzzer = access(path, F_OK) == 0;
    int temp = AR8030_NO_TEMP, pct = -1, room = -1;
    char stats[80] = "", rec_why[16] = "";
    uint64_t rec_why_us = 0u, lock_us = 0u, locked_us = 0u, stats_at = 0u, picture_at = 0u;
    int was_bind = FPVOS_BIND_IDLE;

    while (sc && !__atomic_load_n(&u->hud_done, __ATOMIC_ACQUIRE)) {
        int wait_ms = 100;
        if (move_us && move_us < 100000) {
            const int64_t left = (int64_t)(drawn_at + (uint64_t)move_us) - (int64_t)ui_now_us();
            wait_ms = left > 0 ? (int)(left / 1000) : 0;
        }
        if (poll(fd, 2, wait_ms) < 0) usleep(100000);
        const int ui_busy = access(busy, F_OK) == 0;
        const uint64_t now = ui_now_us();
        if (!temp_at || now - temp_at >= 5000000u)
            pct = ui_goggles_battery(), temp = ui_goggles_temp(), room = ui_card_room(), temp_at = now;

        pthread_mutex_lock(&u->menu_mu);
        u->free_mb = room;
        const fpvos_menu_world w = ui_world(u);
#ifdef __linux__
        for (int i = 0; i < 2; i++) {
            struct input_event e;
            while (fd[i].fd >= 0 && read(fd[i].fd, &e, sizeof e) == (ssize_t)sizeof e) {
                if (!keys_ok || e.type != EV_KEY || (e.value != 1 && e.value != 2)) continue;
                if (ui_busy || bar_until) {
                    if (bar_until) bar_until = e.code == TG_KEY_BACK_CODE && !ui_busy ? 0u : now + UI_BAR_US;
                    continue;
                }
                if (e.code == TG_KEY_DOWN_CODE && e.value == 1 && u->menu.stage == FPVOS_MENU_CLOSED) {
                    bar_until = now + UI_BAR_US;
                    bar_busy = 0;
                    continue;
                }
                const int k = e.code == TG_KEY_UP_CODE ? FPVOS_KEY_UP
                            : e.code == TG_KEY_DOWN_CODE ? FPVOS_KEY_DOWN
                            : e.code == TG_KEY_LEFT_CODE ? FPVOS_KEY_LEFT
                            : e.code == TG_KEY_RIGHT_CODE ? FPVOS_KEY_RIGHT
                            : e.code == TG_KEY_OK_CODE && e.value == 1 ? FPVOS_KEY_OK
                            : e.code == TG_KEY_BACK_CODE && e.value == 1 ? FPVOS_KEY_BACK : -1;
                if (k < 0) continue;
                if (k == FPVOS_KEY_BACK && u->menu.stage == FPVOS_MENU_CLOSED && !w.armed) {
                    printf("join: hud: BACK: leaving\n");
                    __atomic_store_n(&u->stop_req, 1, __ATOMIC_RELEASE);
                    continue;
                }
                fpvos_menu_key(&u->menu, &w, k);
                if (u->menu.want[FPVOS_SET_ALERT_KEY] == 1 && u->cfg.osd_link)
                    fpvos_osd_link_beep(u->cfg.osd_link, FPVOS_TONE_CLICK);
            }
        }
#endif
        if (ui_busy && bar_until) bar_busy = 1;
        if (!ui_busy && (bar_busy || now >= bar_until)) bar_until = 0u, bar_busy = 0;
        const int dji = ui_busy || bar_until;
        if (dji) fpvos_menu_close(&u->menu, &w);

        memset(&is, 0, sizeof is);
        memcpy(&is.menu, &u->menu, sizeof is.menu);
        memcpy(&is.data, &u->hud_data, sizeof is.data);
        is.data.goggles_temp_c = temp;
        is.data.goggles_pct = pct;

        const uint64_t last = __atomic_load_n(&u->last_video_us, __ATOMIC_RELAXED);
        if (!w.linked) linked_at = 0u;
        else if (!linked_at) linked_at = now;
        is.data.frozen = linked_at && last >= linked_at && now > last && now - last > 400000u;
        memcpy(&is.air, &u->menu_air, sizeof is.air);

        /* Seamless video restart: last picture stays dimmed with "Applying..." until the first new frame arrives. */
        const uint64_t asked = __atomic_load_n(&u->again_us, __ATOMIC_RELAXED);
        if (asked != apply_seen) apply_seen = asked, applying = picture_at != 0u, applied_at = 0u;
        if (applying && !__atomic_load_n(&u->again, __ATOMIC_ACQUIRE)) {
            uint32_t decoded = 0u;
            fpvos_video_stats(u->vout, &decoded, NULL, NULL, NULL);
            if (decoded != __atomic_load_n(&u->again_from, __ATOMIC_RELAXED)) applying = 0, applied_at = now;
        }
        if (applying && now > asked && now - asked > UI_APPLY_MAX_US) applying = 0, applied_at = now;
        is.dim = fpvos_apply_dim(applying, asked, applied_at, now);
        if (!is.dim && !applying) applied_at = 0u;
        if (applying) is.data.frozen = 0;
        const int pct_want = __atomic_load_n(&u->picture_pct, __ATOMIC_RELAXED);
        const int size_now = pct_want > 0 && pct_want < 100 ? pct_want : 100;
        const int resized = !applying && size_now != picture_pct;
        if (resized) picture_pct = size_now;
        if (picture_pct < 100 && !small && !(small = malloc(bytes))) picture_pct = 100;
        const int shrunk = picture_pct < 100;

        const int picture = applying || (last && (is.menu.want[FPVOS_SET_NO_SIGNAL] == 1 || now < last || now - last < UI_NO_PICTURE_US));
        if (!picture) picture_at = 0u;
        else if (!picture_at) picture_at = now;
        const uint64_t shown = picture ? now - picture_at : 0u;
        is.veil = !picture ? 255u : shown < UI_FADE_US ? (unsigned)(255u - 255u * shown / UI_FADE_US) : 0u;
        is.searching = w.searching;

        is.bind_s = w.bind_s;
        is.bind_state = w.bind_state;
        is.bound = w.bind_state == FPVOS_BIND_OK;
        is.peer = is.bound ? u->ap_peer : 0u;

        const int32_t *on = u->menu.want;
        is.data.pack_volts = on[FPVOS_SET_VOLTS] == 1;
        is.data.debug = on[FPVOS_SET_DEBUG] == 1;
        cpu_account_run(is.data.debug);
        is.data.menu_awake = is.menu.stage != FPVOS_MENU_CLOSED;
        is.data.menu = (uint8_t)(is.menu.stage == FPVOS_MENU_CLOSED ? FPVOS_HUD_MENU_SHUT
                                 : is.menu.stage == FPVOS_MENU_PICK ? FPVOS_HUD_MENU_PICKING
                                 : FPVOS_HUD_MENU_UNFOLDED);
        is.data.menu_side = (uint8_t)is.menu.side;
        is.data.camera_off = w.linked && u->menu_air.camera_off == 1;
        is.data.rec_stream = 0; /* DJI screen recorder only */
        is.data.quiet_alert = !(on[FPVOS_SET_ALERT_AIR] & 2);
        is.data.quiet_rec = !(on[FPVOS_SET_ALERT_REC] & 2);
        is.data.quiet_edge = !on[FPVOS_SET_ALERT_LINK];
        ui_zone(on[FPVOS_SET_ZONE] < 0 ? -1 : (int)on[FPVOS_SET_ZONE]);
        ui_clock((int)on[FPVOS_SET_CLOCK], is.veil == 255u, is.clock, sizeof is.clock);
        if (on[FPVOS_SET_DEBUG] != 1) stats[0] = 0, stats_at = 0u;
        else if (!stats_at || now - stats_at >= 1000000u) ui_debug_stats(is.data.fps, stats, sizeof stats), stats_at = now;
        memcpy(is.stats, stats, sizeof is.stats);

        const fpvos_beep_on allow = {
            .air_batt = on[FPVOS_SET_ALERT_AIR] & 1,
            .goggles_batt = on[FPVOS_SET_ALERT_GOGGLES] == 1,
            .recording = on[FPVOS_SET_ALERT_REC] & 1,
            .keys = on[FPVOS_SET_ALERT_KEY] == 1,
            .pairing = on[FPVOS_SET_ALERT_PAIR] == 1,
            .startup = on[FPVOS_SET_ALERT_START] == 1,
        };
        const fpvos_beep_in heard = {
            .recording = is.data.rec_s >= 0,
            .binding = w.binding || (is.bound && !w.linked),
            .linked = w.linked,
            .air_batt = w.linked && !is.data.fc_stale ? is.data.batt_alert : 0,
            .goggles_pct = pct,
        };
        int tones[4];
        const int due = fpvos_beep_step(&beeps, &allow, &heard, now, tones);
        if (tune && allow.startup && u->cfg.osd_link) fpvos_osd_link_beep(u->cfg.osd_link, FPVOS_TONE_STARTUP);
        tune = 0;
        if (w.bind_state == FPVOS_BIND_FAILED && was_bind != FPVOS_BIND_FAILED && allow.pairing && u->cfg.osd_link)
            fpvos_osd_link_beep(u->cfg.osd_link, FPVOS_TONE_FAIL);
        was_bind = w.bind_state;
        for (int i = 0; i < due; i++)
            if (u->cfg.osd_link) fpvos_osd_link_beep(u->cfg.osd_link, tones[i]);
        if (fpvos_run_file(path, sizeof path, TG_FPVOS_REC_FAILED_FILE) == 0 && unlink(path) == 0) {
            snprintf(rec_why, sizeof rec_why, "REC FAILED");
            rec_why_us = now;
            if (allow.recording && u->cfg.osd_link) fpvos_osd_link_beep(u->cfg.osd_link, FPVOS_TONE_FAIL);
        }
        if (rec_why[0] && (now - rec_why_us >= 5000000u || is.data.rec_s >= 0)) rec_why[0] = 0;
        memcpy(is.data.rec_why, rec_why, sizeof is.data.rec_why);
        memcpy(&osd, &u->osd_screen, sizeof osd);
        is.osd_seq = u->osd_seq, is.dji = dji;
        is.linked = w.linked, is.can_send = w.can_send, is.binding = w.binding;
        is.armed = w.armed | w.bind_armed << 1, is.channel = w.channel;
        const uint64_t osd_cnt = u->osd_screens, osd_bad = u->osd_bad_screens, osd_other = u->osd_bad_other;
        pthread_mutex_unlock(&u->menu_mu);

        const int open = is.menu.stage != FPVOS_MENU_CLOSED;
        fpvos_video_claim_keys(u->vout, dji || !keys_ok ? FPVOS_KEYS_NONE : open ? FPVOS_KEYS_MENU : FPVOS_KEYS_OK);
        fpvos_video_show_ui(u->vout, dji ? FPVOS_UI_SHOWN : FPVOS_UI_UNSEEN);

        /* Stats page */
        if (is.menu.stats_open && !dji) {
            static fpvos_stats_view view, figures;
            static uint64_t built_at, figures_at;
            static int drawn_boxed, window = -1, drawn_theme = -1;
            const int theme = (int)is.menu.want[FPVOS_SET_THEME], w_i = is.menu.stats_window;
            int fresh = 0;
            if (window != w_i || !stats_up || now - built_at >= fpvos_stats_period_us(w_i)) {
                pthread_mutex_lock(&u->stats_mu);
                fpvos_stats_build(&u->history, ui_now_us(), fpvos_stats_window_s(w_i),
                                  is.air.fps ? 1000.0f / (float)is.air.fps : 0.0f, &view);
                pthread_mutex_unlock(&u->stats_mu);
                double cam, cam_s, scr, scr_s;
                fpvos_video_rates(u->vout, &cam, &cam_s, &scr, &scr_s);
                view.screen_w = 1920, view.screen_h = 1080;
                view.screen_mode_hz = TG_S2DSP_BOARD_N3 ? 60 : 100;
                view.screen_hz = (float)scr;
                view.refresh_ms = scr > 0 ? (float)(1000.0 / scr) : 1000.0f / (float)view.screen_mode_hz;
                view.vrx_temp_c = temp == AR8030_NO_TEMP ? -1 : temp;
                view.vtx_temp_c = is.air.temp_c == AR8030_NO_TEMP ? -1 : is.air.temp_c;
                view.video_h = is.data.pic_h;
                if (window != w_i || !stats_up || now - figures_at >= 500000u) figures = view, figures_at = now;
                built_at = now, window = w_i, fresh = 1;
            }
            move_us = 100000;
            const int boxed = fpvos_video_slot(u->vout, 1, 1310, 28);
            if (!fresh && theme == drawn_theme && boxed == drawn_boxed) continue;
            drawn_boxed = boxed;
            pthread_mutex_lock(&sc->mu);
            sc->live = 0;
            fpvos_ink_full(&sc->composed.ink);
            fpvos_ink_full(&sc->composed.panels);
            pthread_mutex_unlock(&sc->mu);
            fpvos_stats_page(u->hud, px, theme, &view, &figures, fpvos_stats_window_s(w_i));
            if (!boxed) fpvos_hud_box(px, 1310, 28, 1310 + FPVOS_SLOT_W, 28 + FPVOS_SLOT_H, 0x0f111au, 1.0f);
            pthread_mutex_lock(&sc->mu);
            (void)fpvos_video_overlay_show(u->vout, px);
            pthread_mutex_unlock(&sc->mu);
            shown_small = 0;
            drawn_theme = theme, drawn_at = now, stats_up = 1;
            continue;
        }
        if (stats_up) (void)fpvos_video_slot(u->vout, 0, 0, 0), drawn = 0, stats_up = 0, move_us = 0;

        const int moving = move_us && now - drawn_at >= (uint64_t)move_us;
        memcpy(&hud_is, &is, sizeof hud_is);
        memset(&hud_is.menu, 0, sizeof hud_is.menu);
        memcpy(hud_is.menu.want, is.menu.want, sizeof hud_is.menu.want);
        const int urgent = !drawn || resized || is.dim != was.dim || is.dji != was.dji || is.data.menu != was.data.menu ||
                           is.data.menu_side != was.data.menu_side ||
                           memcmp(hud_is.menu.want, was.menu.want, sizeof was.menu.want);
        const int redraw = urgent || moving || (now - drawn_at >= frame_us && memcmp(&hud_is, &was, sizeof was));
        if (!redraw && !memcmp(&is.menu, &was_menu, sizeof was_menu)) continue;
        memcpy(&was_menu, &is.menu, sizeof was_menu);

        const uint64_t began = ui_now_us();
        fpvos_menu_world world = w;
        world.air = &is.air;
        const int theme = (int)is.menu.want[FPVOS_SET_THEME];
        const int dyn_ready = ui_screen_set_dynamic(sc, is.menu.want[FPVOS_SET_DYNAMIC] > 0);
        if (redraw) {
            memcpy(&was, &hud_is, sizeof was);
            move_us = 0;
            const int hud = is.menu.want[FPVOS_SET_HUD] && !dji;
            is.data.style = is.menu.want[FPVOS_SET_HUD] >= 2 ? (uint8_t)(is.menu.want[FPVOS_SET_HUD] - 1) : 0;
            fpvos_hud_place(u->hud, (int)is.menu.want[FPVOS_SET_HUD_UP],
                            (int)is.menu.want[FPVOS_SET_HUD_INSET], (int)is.menu.want[FPVOS_SET_HUD_SCALE]);
            is.data.menu_only = !hud;
            const int layered = dyn_ready && !dji && !shrunk && !is.veil && !is.dim;
            const int back = dyn_ready ? (sc->front ^ 1) : 0;
            uint32_t *const draw = sc->fixed[back];
            fpvos_ink_clear(draw, &sc->ink[back]);
            fpvos_hud_layered(u->hud, layered ? 2 : 0);
            if (!dji) move_us = fpvos_hud_draw(u->hud, draw, &is.data, theme, now);
            if (is.menu.want[FPVOS_SET_OSD] && w.linked)
                fpvos_hud_osd(hud ? u->hud : NULL, u->hud, is.menu.want[FPVOS_SET_OSD], draw, &osd);
            if (is.dim && !is.veil) fpvos_hud_dim(u->hud, draw, theme, is.dim, applying && !dji ? "Applying..." : "");
            if ((applying || is.dim) && (!move_us || move_us > 33000)) move_us = 33000;
            if (is.veil && !dji) {
                char number[16] = "";
                if (is.searching) snprintf(number, sizeof number, "CH %d", is.searching);
                const int side = is.menu.stage == FPVOS_MENU_BROWSE || is.menu.stage == FPVOS_MENU_EDIT ? is.menu.side : -1;
                const int ready = !is.binding && !is.searching && !is.linked;
                const char *head = is.searching ? "Searching " : ready ? "HD " : "";
                const char *tail = is.searching ? number : ready ? "Ready" : "";
                if (is.binding || is.bind_state > FPVOS_BIND_RUNNING) head = "", tail = "";
                fpvos_hud_backdrop(u->hud, draw, theme, is.veil, side, head, tail);
            }
            if (is.veil && is.veil < 255u && (!move_us || move_us > 33000)) move_us = 33000;
            const int unfound = is.bind_state == FPVOS_BIND_FAILED;
            if ((is.binding || is.bound || unfound) && !dji) {
                char head[24] = "BOUND", sub[80] = "Push the bind button on the air unit";
                if (unfound) {
                    snprintf(head, sizeof head, "NO AIR UNIT FOUND");
                } else if (is.binding) {
                    snprintf(head, sizeof head, "BINDING   %ds", is.bind_s);
                    snprintf(sub, sizeof sub, "Push the bind button on the air unit  -  bind again to cancel");
                }
                if (!lock_us) lock_us = now;
                if (!is.bound) locked_us = 0u;
                else if (!locked_us) locked_us = now;
                if (is.bound) {
                    if (is.peer) snprintf(sub, sizeof sub, "%02X:%02X:%02X:%02X   saved",
                                          (unsigned)(is.peer >> 24), (unsigned)(is.peer >> 16 & 255u),
                                          (unsigned)(is.peer >> 8 & 255u), (unsigned)(is.peer & 255u));
                    else snprintf(sub, sizeof sub, "saved");
                }
                fpvos_hud_lock(u->hud, draw, theme, (float)(now - lock_us) / 1e6f,
                               locked_us ? (float)(now - locked_us) / 1e6f : -1.0f,
                               head, sub);
                if (!move_us || move_us > 33000) move_us = 33000;
            } else {
                lock_us = locked_us = 0u;
            }
            if (is.menu.want[FPVOS_SET_CROSSHAIR] == 1 && !dji && !is.veil) fpvos_hud_crosshair(draw);
            if (!dji) fpvos_hud_corner(u->hud, draw, theme, is.clock, is.stats);
            fpvos_ink_scan(&sc->ink[back], draw);
            if (layered) fpvos_hud_panels(u->hud, sc->pan[back], &sc->panels[back]);
            else memset(&sc->panels[back], 0, sizeof sc->panels[back]);
            drawn_at = now;
            const uint64_t took = ui_now_us() - began;
            draws++, draw_us += took;
            if (took > draw_max) draw_max = took;
            frame_us = took * 5u / 2u;
            if (frame_us < UI_HUD_FRAME_US) frame_us = UI_HUD_FRAME_US;
            if (frame_us > UI_HUD_SLOW_US) frame_us = UI_HUD_SLOW_US;
        }

        const uint64_t composing = ui_now_us();
        const float scale = dyn_ready ? 0.5f * (float)(is.menu.want[FPVOS_SET_DYNAMIC] == 3 ? 6 : is.menu.want[FPVOS_SET_DYNAMIC]) : 0.0f;
        __atomic_store_n(&u->motion_on, scale > 0.0f, __ATOMIC_RELAXED);
        __atomic_store_n(&u->motion_cam, is.air.features & AR8030_FEAT_CAM_IMU ? (is.air.angle ? 2 : 1) : 0, __ATOMIC_RELAXED);

        pthread_mutex_lock(&sc->mu);
        if (redraw) sc->front = dyn_ready ? (sc->front ^ 1) : 0;
        const int still = is.menu.stage != FPVOS_MENU_CLOSED || dji || scale <= 0.0f || shrunk || is.dim ||
                          !(sc->panels[sc->front].on[0] || sc->panels[sc->front].on[1]);
        sc->scale = scale;
        if (still) sc->ox = sc->oy = 0, memset(&sc->motion, 0, sizeof sc->motion);
        fpvos_ink dirty;
        fpvos_compose(&sc->composed, px, &sc->panels[sc->front], sc->fixed[sc->front],
                      &sc->ink[sc->front], sc->ox, sc->oy, 1, &dirty);
        sc->live = !still;
        if (!dji && is.menu.stage != FPVOS_MENU_CLOSED) {
            fpvos_hud_menu(u->hud, px, &is.menu, &world, theme);
            fpvos_ink_scan(&sc->composed.ink, px);
            fpvos_ink_or(&dirty, &sc->composed.ink);
        }
        int gave;
        if (shrunk) {
            fpvos_picture_shrink(small, px, FPVOS_HUD_W, FPVOS_HUD_H, picture_pct);
            gave = fpvos_video_overlay_show(u->vout, small);
            shown_small = 1;
        } else {
            gave = shown_small ? fpvos_video_overlay_show(u->vout, px)
                               : fpvos_video_overlay_show_dirty(u->vout, px, &dirty);
            shown_small = 0;
        }
        const unsigned moves = sc->moves;
        const uint64_t moved_us = sc->move_us;
        const int say = !said_at || now - said_at >= 10000000u;
        if (say) sc->moves = 0u, sc->move_us = 0u;
        pthread_mutex_unlock(&sc->mu);

        shows++, show_us += ui_now_us() - composing;
        if (gave != 0 && !drawn) {
            printf("join: hud: the screen layer takes no picture\n");
            __atomic_store_n(&u->hud_on, 0, __ATOMIC_RELEASE);
            fpvos_video_show_ui(u->vout, FPVOS_UI_SHOWN);
            break;
        }
        drawn = 1;
        if (say) {
            pthread_mutex_lock(&u->motion_mu);
            const unsigned cam_n = u->motion_in.cam_n, fc_n = u->motion_in.fc_n;
            pthread_mutex_unlock(&u->motion_mu);
            printf("join: hud: drawn %u times, %u ms each (%u at most); shown %u times, %u ms each",
                   draws, (unsigned)(draws ? draw_us / draws / 1000u : 0u), (unsigned)(draw_max / 1000u),
                   shows, (unsigned)(shows ? show_us / shows / 1000u : 0u));
            if (scale > 0.0f)
                printf("; panels moved %u times, %u ms each; IMU messages: camera %u, flight controller %u",
                       moves, (unsigned)(moves ? moved_us / moves / 1000u : 0u), cam_n, fc_n);
            printf("; OSD screens %u, damaged %u, other damaged messages %u\n",
                   (unsigned)osd_cnt, (unsigned)osd_bad, (unsigned)osd_other);
            draws = shows = 0u, draw_us = draw_max = show_us = 0u, said_at = now;
        }
    }

    pthread_mutex_lock(&u->menu_mu);
    const int failed = u->cfg.pairing && __atomic_load_n(&u->pair_failed, __ATOMIC_RELAXED) &&
                       u->menu.want[FPVOS_SET_ALERT_PAIR] == 1;
    pthread_mutex_unlock(&u->menu_mu);
    if (failed && u->cfg.osd_link) fpvos_osd_link_beep(u->cfg.osd_link, FPVOS_TONE_FAIL);
    if (stats_up) (void)fpvos_video_slot(u->vout, 0, 0, 0);
    fpvos_video_claim_keys(u->vout, FPVOS_KEYS_NONE);
    if (moving_thr) {
        __atomic_store_n(&sc->done, 1, __ATOMIC_RELEASE);
        pthread_join(mover, NULL);
    }
    ui_screen_free(sc);
    free(small);
    for (int i = 0; i < 2; i++)
        if (fd[i].fd >= 0) close(fd[i].fd);
    return NULL;
}

/* ---- public API ---- */

fpvos_ui *fpvos_ui_create(const fpvos_ui_config *cfg) {
    if (!cfg) return NULL;
    fpvos_ui *u = calloc(1, sizeof *u);
    if (!u) return NULL;
    u->cfg = *cfg;
    u->channel = cfg->channel;
    u->channel_mode = FPVOS_CH_FIXED;
    u->bind_state = cfg->pairing ? FPVOS_BIND_RUNNING : FPVOS_BIND_IDLE;
    u->picture_pct = cfg->picture_size > 0 ? cfg->picture_size : 100;
    u->fc_armed = -1;
    u->free_mb = -1;
    u->rec_arm_file = -1;
    pthread_mutex_init(&u->menu_mu, NULL);
    pthread_mutex_init(&u->motion_mu, NULL);
    pthread_mutex_init(&u->stats_mu, NULL);
    fpvos_menu_init(&u->menu);
    u->menu.source_default = 1; /* DJI screen recorder */
    u->menu_air.temp_c = AR8030_NO_TEMP;
    u->menu_air.low_power = u->menu_air.camera_off = u->menu_air.low_setting = -1;
    u->hud_data = fpvos_hud_none();
    u->hud_data.channel = cfg->channel;
    u->hud_data.width_mhz = 5;

    if (cfg->session && cfg->data_dir) {
        char path[384], text[1024];
        snprintf(path, sizeof path, "%s/hud.conf", cfg->data_dir);
        FILE *f = fopen(path, "re");
        if (f) {
            text[fread(text, 1u, sizeof text - 1u, f)] = 0;
            fclose(f);
            fpvos_menu_load(&u->menu, text);
        }
        /* Keep DVR Source pinned to screen recorder since streamrec is not compiled in */
        u->menu.want[FPVOS_SET_SOURCE] = 1;
        ui_sync_rec_arm_file(u, u->menu.want[FPVOS_SET_REC_ARM] == 1);
    }
    return u;
}

int fpvos_ui_start(fpvos_ui *u, fpvos_video_out *vout) {
    if (!u || !vout || !u->cfg.session) return 0;
    const char *off = getenv("FPVOS_HUD");
    if (off && !strcmp(off, "0")) return 0;
    char dir[384];
    if (fpvos_asset_dir("hud_small.tgf", dir, sizeof dir) != 0 || !(u->hud = fpvos_hud_open(dir))) {
        printf("join: hud: no fonts: no HUD\n");
        return 0;
    }
    FILE *lf = fopen(TG_FPVOS_HUD_LAYOUT_FILE, "r");
    if (lf) {
        char text[2048];
        text[fread(text, 1, sizeof text - 1, lf)] = 0;
        fclose(lf);
        fpvos_hud_layout(u->hud, text);
    }
    int layer = fpvos_video_overlay_open(vout);
    for (int i = 0; layer != 0 && i < 10; i++) {
        usleep(100000);
        layer = fpvos_video_overlay_open(vout);
    }
    if (layer != 0) {
        printf("join: hud: no screen layer: no HUD\n");
        fpvos_hud_close(u->hud);
        u->hud = NULL;
        return 0;
    }
    u->vout = vout;
    __atomic_store_n(&u->hud_on, 1, __ATOMIC_RELEASE);
    if (pthread_create(&u->hud_thr, NULL, ui_hud_worker, u) != 0) {
        __atomic_store_n(&u->hud_on, 0, __ATOMIC_RELEASE);
        fpvos_hud_close(u->hud);
        u->hud = NULL;
        return 0;
    }
    u->hud_thr_ok = 1;
    fpvos_video_show_ui(vout, FPVOS_UI_UNSEEN);
    return 1;
}

int fpvos_ui_active(const fpvos_ui *u) {
    return u ? __atomic_load_n(&u->hud_on, __ATOMIC_ACQUIRE) : 0;
}

void fpvos_ui_on_osd(fpvos_ui *u, const ar8030_osd_screen *s) {
    static const ar8030_osd_screen empty;
    if (!u || !s) return;
    if (!u->osd_seq) printf("join: osd: the first screen from the air unit\n");
    if (__atomic_load_n(&u->hud_on, __ATOMIC_ACQUIRE)) {
        pthread_mutex_lock(&u->menu_mu);
        u->osd_screen = *s;
        u->osd_seq++;
        pthread_mutex_unlock(&u->menu_mu);
        return;
    }
    u->osd_seq = 1;
    if (u->cfg.osd_link) {
        const int want = __atomic_load_n(&u->menu.want[FPVOS_SET_OSD], __ATOMIC_RELAXED);
        fpvos_osd_link_screen(u->cfg.osd_link, want ? s : &empty);
    }
}

void fpvos_ui_on_msp(fpvos_ui *u, uint16_t cmd, const uint8_t *payload, size_t len) {
    if (!u || (cmd != 2u && cmd != 102u)) return; /* MSP_FC_VARIANT, MSP_RAW_IMU */
    pthread_mutex_lock(&u->motion_mu);
    if (cmd == 2u) fpvos_motion_variant(&u->motion_in, payload, len);
    else fpvos_motion_raw_imu(&u->motion_in, payload, len, ui_now_us());
    pthread_mutex_unlock(&u->motion_mu);
}

void fpvos_ui_on_au(fpvos_ui *u, const uint8_t *annexb, size_t len, uint64_t now_us) {
    if (!u) return;
    __atomic_store_n(&u->last_video_us, now_us, __ATOMIC_RELAXED);
    const int cam = __atomic_load_n(&u->motion_cam, __ATOMIC_RELAXED);
    if (!cam || !__atomic_load_n(&u->motion_on, __ATOMIC_RELAXED)) return;
    fpvos_motion_in got;
    memset(&got, 0, sizeof got);
    fpvos_motion_picture(&got, annexb, len, cam == 2, now_us);
    if (!got.cam_n) return;
    pthread_mutex_lock(&u->motion_mu);
    u->motion_in.cam[0] = got.cam[0], u->motion_in.cam[1] = got.cam[1], u->motion_in.cam_us = now_us;
    u->motion_in.cam_n++;
    pthread_mutex_unlock(&u->motion_mu);
}

void fpvos_ui_on_frame_shown(fpvos_ui *u, uint64_t pts_us, uint32_t dec_us, uint32_t panel_us,
                             const fpvos_lat_one *one, uint32_t lost, uint32_t skipped_total) {
    if (!u || !one) return;
    pthread_mutex_lock(&u->menu_mu);
    fpvos_stats_frame f = u->stats_link;
    pthread_mutex_unlock(&u->menu_mu);
    pthread_mutex_lock(&u->stats_mu);
    const uint32_t newly = skipped_total > u->skipped_seen ? skipped_total - u->skipped_seen : 0u;
    u->skipped_seen = skipped_total;
    f.t_us = pts_us + dec_us + panel_us;
    f.cap_us = one->capture;
    f.key = one->keyframe != 0;
    f.lost = lost;
    for (int k = 0; k < FPVOS_STATS_STAGES; k++) f.stage[k] = (float)one->us[k] / 1000.0f;
    f.skipped = newly > 65535u ? 65535u : (uint16_t)newly;
    fpvos_stats_add(&u->history, &f);
    pthread_mutex_unlock(&u->stats_mu);
}

void fpvos_ui_update(fpvos_ui *u, const fpvos_ui_state *st, int tick_1hz) {
    if (!u || !st) return;
    const uint64_t now = ui_now_us();
    __atomic_store_n(&u->last_video_us, st->last_video_us, __ATOMIC_RELAXED);

    pthread_mutex_lock(&u->menu_mu);
    const ar8030_osd_figures seen = ar8030_osd_read(&u->osd_screen);
    u->channel = st->channel;
    u->channel_mode = st->channel_mode;
    u->strips_failed = st->strips_failed;
    u->bind_state = st->bind_state;
    u->bind_s = st->bind_s;
    u->ap_peer = st->ap_peer;
    u->osd_screens = st->osd_screens;
    u->osd_bad_screens = st->osd_bad_screens;
    u->osd_bad_other = st->osd_bad_other;

    if (tick_1hz) {
        const uint8_t serial_live = st->air.serial_frames != u->menu_air.serial_frames;
        const uint32_t frames = st->air.serial_frames - u->menu_air.serial_frames;
        const uint32_t octets = st->air.serial_bytes - u->menu_air.serial_bytes;
        const int counting = st->air.serial_frames >= u->menu_air.serial_frames && st->air.serial_bytes >= u->menu_air.serial_bytes;
        u->menu_air = st->air;
        u->menu_air.serial_live = serial_live;
        u->menu_air.serial_fps = counting ? frames : 0u;
        u->menu_air.serial_bps = counting ? octets : 0u;
        if (st->linked && !st->air.have_settings && st->mode_seen.width)
            u->menu_air.width = (uint16_t)st->mode_seen.width,
            u->menu_air.height = (uint16_t)st->mode_seen.height,
            u->menu_air.fps = (uint8_t)st->mode_seen.fps;
        u->menu_linked = st->linked;
        u->menu.width_default = st->width_default;
        u->menu.source_default = 1;
        const fpvos_menu_world w = ui_world(u);
        if (st->linked) u->armed_last = w.armed;
        if (st->linked && w.armed) u->armed_us = now;
        fpvos_menu_tick(&u->menu, &w);
        ui_sync_rec_arm_file(u, u->menu.want[FPVOS_SET_REC_ARM] == 1);
    }

    unsigned fresh = 0u;
    uint64_t newest = 0u;
    for (int i = 0; i < 5; i++) {
        if (st->fc.heard >> i & 1u) u->heard_us[i] = now;
        if (!st->linked) u->heard_us[i] = 0u;
        if (u->heard_us[i]) fresh |= 1u << i;
        if (u->heard_us[i] > newest) newest = u->heard_us[i];
    }

    char rec[320];
    const int recording = fpvos_run_file(rec, sizeof rec, TG_FPVOS_RECORDING_FILE) == 0 && access(rec, F_OK) == 0;
    if (!recording) u->rec_us = 0u;
    else if (!u->rec_us) u->rec_us = now;

    fpvos_hud_data d = fpvos_hud_none();
    d.channel = st->channel;
    d.mhz = (int)(open8030_channel_freq_khz(st->channel) / 1000u);
    d.width_mhz = st->width_mhz > 0 ? st->width_mhz : 5;
    if (u->rec_us) d.rec_s = (int)((now - u->rec_us) / 1000000u);
    if (fresh & AR8030_FC_BATT) d.pack_mv = st->fc.pack_mv, d.cells = st->fc.cells, d.amps_ca = st->fc.amps_ca;
    if (st->linked && seen.volt_mv > 0) d.pack_mv = seen.volt_mv >= 5000 || d.cells <= 1 ? seen.volt_mv : seen.volt_mv * d.cells;
    if (st->linked && seen.amps_ca >= 0) d.amps_ca = seen.amps_ca;
    if (st->linked) d.rc_lq = seen.rc_lq;
    d.fc_stale = newest && now - newest >= 2000000u;
    if (st->linked) d.batt_alert = seen.warn;
    if (fresh & AR8030_FC_BATT && (st->fc.batt_state == 1u || st->fc.batt_state == 2u) && st->fc.batt_state > d.batt_alert)
        d.batt_alert = st->fc.batt_state;
    const float cell = d.cells > 0 ? (float)d.pack_mv / (float)d.cells : 0.0f;
    if (!st->linked) u->sag.at_us = 0u;
    else if (!d.fc_stale && cell > 2500.0f) d.sag_mv = fpvos_hud_sag_mv(&u->sag, cell, now);
    if (fresh & AR8030_FC_ALT) d.have_alt = 1, d.alt_m = st->fc.alt_dm / 10;
    if (fresh & AR8030_FC_GPS) d.speed_kmh = st->fc.speed_kmh;
    if (fresh & AR8030_FC_HOME) d.dist_m = st->fc.dist_m;
    if (fresh & AR8030_FC_MODE) d.armed = st->fc.armed, memcpy(d.mode, st->fc.mode, sizeof d.mode);

    u->fc_armed = !st->linked ? -1 : fresh & AR8030_FC_MODE ? st->fc.armed : osd_armed(&u->osd_screen);
    if (st->linked) {
        d.link_pct = st->quality;
        d.kbps = st->kbps;
        d.fps = st->fps;
        d.latency_ms = st->latency_ms < 0.0f ? -1 : (int)(st->latency_ms + 0.5f);
        d.mcs = st->mcs;
        d.pic_w = u->menu_air.height ? (int)u->menu_air.width : (int)st->mode_seen.width;
        d.link_kbps = st->link_kbps;
        d.air_temp_c = u->menu_air.temp_c;
        d.pic_h = u->menu_air.height ? (int)u->menu_air.height : (int)st->mode_seen.height;
        if (d.pic_h == 1044 || d.pic_h == 1088) d.pic_h = 1080;
        if (st->fps > 0 && u->menu_air.fps) d.fps = u->menu_air.fps;
        d.low_power = u->menu_air.low_power == 1;
        const int set_mw = u->menu_air.power;
        d.air_auto = set_mw > 1 && set_mw % 5 == 1;
        const float heard_dbm = u->menu_air.dbm;
        const int live_dbm = fpvos_hud_live_dbm(set_mw ? set_mw - d.air_auto : 0,
                                                heard_dbm > 0.0f ? heard_dbm + (float)ar8030_air_scale_db(&u->menu_air) : 0.0f);
        d.air_mw = fpvos_hud_air_mw(set_mw ? set_mw - d.air_auto : 0, live_dbm, d.low_power);
        d.range_blocks = fpvos_hud_range(st->mcs, d.width_mhz, set_mw, live_dbm);
        if (d.armed < 0 && u->fc_armed >= 0) d.armed = u->fc_armed;
        if (d.armed < 0 && ui_world(u).armed) d.armed = 1;
    }
    if (d.armed != 1) u->flight_armed_us = 0u;
    else if (!u->flight_armed_us) u->flight_armed_us = now;
    if (u->flight_armed_us) d.flight_s = (int)((now - u->flight_armed_us) / 1000000u);
    u->hud_data = d;

    fpvos_stats_frame *s = &u->stats_link;
    s->video_mbps = st->linked && st->kbps > 0 ? (float)st->kbps / 1000.0f : 0.0f;
    s->link_mbps = st->linked ? (float)d.link_kbps / 1000.0f : 0.0f;
    s->air_dbm = st->linked ? u->menu_air.dbm : 0.0f;
    s->freq_mhz = st->linked ? (uint16_t)d.mhz : 0u;
    s->mcs = st->linked && d.mcs > -99 ? (int8_t)(d.mcs + 2) : -1;
    s->bw = !st->linked ? -1 : d.width_mhz == 5 ? 2 : d.width_mhz == 10 ? 3 : d.width_mhz == 20 ? 4 : d.width_mhz == 40 ? 5 : -1;
    s->dist_m = st->linked ? d.dist_m : -1;
    pthread_mutex_unlock(&u->menu_mu);
}

int fpvos_ui_poll_action(fpvos_ui *u, fpvos_ui_action *act) {
    if (!u || !act) return 0;
    memset(act, 0, sizeof *act);
    if (__atomic_exchange_n(&u->stop_req, 0, __ATOMIC_ACQ_REL)) {
        act->type = FPVOS_UI_ACT_STOP;
        return 1;
    }
    pthread_mutex_lock(&u->menu_mu);
    /* Picture Size changed while menu is closed and disarmed -> restart video_out */
    if (u->cfg.picture_size > 0 && u->menu.want[FPVOS_SET_PICTURE] != u->cfg.picture_size &&
        u->menu.stage == FPVOS_MENU_CLOSED && !ui_world(u).armed) {
        u->cfg.picture_size = (int)u->menu.want[FPVOS_SET_PICTURE];
        pthread_mutex_unlock(&u->menu_mu);
        act->type = FPVOS_UI_ACT_RESTART;
        act->channel = u->cfg.picture_size;
        return 1;
    }
    fpvos_menu_act ma;
    while (fpvos_menu_take(&u->menu, &ma)) {
        switch (ma.type) {
        case FPVOS_ACT_SAVE:
            ui_menu_save(u);
            ui_sync_rec_arm_file(u, u->menu.want[FPVOS_SET_REC_ARM] == 1);
            continue;
        case FPVOS_ACT_RECORD: {
            char path[320];
            if (fpvos_run_file(path, sizeof path, TG_FPVOS_REC_REQUEST_FILE) == 0) {
                FILE *f = fopen(path, "we");
                if (f) fclose(f);
            }
            continue;
        }
        case FPVOS_ACT_SEARCH:
            if (!u->menu_linked) {
                __atomic_store_n(&u->searching, fpvos_ch_number(u->channel), __ATOMIC_RELAXED);
                pthread_mutex_unlock(&u->menu_mu);
                act->type = FPVOS_UI_ACT_SEARCH;
                return 1;
            }
            continue;
        case FPVOS_ACT_BIND:
            pthread_mutex_unlock(&u->menu_mu);
            act->type = FPVOS_UI_ACT_BIND;
            return 1;
        case FPVOS_ACT_MOVE:
            pthread_mutex_unlock(&u->menu_mu);
            act->type = FPVOS_UI_ACT_MOVE;
            act->channel = ma.channel;
            return 1;
        case FPVOS_ACT_CH_MODE:
            u->channel_mode = ma.channel;
            pthread_mutex_unlock(&u->menu_mu);
            act->type = FPVOS_UI_ACT_CH_MODE;
            act->channel = ma.channel;
            return 1;
        case FPVOS_ACT_SEND:
            /* Video mode and strips changes are handled via restart / join_strips */
            if (ma.cmd == AR8030_CMD_VIDEO_MODE || ma.cmd == AR8030_CMD_STRIPS || !u->menu_linked || !u->cfg.live_tx)
                continue;
            act->type = FPVOS_UI_ACT_SEND;
            act->cmd = ma.cmd;
            act->len = ma.len;
            memcpy(act->data, ma.data, ma.len < sizeof act->data ? ma.len : sizeof act->data);
            pthread_mutex_unlock(&u->menu_mu);
            return 1;
        default:
            continue;
        }
    }
    pthread_mutex_unlock(&u->menu_mu);
    return 0;
}

int fpvos_ui_air_overrides(fpvos_ui *u) {
    if (!u) return 0;
    pthread_mutex_lock(&u->menu_mu);
    const int mask = (u->menu.want[FPVOS_SET_PWR] != FPVOS_MENU_UNSET ? 1 : 0) |
                     (u->menu.want[FPVOS_SET_STANDBY] != FPVOS_MENU_UNSET ? 2 : 0);
    pthread_mutex_unlock(&u->menu_mu);
    return mask;
}

int fpvos_ui_searching(const fpvos_ui *u) {
    return u ? __atomic_load_n(&u->searching, __ATOMIC_RELAXED) : 0;
}

void fpvos_ui_set_searching(fpvos_ui *u, int ch_index) {
    if (!u) return;
    __atomic_store_n(&u->searching, ch_index > 0 ? fpvos_ch_number(ch_index) : 0, __ATOMIC_RELAXED);
}

int fpvos_ui_menu_closed(fpvos_ui *u) {
    if (!u) return 1;
    pthread_mutex_lock(&u->menu_mu);
    const int closed = u->menu.stage == FPVOS_MENU_CLOSED;
    pthread_mutex_unlock(&u->menu_mu);
    return closed;
}

int fpvos_ui_picture_size(fpvos_ui *u) {
    if (!u) return 100;
    pthread_mutex_lock(&u->menu_mu);
    const int pct = (int)u->menu.want[FPVOS_SET_PICTURE];
    pthread_mutex_unlock(&u->menu_mu);
    return pct >= 60 && pct <= 100 ? pct : 100;
}

void fpvos_ui_set_bind(fpvos_ui *u, int bind_state, int bind_s, uint8_t channel, int channel_mode, int strips_failed) {
    if (!u) return;
    pthread_mutex_lock(&u->menu_mu);
    u->bind_state = bind_state;
    u->bind_s = bind_s;
    u->channel = channel;
    u->channel_mode = channel_mode;
    u->strips_failed = strips_failed;
    pthread_mutex_unlock(&u->menu_mu);
}

void fpvos_ui_set_applying(fpvos_ui *u, int again, uint64_t again_us, uint32_t again_from, int picture_size) {
    if (!u) return;
    __atomic_store_n(&u->again_us, again_us, __ATOMIC_RELAXED);
    __atomic_store_n(&u->again_from, again_from, __ATOMIC_RELAXED);
    if (picture_size > 0) __atomic_store_n(&u->picture_pct, picture_size, __ATOMIC_RELAXED);
    __atomic_store_n(&u->again, again, __ATOMIC_RELEASE);
}

void fpvos_ui_reset_link(fpvos_ui *u, uint8_t channel) {
    if (!u) return;
    pthread_mutex_lock(&u->menu_mu);
    const int rec_s = u->hud_data.rec_s;
    u->menu_linked = 0;
    u->channel = channel;
    memset(&u->menu_air, 0, sizeof u->menu_air);
    u->menu_air.temp_c = AR8030_NO_TEMP;
    u->menu_air.low_power = u->menu_air.camera_off = u->menu_air.low_setting = -1;
    u->fc_armed = -1;
    memset(&u->osd_screen, 0, sizeof u->osd_screen);
    u->osd_seq++;
    u->hud_data = fpvos_hud_none();
    u->hud_data.channel = channel;
    u->hud_data.width_mhz = 5;
    u->hud_data.rec_s = rec_s;
    pthread_mutex_unlock(&u->menu_mu);
}

void fpvos_ui_stop(fpvos_ui *u, int pair_failed) {
    if (!u) return;
    __atomic_store_n(&u->pair_failed, pair_failed != 0, __ATOMIC_RELAXED);
    if (u->hud_thr_ok) {
        __atomic_store_n(&u->hud_done, 1, __ATOMIC_RELEASE);
        pthread_join(u->hud_thr, NULL);
        u->hud_thr_ok = 0;
    }
    __atomic_store_n(&u->hud_on, 0, __ATOMIC_RELEASE);
    if (u->hud) fpvos_hud_close(u->hud);
    ui_sync_rec_arm_file(u, 0);
    pthread_mutex_destroy(&u->stats_mu);
    pthread_mutex_destroy(&u->motion_mu);
    pthread_mutex_destroy(&u->menu_mu);
    free(u);
}
