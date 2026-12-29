/*
 * fpvos_session_test.c — when a session starts its receiver again, and who gets the radio.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#undef NDEBUG
#include <assert.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>

#include "fpvos_session.h"
#include "fpvos_view_internal.h"
#include "tg_fpvos_contract.h"

volatile sig_atomic_t g_stop;
static char g_root[] = "/tmp/fpvos_session_XXXXXX";
const char *fpvos_run_root(void) { return g_root; }

static void path_of(char *out, size_t cap, const char *name) { snprintf(out, cap, "%s/%s", g_root, name); }

/* fpvos_radio_claim() in a process of its own: the lock lives as long as that. NULL: claimed */
static const char *claim(void) {
    static char why[80];
    int p[2];
    assert(pipe(p) == 0);
    const pid_t pid = fork();
    if (pid == 0) {
        const char *w = "";
        const int r = fpvos_radio_claim(&w);
        if (r != 0) (void)!write(p[1], w, strlen(w));
        _exit(r != 0);
    }
    close(p[1]);
    const ssize_t n = read(p[0], why, sizeof why - 1);
    close(p[0]);
    why[n > 0 ? n : 0] = 0;
    int st;
    assert(waitpid(pid, &st, 0) == pid && WIFEXITED(st));
    return WEXITSTATUS(st) ? why : NULL;
}

static void policy(void) {
    fpvos_session_policy p = { 0 };
    assert(!fpvos_session_again(&p, FPVOS_END_STOPPED, 1000));
    assert(!fpvos_session_again(&p, FPVOS_END_SCREEN, 1000));
    for (int i = 0; i < 100; i++) { /* an air unit that is away is waited for */
        assert(fpvos_session_again(&p, FPVOS_END_NO_AIR_UNIT, 30000));
        assert(fpvos_session_again(&p, FPVOS_END_LOST, 9000));
        assert(fpvos_session_again(&p, FPVOS_END_PAIRING, 9000));
        assert(fpvos_session_again(&p, FPVOS_END_SETTING, 9000));
        assert(fpvos_session_again(&p, FPVOS_END_NO_MODE, 9000));
    }
    for (int i = 1; i < FPVOS_SESSION_FAILS; i++) assert(fpvos_session_again(&p, i & 1 ? FPVOS_END_RADIO : -SIGSEGV, 5000));
    assert(!fpvos_session_again(&p, FPVOS_END_STREAM, 5000));
    for (int i = 0; i < 100; i++) assert(fpvos_session_again(&p, -SIGSEGV, FPVOS_SESSION_STEADY_MS));
}

static void put(const char *path, const char *text) {
    FILE *f = fopen(path, "w");
    assert(f && fputs(text, f) >= 0 && fclose(f) == 0);
}

static int has(const char *path, const char *text) {
    char all[2048] = "";
    FILE *f = fopen(path, "r");
    if (!f) return 0;
    all[fread(all, 1, sizeof all - 1u, f)] = 0;
    fclose(f);
    return strstr(all, text) != NULL;
}

/* Another air unit links: its own settings, and the other one's back when that is there again */
static void units(void) {
    static const uint8_t A[4] = { 0xe5, 0x2e, 0xd7, 0x90 }, B[4] = { 1, 2, 3, 4 };
    char dir[] = "/tmp/fpvos_units_XXXXXX", page[64], tgd[64], power[64], video[64], mark[64], cmd[80];
    pid_t w = 0;
    int st;
    assert(mkdtemp(dir) && setenv("TG_DATA_DIR", dir, 1) == 0);
    snprintf(page, sizeof page, "%s/page", dir);
    snprintf(tgd, sizeof tgd, "%s/tgd", dir);
    snprintf(power, sizeof power, "%s/" TG_FPVOS_POWER_FILE, dir);
    snprintf(video, sizeof video, "%s/" TG_FPVOS_VIDEO_FILE, dir);
    snprintf(mark, sizeof mark, "%s/" TG_FPVOS_UNIT_FILE, dir);
    /* as tinkerglass's: "config set fpvos key=value ..." changes these and leaves the others */
    put(tgd, "#!/bin/sh\n[ -e \"$FPVOS_SETTINGS.fails\" ] && exit 3\n[ \"$1 $2 $3\" = 'config set fpvos' ] || exit 4\nshift 3\ngrep max_bitrate \"$FPVOS_SETTINGS\" > \"$FPVOS_SETTINGS.new\"\n"
             "for i in \"$@\"; do echo \"$i\" >> \"$FPVOS_SETTINGS.new\"; done\nmv \"$FPVOS_SETTINGS.new\" \"$FPVOS_SETTINGS\"\n");
    assert(chmod(tgd, 0755) == 0 && setenv("FPVOS_TGD", tgd, 1) == 0 && setenv("FPVOS_SETTINGS", page, 1) == 0);
    put(page, "rotate=180 degrees\nmax_bitrate=8 Mbps\nev=+0.3\n");
    put(power, "501\n");
    put(video, "1280x720@90\n");

    assert(fpvos_unit_use(A, &w) == 0 && has(mark, "e52ed790\n") && has(page, "rotate=180")); /* the first one there is: all this is its own */
    assert(fpvos_unit_use(A, &w) == 0 && !w);
    assert(fpvos_unit_use(B, &w) == 1 && has(mark, "e52ed790 01020304\n")); /* a new one */
    assert(waitpid(w, &st, 0) == w && st == 0 && fpvos_unit_done(B) == 0 && has(mark, "01020304\n") && !has(mark, "e52ed790"));
    assert(has(page, "rotate=Off\n") && has(page, "ev=0\n") && has(page, "max_bitrate=8 Mbps\n") && access(power, F_OK) != 0 && access(video, F_OK) != 0);
    assert(fpvos_setting_power() == 25);
    put(power, "101\n");

    assert(fpvos_unit_use(A, &w) == 1 && waitpid(w, &st, 0) == w && st == 0); /* switched off before it was done: the mark names both */
    assert(has(page, "rotate=180 degrees\n") && has(page, "ev=+0.3\n") && has(power, "501") && has(video, "1280x720@90"));
    assert(fpvos_unit_use(B, &w) == 1 && waitpid(w, &st, 0) == w && st == 0 && fpvos_unit_done(B) == 0);
    assert(has(page, "rotate=Off\n") && has(power, "101") && access(video, F_OK) != 0);
    snprintf(cmd, sizeof cmd, "%s.fails", page);
    put(cmd, "");
    assert(fpvos_unit_use(A, &w) == 1 && waitpid(w, &st, 0) == w && WEXITSTATUS(st) == 3); /* it cannot write: the next receiver tries again */
    unlink(cmd);
    assert(fpvos_unit_use(A, &w) == 1 && waitpid(w, &st, 0) == w && st == 0 && fpvos_unit_done(A) == 0 && has(page, "rotate=180 degrees\n"));
    unsetenv("FPVOS_TGD");
    unsetenv("FPVOS_SETTINGS");
    unsetenv("TG_DATA_DIR");
    snprintf(cmd, sizeof cmd, "rm -rf '%s'", dir);
    assert(system(cmd) == 0);
}

static void settings_more(int fd) {
    static const char text[] = "max_mcs=MCS 6\nlink_profile=Low latency\nev=-0.7\nwhite_balance=Temperature\nwb_kelvin=4300\nrotate=Keep\nmax_bitrate=25 Mbps\nfocus=Of\nstrips=3\nrefresh_sync=0\n";
    ar8030_picture_mode m;
    int32_t want[FPVOS_SETS];
    assert(ftruncate(fd, 0) == 0);
    char dir[] = "/tmp/fpvos_video_XXXXXX", own[64];
    assert(mkdtemp(dir) && setenv("TG_DATA_DIR", dir, 1) == 0);
    snprintf(own, sizeof own, "%s/" TG_FPVOS_VIDEO_FILE, dir);
    static const struct { const char *text; unsigned w, h, fps; int chosen; } v[] = {
        { "1280x720@90\n", 1280, 720, 90, 1 }, { "1920x1080@60\n", 1920, 1080, 60, 1 }, { "1280x720@91\n", 1920, 1080, 60, 0 }, { "", 1920, 1080, 60, 0 } };
    assert(!fpvos_setting_video(&m) && m.width == 1920 && m.height == 1080 && m.fps == 60);
    for (size_t i = 0; i < sizeof v / sizeof v[0]; i++) {
        put(own, v[i].text);
        assert(fpvos_setting_video(&m) == v[i].chosen && m.width == v[i].w && m.height == v[i].h && m.fps == v[i].fps);
    }
    /* a try with strips: two unfinished tries before a number is blocked, cleared when it went well or another number is chosen */
    assert(!fpvos_strips_tried(2));
    fpvos_strips_try(2);
    assert(!fpvos_strips_tried(2));
    fpvos_strips_try(2);
    assert(fpvos_strips_tried(2) && fpvos_strips_tried(2) && !fpvos_strips_tried(1) && !fpvos_strips_tried(2));
    fpvos_strips_try(-3);
    assert(fpvos_strips_tried(3));
    fpvos_strips_try(0);
    assert(!fpvos_strips_tried(3));
    unlink(own);
    assert(rmdir(dir) == 0);
    unsetenv("TG_DATA_DIR");
    assert(fpvos_setting_max_mcs() == -1 && fpvos_setting_strips() == 2 && fpvos_setting_sync() == 1 && fpvos_setting_profile() == 0);
    fpvos_setting_air_set(want);
    for (int i = 0; i < FPVOS_SETS; i++) assert(want[i] == k_fpvos_set[i].usual);
    assert(pwrite(fd, text, sizeof text - 1u, 0) == (ssize_t)(sizeof text - 1u));
    assert(fpvos_setting_max_mcs() == 6 && fpvos_setting_profile() == 1 && fpvos_setting_strips() == 3 && fpvos_setting_sync() == 0);
    fpvos_setting_air_set(want);
    for (int i = 0; i < FPVOS_SETS; i++)
        assert(want[i] == (i == FPVOS_SET_EV ? -7 : i == FPVOS_SET_WB ? 4300 : i == FPVOS_SET_KBPS ? 25000 : k_fpvos_set[i].usual));
}

static void setting(void) {
    static const struct { const char *text; int mhz; } t[] = { { "", 40 }, { "max_bandwidth=20 MHz\n", 20 }, { "max_bandwidth=40 MHz\n", 40 }, { "at_start=1\nmax_bandwidth=5 MHz\n", 5 },
                                                               { "max_bandwidth=7 MHz\n", 40 }, { "max_bandwidth_x=5 MHz\n", 40 } };
    char f[] = "/tmp/fpvos_setting_XXXXXX";
    const int fd = mkstemp(f);
    assert(fd >= 0 && setenv("FPVOS_SETTINGS", f, 1) == 0);
    for (size_t i = 0; i < sizeof t / sizeof t[0]; i++) {
        assert(ftruncate(fd, 0) == 0 && pwrite(fd, t[i].text, strlen(t[i].text), 0) == (ssize_t)strlen(t[i].text));
        assert(fpvos_setting_width() == t[i].mhz);
    }
    static const struct { const char *text; int mw, low; } u[] = { { "", 25, 1 }, { "air_power=Keep\nlow_power=1\n", 25, 1 }, { "low_power=0\nair_power=200 mW\n", 201, 0 },
                                                                    { "air_power=25 mW\n", 25, 1 }, { "air_power=Up to 100 mW\n", 101, 1 }, { "air_power=Up to 200 mW\n", 201, 1 },
                                                                    { "air_power=Up to 500 mW\n", 501, 1 }, { "air_power=Up to 4 W\n", 25, 1 } };
    for (size_t i = 0; i < sizeof u / sizeof u[0]; i++) {
        assert(ftruncate(fd, 0) == 0 && pwrite(fd, u[i].text, strlen(u[i].text), 0) == (ssize_t)strlen(u[i].text));
        const fpvos_air_want w = fpvos_setting_air();
        assert(w.power == u[i].mw && w.low_power == u[i].low);
    }
    char dir[] = "/tmp/fpvos_power_XXXXXX", own[64]; /* the list's file goes before the old setting */
    assert(mkdtemp(dir) && setenv("TG_DATA_DIR", dir, 1) == 0);
    snprintf(own, sizeof own, "%s/" TG_FPVOS_POWER_FILE, dir);
    static const struct { const char *text; int mw; } o[] = { { "501\n", 501 }, { "101\n", 101 }, { "7\n", 25 }, { "", 25 } };
    for (size_t i = 0; i < sizeof o / sizeof o[0]; i++) {
        FILE *g = fopen(own, "w");
        assert(g && fputs(o[i].text, g) >= 0 && fclose(g) == 0);
        assert(fpvos_setting_power() == o[i].mw);
    }
    unlink(own);
    rmdir(dir);
    unsetenv("TG_DATA_DIR");
    settings_more(fd);
    close(fd);
    unlink(f);
    assert(fpvos_setting_width() == 40 && fpvos_setting_air().power == 25 && fpvos_setting_air().low_power == 1); /* no file */
}

static void radio(void) {
    char f[200];
    assert(mkdtemp(g_root));
    assert(!claim());
    assert(!claim()); /* free again when its process is gone */

    path_of(f, sizeof f, "fpvos/" TG_FPVOS_LOCK_FILE);
    const int a = open(f, O_RDWR);
    assert(a >= 0 && !fpvos_lock_held(f) && flock(a, LOCK_EX | LOCK_NB) == 0 && fpvos_lock_held(f));
    assert(!strcmp(claim(), "fpvOS already runs"));
    close(a);

    path_of(f, sizeof f, "open_ofdm");
    assert(mkdir(f, 0755) == 0);
    path_of(f, sizeof f, TG_FPVOS_OPEN_OFDM_LOCK);
    const int b = open(f, O_RDWR | O_CREAT, 0644);
    assert(b >= 0 && !claim());
    assert(flock(b, LOCK_EX | LOCK_NB) == 0);
    assert(!strcmp(claim(), "OpenOFDM has the radio"));
    close(b);

    path_of(f, sizeof f, "twotoz_analog");
    assert(mkdir(f, 0755) == 0);
    path_of(f, sizeof f, TG_FPVOS_RAVEN_LOCK);
    const int r = open(f, O_RDWR | O_CREAT, 0644);
    assert(r >= 0 && !claim());
    assert(flock(r, LOCK_EX | LOCK_NB) == 0);
    assert(!strcmp(claim(), "Raven has the radio"));
    close(r);

    path_of(f, sizeof f, "fpvos/" TG_FPVOS_FLYING_FILE);
    const int c = open(f, O_RDWR | O_CREAT, 0644);
    assert(c >= 0);
    close(c);
    assert(!strcmp(claim(), "An O4 aircraft is armed"));
    unlink(f);
    assert(!claim());

    /* the lock outlives the process that took it as long as a child of it runs */
    int up[2], down[2];
    assert(pipe(up) == 0 && pipe(down) == 0);
    const pid_t pid = fork();
    if (pid == 0) {
        const char *w;
        if (fpvos_radio_claim(&w) != 0) _exit(1);
        if (fork() == 0) {
            char x;
            close(down[1]);
            (void)!write(up[1], "x", 1);
            (void)!read(down[0], &x, 1);
            _exit(0);
        }
        _exit(0);
    }
    char x;
    int st;
    close(down[0]);
    assert(read(up[0], &x, 1) == 1 && waitpid(pid, &st, 0) == pid && WEXITSTATUS(st) == 0);
    assert(!strcmp(claim(), "fpvOS already runs"));
    assert(fpvos_radio_claimed()); /* what `join --session` asks before it goes on without a claim of its own */
    close(down[1]);
    for (int i = 0; i < 100 && claim(); i++) usleep(10000);
    assert(!claim());    assert(!fpvos_radio_claimed());
}

int main(void) {
    policy();
    setting();
    units();
    radio();
    char cmd[80];
    snprintf(cmd, sizeof cmd, "rm -rf '%s'", g_root);
    assert(system(cmd) == 0);
    printf("fpvos_session_test: OK\n");
    return 0;
}
