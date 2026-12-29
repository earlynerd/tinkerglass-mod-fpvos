/*
 * fpvos_session.c — the session the menu starts, and who has the radio (fpvos_session.h).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "fpvos_session.h"

#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#ifdef __linux__
#include <sys/prctl.h>
#endif
#ifdef __ANDROID__
#include <sys/system_properties.h>
#endif

#include <limits.h>

#include "fpvos_view_internal.h"
#include "fpvos_channels.h"
#include "fpvos_rate.h"
#include "fpvos_strips_gate.h"
#include "fpvos_unit.h"
#include "fpvos_video.h"
#include "fpvos_width.h"
#include "tg_contract.h"
#include "tg_fpvos_contract.h"
#include "tg_status.h"
#include "video_dec.h"

#define POLL_MS 100
#define STOP_MS 45000   /* for the child to put DJI's firmware back */

static int64_t mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

int fpvos_run_file(char *out, size_t cap, const char *name) {
    const int n = snprintf(out, cap, "%s/fpvos/%s", fpvos_run_root(), name);
    return n > 0 && (size_t)n < cap ? 0 : -1;
}

/* ---- the HUD's screen layer ---- */

/* DJI's arhome service holds gfx1, the layer the HUD draws on: it is stopped for the session and started
 * again after it, as tinkerglass's PC Display does. A supervisor that is killed leaves it stopped until a restart. */
#if defined(__ANDROID__)
static int g_arhome_stopped;

static void arhome_pause(void) {
    char v[PROP_VALUE_MAX] = "";
    const char *off = getenv("FPVOS_HUD");
    if (off && !strcmp(off, "0")) return;
    if (__system_property_get(TG_FPVOS_ARHOME_PROP, v) <= 0 || strcmp(v, "1")) return; /* not ours to start again */
    if (__system_property_get(TG_FPVOS_ARHOME_SVC, v) <= 0 || strcmp(v, "running")) return;
    if (__system_property_set(TG_FPVOS_ARHOME_PROP, "0") != 0) {
        printf("session: cannot stop dji_arhome: no HUD\n");
        return;
    }
    g_arhome_stopped = 1;
    for (int i = 0; i < 50; i++) {
        if (__system_property_get(TG_FPVOS_ARHOME_SVC, v) > 0 && !strcmp(v, "stopped")) return;
        usleep(100000);
    }
    printf("session: dji_arhome did not stop: the HUD may be missing\n");
}

static void arhome_resume(void) {
    if (!g_arhome_stopped) return;
    if (__system_property_set(TG_FPVOS_ARHOME_PROP, "1") != 0) printf("session: cannot start dji_arhome: restart the goggles\n");
    else g_arhome_stopped = 0;
}
#else
static void arhome_pause(void) {}
static void arhome_resume(void) {}
#endif

/* ---- who has the radio ---- */

int fpvos_radio_claim(const char **why) {
    char path[320];
    *why = "cannot create the lock file";
    snprintf(path, sizeof path, "%s/%s", fpvos_run_root(), TG_FPVOS_OPEN_OFDM_LOCK);
    if (fpvos_lock_held(TG_PATH_ANALOG_DIR "/" TG_FPVOS_ANALOG_LOCK)) { *why = "Analog has the radio"; return -1; }
    if (fpvos_lock_held(path)) { *why = "OpenOFDM has the radio"; return -1; }
    snprintf(path, sizeof path, "%s/%s", fpvos_run_root(), TG_FPVOS_RAVEN_LOCK);
    if (fpvos_lock_held(path) || fpvos_lock_held(TG_FPVOS_RAVEN_STANDALONE_LOCK)) { *why = "Raven has the radio"; return -1; }
    if (fpvos_run_file(path, sizeof path, TG_FPVOS_FLYING_FILE) != 0) return -1;
    if (access(path, F_OK) == 0) { *why = "An O4 aircraft is armed"; return -1; }

    if (fpvos_run_file(path, sizeof path, "") != 0) return -1;
    (void)mkdir(path, 0771);
    if (fpvos_run_file(path, sizeof path, TG_FPVOS_LOCK_FILE) != 0) return -1;
    const int fd = open(path, O_RDWR | O_CREAT, 0644); /* no O_CLOEXEC: the child holds it too */
    if (fd < 0) return -1;
    for (int i = 0; i < 20; i++) { /* who only looks holds it for a moment */
        if (flock(fd, LOCK_EX | LOCK_NB) == 0) return 0; /* fd stays open until the process ends */
        usleep(10000);
    }
    close(fd);
    *why = "fpvOS already runs";
    return -1;
}

int fpvos_radio_claimed(void) {
    char path[320];
    return fpvos_run_file(path, sizeof path, TG_FPVOS_LOCK_FILE) == 0 && fpvos_lock_held(path);
}

static int boot_id(char *out, size_t cap) {
    const int fd = open("/proc/sys/kernel/random/boot_id", O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    const ssize_t n = read(fd, out, cap - 1);
    close(fd);
    if (n <= 0) return -1;
    out[n] = 0;
    return 0;
}

int fpvos_radio_load(const s2_load_plan *plan, const volatile int *stop) {
    char path[320], id[64];
    if (fpvos_run_file(path, sizeof path, TG_FPVOS_RADIO_FILE) != 0 || boot_id(id, sizeof id) != 0 ||
        tg_status_store(path, id) != 0) {
        fprintf(stderr, "fpvos_view: cannot note that the radio is taken: %s\n", strerror(errno));
        return -1;
    }
    return s2_radio_load_volatile(plan, stop);
}

int fpvos_radio_stock(void) {
    char path[320];
    if (s2_radio_stock(1) != 0) return -1;
    if (fpvos_run_file(path, sizeof path, TG_FPVOS_RADIO_FILE) == 0) (void)unlink(path);
    return 0;
}

static int radio_taken(void) {
    char path[320];
    return fpvos_run_file(path, sizeof path, TG_FPVOS_RADIO_FILE) == 0 && access(path, F_OK) == 0;
}

/* ---- status and log ---- */

static int g_status_on;

static void status_write(int with_pid, const char *tone, const char *value, const char *detail, const char *shortv, int level) {
    static char last[512];
    char path[320], text[512];
    if (!g_status_on || fpvos_run_file(path, sizeof path, TG_HOME_STATUS) != 0) return;
    int n = with_pid ? tg_status_self(text, sizeof text) : 0;
    if (n < 0 || (size_t)n >= sizeof text) return;
    n += snprintf(text + n, sizeof text - (size_t)n, "tone=%s\nvalue=%s\ndetail=%s\nshort=%s\npill=picture %s -\n",
                  tone, value, detail, shortv, tone);
    if ((size_t)n >= sizeof text) return;
    if (level >= 0) n += snprintf(text + n, sizeof text - (size_t)n, "glyph=signal\nlevel=%d\n", level);
    if ((size_t)n >= sizeof text || !strcmp(text, last)) return;
    if (tg_status_store(path, text) == 0) memcpy(last, text, sizeof last);
}

void fpvos_session_status_on(void) { g_status_on = 1; }

void fpvos_session_status(const char *tone, const char *value, const char *detail, const char *shortv, int level) {
    status_write(1, tone, value, detail, shortv, level);
}

void fpvos_session_log_cap(void) {
    struct stat st;
    if (g_status_on && fstat(STDOUT_FILENO, &st) == 0 && S_ISREG(st.st_mode) && st.st_size > TG_FPVOS_LOG_MAX_BYTES)
        (void)ftruncate(STDOUT_FILENO, 0);
}

static void log_open(void) {
    char path[320];
    if (fpvos_run_file(path, sizeof path, TG_FPVOS_LOG_FILE) != 0) return;
    const int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_APPEND | O_CLOEXEC, 0644);
    if (fd < 0) return;
    (void)dup2(fd, STDOUT_FILENO);
    (void)dup2(fd, STDERR_FILENO);
    close(fd);
    setvbuf(stdout, NULL, _IOLBF, 0);
}

/* ---- settings (mod.json "config" + hud.conf) ---- */

static char g_hud_path[384];

void fpvos_setting_hud(const char *data_dir) {
    if (data_dir && *data_dir) snprintf(g_hud_path, sizeof g_hud_path, "%s/hud.conf", data_dir);
    else g_hud_path[0] = 0;
}

static long hud_value(const char *key) {
    if (!g_hud_path[0]) return LONG_MIN;
    const size_t n = strlen(key);
    FILE *f = fopen(g_hud_path, "re");
    if (!f) return LONG_MIN;
    char line[128];
    long val = LONG_MIN;
    while (fgets(line, sizeof line, f)) {
        if (strncmp(line, key, n) == 0 && line[n] == '=') {
            char *end = NULL;
            long v = strtol(line + n + 1u, &end, 10);
            if (end != line + n + 1u) val = v;
            break;
        }
    }
    fclose(f);
    return val;
}

int fpvos_setting_picture(void) {
    const long v = hud_value("picture_size");
    return v >= 60 && v <= 100 ? (int)v : 100;
}

/* What the file says for `key`, "" if nothing */
static const char *setting(const char *key, char *line, size_t cap) {
    const char *path = getenv("FPVOS_SETTINGS"); /* tests */
    const size_t n = strlen(key);
    int found = 0;
    FILE *f = fopen(path && *path ? path : TG_PATH_CONFIG "/" TG_FPVOS_SETTINGS_FILE, "re");
    while (f && !found && fgets(line, (int)cap, f)) found = !strncmp(line, key, n) && line[n] == '=';
    if (f) fclose(f);
    return found ? line + n + 1u : "";
}

int fpvos_setting_width(void) {
    const long hv = hud_value("width");
    if (hv == 5 || hv == 10 || hv == 20 || hv == 40) return (int)hv;
    char line[128];
    const int mhz = fpvos_width_parse(setting(TG_FPVOS_WIDTH_KEY, line, sizeof line));
    return mhz ? mhz : TG_FPVOS_WIDTH_DEFAULT_MHZ;
}

static int data_path(char *out, size_t cap, const char *name) {
    const char *data = getenv("TG_DATA_DIR");
    const int n = snprintf(out, cap, "%s/%s", data && *data ? data : TG_PATH_DATA "/fpvos", name);
    return n > 0 && (size_t)n < cap ? 0 : -1;
}

/* The first line of a file in the data directory, without its end; "" if there is none */
static const char *data_line(const char *name, char *line, size_t cap) {
    char path[320];
    FILE *f = data_path(path, sizeof path, name) == 0 ? fopen(path, "re") : NULL;
    if (!f || !fgets(line, (int)cap, f)) line[0] = 0;
    if (f) fclose(f);
    line[strcspn(line, "\r\n")] = 0;
    return line;
}

/* Whole or not at all, also if the goggles are switched off meanwhile. "": no such file */
static int data_put(const char *name, const char *text) {
    char path[320], part[330];
    if (data_path(path, sizeof path, name) != 0) return -1;
    if (!*text) return unlink(path) == 0 || errno == ENOENT ? 0 : -1;
    snprintf(part, sizeof part, "%s.new", path);
    FILE *f = fopen(part, "we");
    if (!f) return -1;
    int ok = fputs(text, f) >= 0 && fflush(f) == 0 && fsync(fileno(f)) == 0;
    ok &= fclose(f) == 0;
    if (ok && rename(part, path) == 0) return 0;
    (void)unlink(part);
    return -1;
}

/* The list `channels --power` keeps it in a file of its own. Without that: what an older version's setting says */
int fpvos_setting_power(void) {
    char line[128];
    const int power = atoi(data_line(TG_FPVOS_POWER_FILE, line, sizeof line));
    if (fpvos_air_level(power) >= 0) return power;
    return fpvos_air_parse(setting(TG_FPVOS_AIR_POWER_KEY, line, sizeof line), TG_FPVOS_AIR_POWER_DEFAULT);
}

fpvos_air_want fpvos_setting_air(void) {
    char line[128];
    fpvos_air_want w = { .power = fpvos_setting_power() };
    w.low_power = *setting(TG_FPVOS_LOW_POWER_KEY, line, sizeof line) != '0';
    return w;
}

int fpvos_setting_video(ar8030_picture_mode *m) {
    const long hv = hud_value("mode");
    if (hv > 0) {
        m->width = (uint32_t)hv >> 19;
        m->height = (uint32_t)hv >> 8 & 0x7ffu;
        m->fps = (uint32_t)hv & 0xffu;
        if (m->width >= 320u && m->width <= 1920u && m->height >= 240u && m->height <= 1080u && m->fps >= 1u) return 1;
    }
    char line[128];
    const char *s = data_line(TG_FPVOS_VIDEO_FILE, line, sizeof line);
    const int row = fpvos_video_parse(s, strlen(s));
    *m = k_fpvos_video[row < 0 ? FPVOS_VIDEO_DEFAULT : row].ask;
    return row >= 0;
}

int fpvos_setting_max_mcs(void) {
    const long hv = hud_value("max_mcs");
    if (hv == 3 || hv == 5 || hv == 6 || hv == 8) return (int)hv;
    if (hv == 0) return -1;
    static const fpvos_choice k[] = { { "MCS 8", 8 }, { "MCS 6", 6 }, { "MCS 5", 5 }, { "MCS 3", 3 }, { "MCS 0", 0 }, { NULL, 0 } };
    char line[128];
    return fpvos_choice_parse(k, setting(TG_FPVOS_MAX_MCS_KEY, line, sizeof line), -1);
}

int fpvos_setting_profile(void) {
    const long hv = hud_value("link_profile");
    if (hv == FPVOS_PROFILE_BALANCED || hv == FPVOS_PROFILE_LOW || hv == FPVOS_PROFILE_QUALITY) return (int)hv;
    static const fpvos_choice k[] = { { "Low latency", FPVOS_PROFILE_LOW }, { "Quality", FPVOS_PROFILE_QUALITY }, { NULL, 0 } };
    char line[128];
    return fpvos_choice_parse(k, setting(TG_FPVOS_PROFILE_KEY, line, sizeof line), FPVOS_PROFILE_BALANCED);
}

int fpvos_setting_strips(void) {
    const long hv = hud_value("strips");
    if (hv >= 1 && hv <= 4) return (int)hv;
    static const fpvos_choice k[] = { { "Off", 1 }, { "3", 3 }, { "4", 4 }, { NULL, 0 } };
    char line[128];
    return fpvos_choice_parse(k, setting(TG_FPVOS_STRIPS_KEY, line, sizeof line), 2);
}

int fpvos_setting_sync(void) {
    const long hv = hud_value("refresh_sync");
    if (hv >= 0 && hv <= 2) return (int)hv;
    char line[128];
    return *setting(TG_FPVOS_SYNC_KEY, line, sizeof line) != '0';
}

static int strips_tries_file(int strips, int *exists) {
    char path[320], line[32];
    FILE *f = data_path(path, sizeof path, TG_FPVOS_STRIPS_TRY_FILE) == 0 ? fopen(path, "re") : NULL;
    if (exists) *exists = f != NULL;
    if (!f) return 0;
    const size_t n = fread(line, 1u, sizeof line - 1u, f);
    line[n] = 0;
    fclose(f);
    return fpvos_strips_tries(line, strips);
}

void fpvos_strips_try(int strips) {
    char text[24] = "", path[320];
    if (strips < 0) {
        snprintf(text, sizeof text, "%d %d\n", -strips, FPVOS_STRIPS_TRIES);
    } else if (strips > 0) {
        const int tries = strips_tries_file(strips, NULL) + 1;
        snprintf(text, sizeof text, "%d %d\n", strips, tries);
    }
    if (data_put(TG_FPVOS_STRIPS_TRY_FILE, text) != 0) printf("session: %s: %s\n", TG_FPVOS_STRIPS_TRY_FILE, strerror(errno));
    const int dir = strips && data_path(path, sizeof path, "") == 0 ? open(path, O_RDONLY | O_CLOEXEC) : -1; /* its name has to be there too */
    if (dir < 0) return;
    (void)fsync(dir);
    (void)close(dir);
}

int fpvos_strips_tried(int strips) {
    int exists = 0;
    const int tries = strips_tries_file(strips, &exists);
    if (strips > 1 && tries) return tries >= FPVOS_STRIPS_TRIES;
    if (exists) fpvos_strips_try(0);
    return 0;
}

void fpvos_setting_air_set(int32_t want[FPVOS_SETS]) {
    char line[128];
    for (int i = 0; i < FPVOS_SETS; i++) want[i] = fpvos_choice_parse(k_fpvos_set[i].choices, setting(k_fpvos_set[i].key, line, sizeof line), k_fpvos_set[i].usual);
    if (want[FPVOS_SET_WB] != FPVOS_WB_KELVIN) return;
    const int k = atoi(setting(TG_FPVOS_WB_KELVIN_KEY, line, sizeof line));
    want[FPVOS_SET_WB] = k >= TG_FPVOS_WB_KELVIN_MIN && k <= TG_FPVOS_WB_KELVIN_MAX ? k : TG_FPVOS_WB_KELVIN_DEFAULT;
}

/* ---- the settings of one air unit (fpvos_unit.h) ---- */

static void unit_file(const uint8_t air[4], char out[24]) {
    char id[9];
    fpvos_unit_name(air, id);
    snprintf(out, 24, TG_FPVOS_UNIT_FILE "-%s", id);
}

/* What the page and the lists have now, under this one's address */
static int unit_put_away(const uint8_t air[4]) {
    fpvos_unit u;
    char name[24], text[1024], pair[64], line[128];
    size_t n = 0;
    fpvos_unit_usual(&u);
    for (size_t i = 0; i < FPVOS_UNIT_KEYS; i++) {
        snprintf(pair, sizeof pair, "%s=%.40s", k_fpvos_unit[i].key, setting(k_fpvos_unit[i].key, line, sizeof line));
        fpvos_unit_line(&u, pair);
        if (fpvos_unit_pair(&u, i, pair, sizeof pair) > 0) n += (size_t)snprintf(text + n, sizeof text - n, "%s\n", pair);
    }
    for (size_t i = 0; i < FPVOS_UNIT_FILES; i++)
        n += (size_t)snprintf(text + n, sizeof text - n, "%s=%s\n", k_fpvos_unit_file[i], data_line(k_fpvos_unit_file[i], line, sizeof line));
    unit_file(air, name);
    return n < sizeof text ? data_put(name, text) : -1;
}

/* The page has one writer, which knows its lock: tinkerglass's own tgd. Between fork and exec there are only system calls: other threads may
 * hold any lock */
static pid_t unit_write_page(const fpvos_unit *u) {
    static char pairs[FPVOS_UNIT_KEYS][64];
    extern char **environ;
    const char *tgd = getenv("FPVOS_TGD"); /* tests */
    if (!tgd || !*tgd) tgd = TG_PATH_CURRENT "/" TG_FILE_TGD;
    char *argv[5 + FPVOS_UNIT_KEYS] = { (char *)"tgd", (char *)"config", (char *)"set", (char *)"fpvos" }, *envp[128];
    for (size_t i = 0; i < FPVOS_UNIT_KEYS; i++) {
        (void)fpvos_unit_pair(u, i, pairs[i], sizeof pairs[i]);
        argv[4 + i] = pairs[i];
    }
    int n = 0;
    for (char **e = environ; e && *e && n < 127; e++) if (strncmp(*e, "LD_PRELOAD=", 11) != 0) envp[n++] = *e;
    envp[n] = NULL;
    fflush(stdout);
    const pid_t pid = fork();
    if (pid == 0) {
        for (int i = 3; i < 1024; i++) (void)close(i); /* the radio, the display and the session's lock must not stay open in it */
        execve(tgd, argv, envp);
        _exit(127);
    }
    return pid;
}

static int unit_mark(const fpvos_unit_mark *m) {
    char text[32];
    return fpvos_unit_mark_text(m, text, sizeof text) > 0 ? data_put(TG_FPVOS_UNIT_FILE, text) : -1;
}

int fpvos_unit_done(const uint8_t air[4]) {
    fpvos_unit_mark m = { .known = 1 };
    memcpy(m.air, air, 4u);
    return unit_mark(&m);
}

int fpvos_unit_use(const uint8_t air[4], pid_t *writer) {
    char line[128], name[24], path[320];
    fpvos_unit_mark m;
    fpvos_unit u;
    fpvos_unit_mark_read(&m, data_line(TG_FPVOS_UNIT_FILE, line, sizeof line));
    const int what = fpvos_unit_step(&m, air);
    if (what == FPVOS_UNIT_SAME) return 0;
    if (what == FPVOS_UNIT_TAKE) return fpvos_unit_done(air);
    if (what == FPVOS_UNIT_SWAP && unit_put_away(m.air) != 0) return -1;
    m.changing = 1;
    memcpy(m.next, air, 4u);
    if (unit_mark(&m) != 0) return -1;
    fpvos_unit_usual(&u);
    unit_file(air, name);
    FILE *f = data_path(path, sizeof path, name) == 0 ? fopen(path, "re") : NULL;
    printf("session: the settings of air unit %s from now on%s\n", name + sizeof TG_FPVOS_UNIT_FILE, f ? "" : ", the defaults: it is new");
    while (f && fgets(line, sizeof line, f)) fpvos_unit_line(&u, line);
    if (f) fclose(f);
    for (size_t i = 0; i < FPVOS_UNIT_FILES; i++) if (data_put(k_fpvos_unit_file[i], u.file[i]) != 0) return -1;
    *writer = unit_write_page(&u);
    return *writer > 0 ? 1 : -1;
}

/* ---- the supervisor ---- */

/* The channel list, or another aircraft chosen in Select Aircraft, wants the session to end. */
static int left(void) {
    char p[320];
    return fpvos_run_file(p, sizeof p, TG_FPVOS_LEAVE_FILE) == 0 && unlink(p) == 0;
}

/* mode: the video to have the air unit send, NULL: whatever comes */
static pid_t child_start(const char *assets, int channel, int pair, const ar8030_picture_mode *mode) {
    char a[360], c[24], w[24], v[48];
    snprintf(a, sizeof a, "--assets=%s", assets);
    snprintf(c, sizeof c, "--channel=%d", channel);
    snprintf(w, sizeof w, "--width=auto:%d", fpvos_setting_width());
    /* All four antennas, at every width. No transmit while the contract has it off. */
    char *argv[12] = { (char *)"fpvos_view", (char *)"join", (char *)"--session", a, c };
    int n = 5;
    if (TG_S2DSP_TX_LIVE) argv[n++] = (char *)"--live-tx";
    argv[n++] = w;
    argv[n++] = (char *)"--quad";
    if (mode) {
        snprintf(v, sizeof v, "--video=%ux%u@%u", mode->width, mode->height, mode->fps);
        argv[n++] = v;
    }
    if (pair) argv[n++] = (char *)"--bind";
    argv[n] = NULL;
    fflush(stdout);
    const pid_t parent = getpid(), pid = fork();
    if (pid == 0) {
#ifdef __linux__
        (void)prctl(PR_SET_PDEATHSIG, SIGTERM); /* it must not go on without us */
#endif
        if (getppid() != parent) _exit(FPVOS_END_STOPPED);
        execv("/proc/self/exe", argv);
        _exit(127);
    }
    (void)setenv("FPVOS_RESTARTED", "1", 1); /* the next receiver of this session plays no start-up tune */
    return pid;
}

/* Its exit code, or minus the signal. Ends it on SIGTERM to us, or when left() says so. */
static int child_wait(pid_t pid) {
    int64_t asked = 0;
    int killed = 0;
    for (;;) {
        int st;
        const pid_t w = waitpid(pid, &st, WNOHANG);
        if (w == pid) return WIFEXITED(st) ? WEXITSTATUS(st) : -WTERMSIG(st);
        if (w < 0 && errno != EINTR) return -1;
        usleep(POLL_MS * 1000u);
        if (left()) {
            printf("session: another aircraft or channel was chosen\n");
            g_stop = 1;
        }
        if (g_stop && !asked) {
            asked = mono_ms();
            fpvos_session_status("amber", "Stopping", "Back to O4", "Stopping", -1);
            kill(pid, SIGTERM);
        } else if (asked && !killed && mono_ms() - asked > STOP_MS) {
            printf("session: the receiver hangs: killed\n");
            killed = 1;
            kill(pid, SIGKILL);
        }
    }
}

/* The receiver's own programs, the decoder's and the panel's guard, come to us when it is gone. No receiver is started before
 * they have ended: two decoders at a time can take the goggles down. 0, or -1 if one does not end. */
#define GONE_MS 10000
static int leftovers_wait(void) {
    const int64_t t0 = mono_ms();
    for (;;) {
        const pid_t w = waitpid(-1, NULL, WNOHANG);
        if (w < 0 && errno == ECHILD) return 0;
        if (w > 0) continue;
        if (mono_ms() - t0 > GONE_MS) return -1;
        usleep(5000);
    }
}

static const char *end_text(int code) {
    switch (code) {
    case FPVOS_END_RADIO:       return "The radio did not start";
    case FPVOS_END_STREAM:      return "The radio stopped";
    case FPVOS_END_NO_AIR_UNIT: return "No air unit heard";
    case FPVOS_END_PAIRING:     return "The air unit is in pairing mode";
    case FPVOS_END_LOST:        return "Air unit lost";
    case FPVOS_END_SCREEN:      return "The screen is in use";
    case FPVOS_END_SETTING:     return "Another setting";
    case FPVOS_END_NO_MODE:     return "The air unit has no such video mode";
    case FPVOS_END_MOVED:       return "Changing channel";
    case FPVOS_END_BIND:        return "Pairing changed";
    case FPVOS_END_DECODER:     return "The video decoder did not start";
    default:                    return "The receiver crashed";
    }
}

int cmd_session(int argc, char **argv) {
    int pair = argc > 2 && !strcmp(argv[2], "--pair");
    const char *why = NULL, *assets = getenv("TG_DATA_DIR");
    if (!assets || !*assets) assets = TG_PATH_DATA "/fpvos";
    if (fpvos_radio_claim(&why) != 0) {
        fprintf(stderr, "session: not started: %s\n", why);
        if (strcmp(why, "fpvOS already runs") != 0) { /* else the status is the other one's */
            fpvos_session_status_on();
            status_write(0, "red", "Not started", why, "Refused", -1);
        }
        return 1;
    }
    log_open();
    fpvos_session_status_on();
#ifdef __linux__
    (void)prctl(PR_SET_CHILD_SUBREAPER, 1); /* see leftovers_wait() */
#endif

    char channel_file[320] = "";
    (void)left(); /* meant for an earlier one */
    fpvos_setting_hud(assets);
    (void)fpvos_run_file(channel_file, sizeof channel_file, TG_FPVOS_CHANNEL_FILE);
    const char *name = pair ? "Pairing" : "Looking for the air unit";

    fpvos_session_policy policy = { 0 };
    const char *detail = name;
    arhome_pause();
    int code = FPVOS_END_STOPPED, again = 1;
    ar8030_picture_mode mode, missing = { 0 }; /* missing: the air unit does not have it */
    while (again && !g_stop) {
        fpvos_session_status("amber", "Starting", detail, "Starting", -1);
        /* Where the link was, for the receiver to look there first; an air unit that begins anew is on the first channel */
        const int last = fpvos_ch_file(channel_file), from = pair ? TG_FPVOS_PAIRING_CHANNEL : last > 0 ? last : TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
        fpvos_ch_note(channel_file, from);
        const int64_t t0 = mono_ms();
        (void)fpvos_setting_video(&mode);
        const pid_t pid = child_start(assets, from, pair, memcmp(&mode, &missing, sizeof mode) ? &mode : NULL);
        if (pid < 0) {
            printf("session: fork: %s\n", strerror(errno));
            code = -1;
            break;
        }
        code = child_wait(pid);
        if (leftovers_wait() != 0) {
            printf("session: a program of the receiver does not end: no other is started\n");
            code = FPVOS_END_DECODER;
            break;
        }
        if (g_stop) break;
        /* its decoder kept failing as a program of its own: from now on within the receiver, as before there was one */
        if (code == FPVOS_END_DECODER) (void)setenv(VIDEO_DEC_ENV, "here", 1);
        again = fpvos_session_again(&policy, code, mono_ms() - t0);
        detail = end_text(code);
        if (code == FPVOS_END_LOST || code == FPVOS_END_NO_MODE || code == FPVOS_END_MOVED) pair = 0; /* it was heard and has had its replies */
        if (code == FPVOS_END_BIND) pair = !pair;
        if (code == FPVOS_END_NO_MODE) missing = mode; /* rather another picture than none */
        if (code == FPVOS_END_SETTING) memset(&missing, 0, sizeof missing); /* chosen anew: worth another try */
        printf("session: the receiver ended with %d: %s%s\n", code, code ? detail : "stopped", again ? ", again" : "");
        fpvos_session_log_cap();
    }

    arhome_resume();
    (void)unlink(channel_file);

    /* A child that crashed or was killed left our firmware on the radio */
    int stuck = radio_taken() && fpvos_radio_stock() != 0;
    if (stuck) {
        printf("session: DJI's radio firmware did not come back: restart the goggles\n");
        status_write(0, "red", "Radio not restored", "Restart the goggles", "Failed", -1);
    } else if (!g_stop && code != FPVOS_END_STOPPED) {
        status_write(0, "red", "Failed", end_text(code), "Failed", -1);
    } else {
        char path[320];
        if (fpvos_run_file(path, sizeof path, TG_HOME_STATUS) == 0) (void)unlink(path);
    }
    printf("session: ended\n");
    return stuck || (!g_stop && code) ? 1 : 0;
}
