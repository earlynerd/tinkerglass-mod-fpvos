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
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#ifdef __linux__
#include <linux/input.h>
#include <sys/prctl.h>
#endif

#include "fpvos_view_internal.h"
#include "fpvos_channels.h"
#include "tg_contract.h"
#include "tg_fpvos_contract.h"
#include "tg_status.h"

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

/* ---- who has the radio ---- */

int fpvos_radio_claim(const char **why) {
    char path[320];
    *why = "cannot create the lock file";
    snprintf(path, sizeof path, "%s/%s", fpvos_run_root(), TG_FPVOS_OPEN_OFDM_LOCK);
    if (fpvos_lock_held(TG_PATH_ANALOG_DIR "/" TG_FPVOS_ANALOG_LOCK)) { *why = "Analog has the radio"; return -1; }
    if (fpvos_lock_held(path)) { *why = "OpenOFDM has the radio"; return -1; }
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

/* ---- the BACK button ---- */

#ifdef __linux__
static int run_path_exists(const char *name) {
    char p[320];
    snprintf(p, sizeof p, "%s/%s", fpvos_run_root(), name);
    return access(p, F_OK) == 0;
}

/* BACK is ours only over our picture, and not while DJI's menus or a tinkerglass page are open. */
static int back_is_ours(void) {
    char p[320];
    snprintf(p, sizeof p, "%s/%s", fpvos_run_root(), TG_FILE_POPUP_LOCK);
    return run_path_exists(TG_FILE_GUI_HIDDEN) && !run_path_exists(TG_FILE_UI_BUSY) && !fpvos_lock_held(p);
}

#endif

static int back_pressed(int fd, int wait_ms) {
#ifdef __linux__
    struct pollfd p = { .fd = fd, .events = POLLIN };
    if (fd >= 0) {
        if (poll(&p, 1, wait_ms) <= 0) return 0;
        struct input_event ev[16];
        const ssize_t n = read(fd, ev, sizeof ev);
        if (n > 0) {
            for (size_t i = 0; i < (size_t)n / sizeof ev[0]; i++)
                if (ev[i].type == EV_KEY && ev[i].value == 1 && ev[i].code == TG_KEY_BACK_CODE && back_is_ours()) return 1;
            return 0;
        }
    }
#endif
    (void)fd;
    usleep((useconds_t)wait_ms * 1000u);
    return 0;
}

/* ---- the supervisor ---- */

/* The channel list, or another aircraft chosen in Select Aircraft, wants the session to end. */
static int left(void) {
    char p[320];
    return fpvos_run_file(p, sizeof p, TG_FPVOS_LEAVE_FILE) == 0 && unlink(p) == 0;
}

static pid_t child_start(const char *assets, int channel, int pair) {
    char a[360], c[24];
    snprintf(a, sizeof a, "--assets=%s", assets);
    snprintf(c, sizeof c, "--channel=%d", channel);
    /* what works on the bench, see docs/status.md */
    const char *l1c_stock = getenv("FPVOS_L1C_STOCK");
    const int use_l1c_lite = !(l1c_stock && l1c_stock[0] && l1c_stock[0] != '0');
    char *argv[14];
    int n = 0;
    argv[n++] = (char *)"fpvos_view";
    argv[n++] = (char *)"join";
    argv[n++] = (char *)"--session";
    argv[n++] = a;
    argv[n++] = c;
    argv[n++] = (char *)"--live-tx";
    argv[n++] = (char *)"--tx-gain=0x15";
    argv[n++] = (char *)"--fem2=01:02";
    argv[n++] = (char *)"--ant=1";
    argv[n++] = (char *)"--ul-us=3285";
    if (use_l1c_lite) argv[n++] = (char *)"--l1c-lite";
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
    return pid;
}

/* Its exit code, or minus the signal. Ends it when *stop is set or BACK is pressed. */
static int child_wait(pid_t pid, int keys) {
    int64_t asked = 0;
    int killed = 0;
    for (;;) {
        int st;
        const pid_t w = waitpid(pid, &st, WNOHANG);
        if (w == pid) return WIFEXITED(st) ? WEXITSTATUS(st) : -WTERMSIG(st);
        if (w < 0 && errno != EINTR) return -1;
        if (back_pressed(keys, POLL_MS)) {
            printf("session: BACK\n");
            g_stop = 1;
        }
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

static const char *end_text(int code) {
    switch (code) {
    case FPVOS_END_RADIO:       return "The radio did not start";
    case FPVOS_END_STREAM:      return "The radio stopped";
    case FPVOS_END_NO_AIR_UNIT: return "No air unit heard";
    case FPVOS_END_PAIRING:     return "The air unit is in pairing mode";
    case FPVOS_END_LOST:        return "Air unit lost";
    case FPVOS_END_SCREEN:      return "The screen is in use";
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

    (void)left(); /* meant for an earlier one */
    const int ch = fpvos_ch_load(assets);
    char name[48];
    snprintf(name, sizeof name, "%sCH %d", pair ? "Pairing on " : "", ch);
    const int keys = open("/dev/input/" TG_KEY_BACK_DEV, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (keys < 0) printf("session: no BACK button: %s\n", strerror(errno));

    fpvos_session_policy policy = { 0 };
    const char *detail = name;
    int code = FPVOS_END_STOPPED, again = 1;
    while (again && !g_stop) {
        fpvos_session_status("amber", "Starting", detail, "Starting", -1);
        const int64_t t0 = mono_ms();
        const pid_t pid = child_start(assets, ch, pair);
        if (pid < 0) {
            printf("session: fork: %s\n", strerror(errno));
            code = -1;
            break;
        }
        code = child_wait(pid, keys);
        if (g_stop) break;
        again = fpvos_session_again(&policy, code, mono_ms() - t0);
        detail = end_text(code);
        if (code == FPVOS_END_LOST) pair = 0; /* it was heard and has had its replies */
        printf("session: the receiver ended with %d: %s%s\n", code, code ? detail : "stopped", again ? ", again" : "");
        fpvos_session_log_cap();
    }
    if (keys >= 0) close(keys);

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
