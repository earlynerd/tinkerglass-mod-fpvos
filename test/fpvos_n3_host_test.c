/*
 * fpvos_n3_host_test.c — what the programs on the goggles do differently on the Goggles N3: how a session starts its
 * receiver, what that transmits with, and where the mod's files are. Also, on both: which radio images are refused before
 * the radio is touched, and DJI's own radio left alone on USB. Nothing here opens a device: the paths are in a temporary directory and the Android calls are
 * stand-ins.
 *
 *   as the N3 image is shipped (transmit on), again with -DN3_TX_OFF (receive only), and with -DGOGGLES3 for the other goggles
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#undef NDEBUG
#include <assert.h>
#include <fcntl.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include "tg_contract.h"
#include "tg_fpvos_contract.h"

/* No path of the real radio: relative to the test's directory. */
#undef TG_PATH_RADIO_RESET
#undef TG_PATH_RADIO_POWER_1
#undef TG_PATH_RADIO_POWER_2
#undef TG_PATH_RADIO_CONSOLE
#undef TG_PATH_USB_SYSFS
#undef TG_PATH_USB_NODES
#define TG_PATH_RADIO_RESET   "reset"
#define TG_PATH_RADIO_POWER_1 "power1"
#define TG_PATH_RADIO_POWER_2 "power2"
#define TG_PATH_RADIO_CONSOLE "console"
#define TG_PATH_USB_SYSFS     "sys"
#define TG_PATH_USB_NODES     "nodes"

#undef TG_PLATFORM
#ifdef GOGGLES3
#define NAME "Goggles 3"
#define TG_PLATFORM "zv902"
#else /* the checked-in header is the Goggles 3's; these are contract.json's for the N3 */
#define TG_PLATFORM "zv300"
#undef TG_S2DSP_BOARD_N3
#undef TG_S2DSP_TX_LIVE
#undef TG_S2DSP_TX_SAFE_GAIN_MAX
#undef TG_PATHS_VIEW_BIN
#define TG_S2DSP_BOARD_N3 1
#define TG_S2DSP_TX_SAFE_GAIN_MAX 21
#undef TG_S2DSP_FEM_5G_TX
#define TG_S2DSP_FEM_5G_TX 20
#define TG_PATHS_VIEW_BIN "/vendor/tg_fpvos_fpvos_view"
#ifdef N3_TX_OFF
#define NAME "N3, receive only"
#define TG_S2DSP_TX_LIVE 0
#else
#define NAME "N3"
#define TG_S2DSP_TX_LIVE 1
#endif
#endif

/* Android's properties: the first thing a load does is to stop DJI's radio service. Here that fails, so it ends there. */
#define PROP_VALUE_MAX 92
static int g_props, g_nodes;
static int __system_property_set(const char *k, const char *v) { (void)k; (void)v; g_props++; return -1; }
static int __system_property_get(const char *k, char *v) { (void)k; v[0] = 0; return 0; }

static int test_open(const char *path, int flags, ...) {
    va_list ap;
    va_start(ap, flags);
    const int mode = (flags & O_CREAT) ? va_arg(ap, int) : 0;
    va_end(ap);
    if (!strncmp(path, TG_PATH_USB_NODES "/", sizeof TG_PATH_USB_NODES)) g_nodes++;
    return open(path, flags, mode);
}

static int g_args = -1; /* where the receiver's arguments go */
static int test_execv(const char *path, char *const argv[]) {
    (void)path;
    for (int i = 0; argv[i]; i++) dprintf(g_args, " %s", argv[i]);
    dprintf(g_args, " ");
    _exit(0);
}

#define __ANDROID__ 1 /* the loader is only built for the goggles */
#define open test_open
#define execv test_execv
#undef _DEFAULT_SOURCE /* s2_loader.c defines it itself */
#include "../service/s2_loader.c"
#include "../service/fpvos_session.c"
#undef open
#undef execv
#undef __ANDROID__
#include "../preload/fpvos_paths.h"
#include "fpvos_join_defaults.h"

volatile sig_atomic_t g_stop;
const char *fpvos_run_root(void) { return "."; }

/* Did the load get as far as DJI's radio service? */
static int touches(const s2_load_plan *p) {
    g_props = g_nodes = 0;
    assert(s2_radio_load_volatile(p, NULL) < 0);
    assert(g_nodes == 0);
    return g_props != 0;
}

/* Only our own AP and L1C can be given, and only at a size they can have. */
static void loader(void) {
    static const uint8_t img[512];
    const s2_load_plan own = { .ap = img, .ap_len = sizeof img, .l1c = img, .l1c_len = sizeof img };
    assert(touches(&own));

    s2_load_plan bad = own;
    bad.ap_len = 255;
    assert(!touches(&bad));
    bad.ap_len = (size_t)TG_S2DSP_AP_STANDALONE_MAX + 1u;
    assert(!touches(&bad));
    bad = own, bad.ap = NULL;
    assert(!touches(&bad));
    bad = own, bad.l1c = NULL;
    assert(!touches(&bad));
    bad = own, bad.l1c_len = 0;
    assert(!touches(&bad));
    assert(!touches(NULL));
}

static void put(const char *path, const char *text) {
    FILE *f = fopen(path, "w");
    assert(f && fputs(text, f) >= 0 && fclose(f) == 0);
}

/* DJI's radio on USB, as after a session: it is not even opened. */
static void bridge(void) {
    int in = 0, out = 0;
    assert(mkdir("sys", 0755) == 0 && mkdir("sys/1-1", 0755) == 0 && mkdir("nodes", 0755) == 0 && mkdir("nodes/001", 0755) == 0);
    put("sys/1-1/idVendor", "2ca3\n");
    put("sys/1-1/idProduct", "1020\n");
    put("sys/1-1/busnum", "1\n");
    put("sys/1-1/devnum", "2\n");
    put("nodes/001/002", "");
    g_nodes = 0;
    assert(bridge_open(&in, &out) < 0);
    assert(g_nodes == 0);
    /* our own AP is, on both */
    char id[16];
    snprintf(id, sizeof id, "%04x\n", (unsigned)TG_S2DSP_USB_VID);
    put("sys/1-1/idVendor", id);
    snprintf(id, sizeof id, "%04x\n", (unsigned)TG_S2DSP_USB_PID);
    put("sys/1-1/idProduct", id);
    g_nodes = 0;
    assert(bridge_open(&in, &out) < 0 && g_nodes == 1); /* a plain file cannot be claimed */
}

static const char *receiver_args(int pair, unsigned fps) {
    static char b[1024];
    int p[2], st;
    assert(pipe(p) == 0);
    g_args = p[1];
    const ar8030_picture_mode mode = { .width = fps ? 1280u : 0u, .height = fps ? 720u : 0u, .fps = fps };
    const pid_t pid = child_start("/assets", 24, pair, fps ? &mode : NULL);
    assert(pid > 0);
    close(p[1]);
    size_t n = 0;
    ssize_t k;
    while (n < sizeof b - 1 && (k = read(p[0], b + n, sizeof b - 1 - n)) > 0) n += (size_t)k;
    b[n] = 0;
    close(p[0]);
    assert(waitpid(pid, &st, 0) == pid && WIFEXITED(st) && WEXITSTATUS(st) == 0);
    return b;
}

static void receiver_start(void) {
    setenv("FPVOS_SETTINGS", "no-such-file", 1);
    for (int pair = 0; pair < 2; pair++) {
        const char *a = receiver_args(pair, 0u);
        assert(!strncmp(a, " fpvos_view join --session ", 27) && strstr(a, " --assets=/assets ") && strstr(a, " --channel=24 "));
        assert(strstr(a, " --width=auto:40 "));
        assert(strstr(a, " --quad "));
        assert(!!strstr(a, " --bind ") == pair);
        assert(!!strstr(a, " --live-tx ") == !!TG_S2DSP_TX_LIVE);
        /* gain and front end are join's own defaults (join_defaults()); nothing that join no longer takes */
        assert(!strstr(a, " --fem2=") && !strstr(a, " --tx-gain=") && !strstr(a, " --l1c-lite"));
        assert(!strstr(a, " --video="));
    }
    /* a chosen resolution */
    const char *a = receiver_args(1, 90u);
    assert(strstr(a, " --video=1280x720@90 "));
}

static void join_defaults(void) {
    ar8030_s2_rfc_tx_fe_opts fe;
    uint8_t gain = 0xffu;
    memset(&fe, 0, sizeof fe);
    fpvos_join_tx_defaults(&fe, &gain, TG_S2DSP_BOARD_N3);
    assert(fe.fem_bank1_en && fe.fem_bank1_tx == TG_S2DSP_FEM_5G_TX && fe.fem_bank1_rx == TG_S2DSP_FEM_5G_RX);
#if TG_S2DSP_BOARD_N3
    for (unsigned g = 0u; g < 256u; g++) assert(fpvos_tx_gain_allowed((uint8_t)g, 1) == (g <= TG_S2DSP_TX_SAFE_GAIN_MAX));
    assert(gain == TG_S2DSP_TX_SAFE_GAIN_MAX && !fe.fem_bank2_en && fe.tx_off_first && fe.rx_off == 2u && !fe.rx_mute);
    assert(fe.fem_bank1_tx == 0x14u && fe.fem_bank1_rx == 0x4bu);
#else
    assert(gain == 0x15u && fe.fem_bank2_en && !fe.tx_off_first && !fe.rx_off && fe.rx_mute);
    assert(fe.fem_bank1_tx == 0x57u && fe.fem_bank1_rx == 0x4bu);
#endif
    /* the session's --width needs this on either goggles */
    assert(fpvos_join_reply_muted(&fe, 1u, TG_S2DSP_BOARD_N3));
}

static void paths(void) {
    char b[300];
    unsetenv("TG_CURRENT_DIR");
    assert(!strcmp(fpvos_current_dir(), TG_PATH_CURRENT));
    setenv("TG_CURRENT_DIR", "", 1);
    assert(!strcmp(fpvos_current_dir(), TG_PATH_CURRENT));
    setenv("TG_CURRENT_DIR", "relative", 1);
    assert(!strcmp(fpvos_current_dir(), TG_PATH_CURRENT));
    setenv("TG_CURRENT_DIR", "/data/x", 1);
    assert(!strcmp(fpvos_current_dir(), "/data/x"));
    assert(!strcmp(fpvos_view_bin(b, sizeof b, "/m"), TG_S2DSP_BOARD_N3 ? "/vendor/tg_fpvos_fpvos_view" : "/m/bin/fpvos_view"));
}

int main(void) {
    char root[] = "/tmp/fpvos_n3_XXXXXX", cmd[80];
    assert(mkdtemp(root) && chdir(root) == 0);
    loader();
    bridge();
    receiver_start();
    join_defaults();
    paths();
    snprintf(cmd, sizeof cmd, "rm -rf '%s'", root);
    assert(chdir("/") == 0 && system(cmd) == 0);
    printf("fpvos_n3_host_test (%s): OK\n", NAME);
    return 0;
}
