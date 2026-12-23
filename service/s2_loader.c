/*
 * s2_loader.c — Volatile Sparrow2 (C5) bootloader/LK staging and stock recovery.
 *
 * Bootloader USB handshake & LK console staging adapted from tinkerglass
 * mods/analog/view/load.c (AGPL-3.0-or-later) / OpenDJI (MIT).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include "s2_loader.h"
#include "fpvos_bins_sched.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#ifdef __linux__
#include <linux/usbdevice_fs.h>
#include <sys/ioctl.h>
#endif
#ifdef __ANDROID__
#include <sys/system_properties.h>
#include "fpvos_l1c_lite.h"
#include "tg_contract.h"
#include "tg_fpvos_contract.h"
_Static_assert((uint32_t)TG_S2DSP_L1C_LITE_MAGIC == FPVOS_L1C_MAGIC, "l1c_lite_magic mismatch");
_Static_assert((uint32_t)TG_S2DSP_L1C_DTCM_GLOBAL == FPVOS_L1C_MBOX_GLOBAL, "l1c_dtcm_global mismatch");
#endif

static uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

_Static_assert(S2_FIQ_WORDS_OFF + 16u <= S2_WIRE_WORDS_TLM && S2_WIRE_WORDS_TLM + S2_WIRE_TLM_BYTES + 4u <= S2_WIRE_WORDS, "short slot");

/* A slot's size on USB, by its head. What our DSP image has worked on is short. */
static size_t slot_wire_bytes(const uint8_t *slot) {
    const uint32_t n = rd_le32(slot + 28u);
    if (n == S2_FIQ_WORDS_BYTES || n == S2_FIQ_SEEK_BYTES) return S2_WIRE_WORDS;
    return n == S2_FIQ_DDC_BYTES || n == S2_FIQ_BINS_BYTES ? S2_FIQ_SLOT_BYTES / 2u : S2_FIQ_SLOT_BYTES;
}

/* 16 scheduler telemetry words (+4 AP extras from CMD_SCHED_CTL), see fpvos_tx_sched.h. */
static void sched_tlm_parse(const uint32_t *w, size_t nwords, s2_sched_tlm *out) {
    memset(out, 0, sizeof *out);
    if (nwords < 16u) return;
    out->cur_gen = w[0];   out->next_tx = w[1];   out->next_frac = w[2]; out->consume_seq = w[3];
    out->fires = w[4];     out->misses = w[5];    out->late = w[6];
    out->last_bb28 = w[7]; out->last_wait = w[8]; out->last_slot = w[9];
    out->hb_seen = w[10];  out->hb_age = w[11];   out->wd_trips = w[12]; out->done = w[13];
    out->enabled = (w[14] == 0x31535854u);
    out->slot_state[0] = w[15] & 0xfu;
    out->slot_state[1] = (w[15] >> 4) & 0xfu;
    out->slot_seq_lo[0] = (w[15] >> 8) & 0x3fffu;
    out->slot_seq_lo[1] = (w[15] >> 22) & 0x3ffu;
    if (nwords >= 20u) {
        out->duplex_writes = w[16]; out->duplex_rejects = w[17];
        out->txdfe_hold = w[18];    out->heartbeat = w[19];
    }
}

#ifdef __ANDROID__

#define AGENT_PROP "dji.sdrs_agent_service"
#define AGENT_SVC  "init.svc.dji_sdrs_agent"
#define AGENT_MS   3000

#define FW_DIR     TG_PATH_RADIO_FIRMWARE "/"
#define SET_DIR    TG_PATH_RADIO_FIRMWARE_SET "/"
#define CALI_DIR   TG_PATH_RADIO_CALIBRATION "/"

/* Goggles 3 fw 01.00.1600 volatile RAM staging addresses (matches mods/analog). */
#define S2_HOOK_AT         0x00051000u
#define S2_HOOK_MAX        0x00006000u
#define S2_START_SLOT      0x00000898u
#define S2_START_WORD      0x0000a625u
#define S2_L1C_IPC_STOCK   0xfa9df00bu /* bl #0x73062822 at 0x730572e4 (zv902 01.00.1600) */
#define S2_L1C_IPC_PATCHED 0xfe8cf011u /* bl #0x73069000 at 0x730572e4 */
#define S2_L1C_RFC_STOCK   0xfc38f7f5u /* bl #0x0000d330 at 0x71017abc (zv902 01.00.1600) */
#define S2_L1C_RFC_PATCHED 0xfaa0f035u /* bl #0x0004d000 at 0x71017abc */
#define S2_L1C_RXDFE_PATCH 0xfee7f037u /* bl #0x0004d010 at 0x7101523e (halfword-aligned) */
#define S2_L1C_SCAN_STOCK  0x45497b61u /* ldrb r1,[r4,#0xd]; cmp r1,r9 at 0x7302a878 */
#define S2_L1C_SCAN_PATCH  0xfbc8f03eu /* bl #0x7306900c (fpvos_l1c_scan_lock_entry) */
#define S2_DOWNLOAD_BUF    0x61128000u
#define S2_LK_AFTER_AP     0x6110bcc9u

static const struct { const char *part, *file; } k_stage[] = {
    { "modem-pub_key",         FW_DIR  "bootarea.img" },
    { "modem-sparrow-scp",     SET_DIR "scp.img" },
    { "modem-sparrow-info",    SET_DIR "share_info.bin" },
    { "modem-sparrow-amt",     CALI_DIR "amt.bin" },
    { "modem-sparrow-pwr",     SET_DIR "pwr.bin" },
    { "modem-sparrow-cpnvram", SET_DIR "cp_nvram.bin" },
    { "modem-sparrow-rfnvram", CALI_DIR "rf_nvram.bin" },
    { "modem-sparrow-ipc",     SET_DIR "ipc.bin" },
    { "modem-sparrow-dsp",     SET_DIR "dsp.img" },
    { "modem-sparrow-l1c",     SET_DIR "l1c.img" },
    { "modem-sparrow-cp",      SET_DIR "cp.img" },
    { "modem-sparrow-ap",      SET_DIR "ap.img" },
};

/* Minimal cold-boot staging for standalone fpvos_l1c_standalone.bin (zero stock l1c/cp/dsp). */
static const struct { const char *part, *file; } k_stage_l1c_lite[] = {
    { "modem-pub_key",         FW_DIR  "bootarea.img" },
    { "modem-sparrow-scp",     SET_DIR "scp.img" },
    { "modem-sparrow-info",    SET_DIR "share_info.bin" },
    { "modem-sparrow-amt",     CALI_DIR "amt.bin" },
    { "modem-sparrow-rfnvram", CALI_DIR "rf_nvram.bin" },
    { "modem-sparrow-ipc",     SET_DIR "ipc.bin" },
};

/* Calibrated 5725-5875 MHz RFIC band entry widened to 5470-5970 MHz (fpvOS CH 15..28). */
static const struct { uint32_t addr, stock, wide; } k_band_5g[] = {
    { 0x71047078u, 0x09ea08ecu, 0x00000000u }, { 0x71047084u, 0x0a8009ebu, 0x0adf08ecu },
    { 0x71047088u, 0x00575d3cu, 0x00537924u }, { 0x71047090u, 0x0ab30a81u, 0x00000000u },
    { 0x710493f4u, 0x08ec0888u, 0x00000888u }, { 0x710493f8u, 0x0a8109ebu, 0x000008ecu },
    { 0x71049408u, 0x009600ffu, 0x01f40000u }, { 0x7104940cu, 0x02270032u, 0x02270000u },
};

static uint64_t mono_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static int s2_fail(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "s2_loader: ");
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
    va_end(ap);
    return -1;
}

static int usb_find(int vid, int pid, char path[64]) {
    DIR *d = opendir(TG_PATH_USB_SYSFS);
    path[0] = 0;
    if (!d) return 0;
    struct dirent *e;
    while (!path[0] && (e = readdir(d))) {
        if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;
        static const char *const k_files[4] = { "idVendor", "idProduct", "busnum", "devnum" };
        long vals[4] = { -1, -1, -1, -1 };
        for (int i = 0; i < 4; i++) {
            char p[300], b[24] = "";
            snprintf(p, sizeof p, TG_PATH_USB_SYSFS "/%s/%s", e->d_name, k_files[i]);
            int fd = open(p, O_RDONLY | O_CLOEXEC);
            ssize_t n = (fd >= 0) ? read(fd, b, sizeof b - 1) : -1;
            if (fd >= 0) close(fd);
            if (n > 0) vals[i] = strtol(b, NULL, i < 2 ? 16 : 10);
        }
        if (vals[0] == vid && vals[1] == pid) {
            snprintf(path, 64, TG_PATH_USB_NODES "/%03ld/%03ld", vals[2], vals[3]);
        }
    }
    closedir(d);
    return path[0] != 0;
}

static int usb_wait(int vid, int pid, int ms, const volatile int *stop) {
    uint64_t end = mono_us() + (uint64_t)ms * 1000u;
    do {
        char path[64];
        if (usb_find(vid, pid, path)) {
            int fd = open(path, O_RDWR | O_CLOEXEC);
            unsigned iface = 0;
            if (fd >= 0 && (pid == 0x1020 || ioctl(fd, USBDEVFS_CLAIMINTERFACE, &iface) == 0)) return fd;
            if (fd >= 0) close(fd);
        }
        usleep(50000);
    } while (mono_us() < end && (!stop || !*stop));
    return -1;
}

static int usb_bulk(int fd, int ep, const void *data, unsigned len, unsigned ms) {
    struct usbdevfs_bulktransfer b = { .ep = (unsigned)ep, .len = len, .timeout = ms, .data = (void *)data };
    return ioctl(fd, USBDEVFS_BULK, &b);
}

static uint8_t *slurp_file(const char *path, size_t max, size_t *out_len) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return NULL;
    uint8_t *buf = calloc(1, max + 4u);
    size_t got = 0;
    ssize_t n = 0;
    while (buf && got <= max && (n = read(fd, buf + got, max + 1u - got)) > 0) got += (size_t)n;
    close(fd);
    if (buf && n >= 0 && got > 0 && got <= max) {
        *out_len = got;
        return buf;
    }
    free(buf);
    return NULL;
}

static int send_bootloader(int fd) {
    size_t n = 0;
    uint8_t *b = slurp_file(FW_DIR "bootarea.img", 0x38000u, &n);
    if (!b) return s2_fail("cannot read bootarea.img");

    uint32_t sum = 0;
    for (size_t i = 0; i + 3u < n; i += 4u) sum += rd_le32(b + i);
    uint32_t hello = 0x7c2a5260u;
    uint32_t hdr[4] = { 0x7c2a5242u, (uint32_t)n, sum, 0x7c2a5242u + (uint32_t)n + sum };
    uint8_t r[512];
    int ok = usb_bulk(fd, 0x01, &hello, 4, 2000) == 4 && usb_bulk(fd, 0x81, r, sizeof r, 3000) > 0 && r[0] == 'D' &&
             usb_bulk(fd, 0x01, hdr, 16, 3000) == 16 && usb_bulk(fd, 0x81, r, sizeof r, 3000) > 0 && r[0] == 'J' &&
             usb_bulk(fd, 0x01, b, (unsigned)n, 8000) == (int)n && usb_bulk(fd, 0x81, r, sizeof r, 5000) > 0 && r[0] == 'I';
    free(b);
    return ok ? 0 : s2_fail("Sparrow2 ROM rejected bootloader");
}

static int fb_expect(int fd, const char *want, unsigned ms) {
    char r[513];
    for (int i = 0; i < 64; i++) {
        int n = usb_bulk(fd, 0x81, r, sizeof r - 1u, ms);
        if (n < 4) return -1;
        r[n] = 0;
        if (!strncmp(r, want, 4)) return 0;
        if (strncmp(r, "INFO", 4)) return s2_fail("fastboot: %.60s", r);
    }
    return -1;
}

static int fb_send(int fd, const char *part, const uint8_t *b, size_t n) {
    char cmd[80];
    snprintf(cmd, sizeof cmd, "download:%08x", (unsigned)n);
    if (usb_bulk(fd, 0x01, cmd, (unsigned)strlen(cmd), 3000) < 0 || fb_expect(fd, "DATA", 5000) < 0) return -1;
    for (size_t off = 0; off < n;) {
        unsigned chunk = (n - off > 16384u) ? 16384u : (unsigned)(n - off);
        int k = usb_bulk(fd, 0x01, b + off, chunk, 10000);
        if (k <= 0) return -1;
        off += (size_t)k;
    }
    if (fb_expect(fd, "OKAY", 10000) < 0) return -1;
    if (!part) return 0;
    snprintf(cmd, sizeof cmd, "flash:%s", part);
    return (usb_bulk(fd, 0x01, cmd, (unsigned)strlen(cmd), 3000) < 0) ? -1 : fb_expect(fd, "OKAY", 15000);
}

static int fb_file(int fd, const char *part, const char *path) {
    size_t n = 0;
    uint8_t *b = slurp_file(path, 0xfffffu, &n);
    if (!b) return s2_fail("cannot read %s", path);
    int r = fb_send(fd, part, b, n);
    free(b);
    return r < 0 ? s2_fail("fastboot flash:%s failed", part) : 0;
}

static int lk_open(void) {
    int fd = open(TG_PATH_RADIO_CONSOLE, O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    struct termios t;
    if (fd < 0 || tcgetattr(fd, &t) < 0) {
        if (fd >= 0) close(fd);
        return s2_fail("open %s: %s", TG_PATH_RADIO_CONSOLE, strerror(errno));
    }
    cfmakeraw(&t);
    cfsetspeed(&t, B921600);
    t.c_cflag |= CLOCAL | CREAD;
    tcsetattr(fd, TCSANOW, &t);
    return fd;
}

static int lk_read_prompt(int fd, char *out, size_t max, int ms) {
    uint64_t end = mono_us() + (uint64_t)ms * 1000u;
    size_t n = 0;
    while (mono_us() < end) {
        struct pollfd p = { .fd = fd, .events = POLLIN };
        if (poll(&p, 1, 20) <= 0) {
            if (n >= 2 && !memcmp(out + n - 2, "] ", 2)) return 1;
            continue;
        }
        ssize_t k = read(fd, out + n, max - 1u - n);
        if (k > 0) n += (size_t)k;
        if (n > max - 256u) {
            memmove(out, out + n - 256u, 256u);
            n = 256u;
        }
        out[n] = 0;
    }
    return 0;
}

static int lk_cmd(int fd, char *out, size_t max, const char *fmt, ...) {
    char buf[96];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf - 1u, fmt, ap);
    va_end(ap);
    buf[n++] = '\r';
    tcflush(fd, TCIFLUSH);
    out[0] = 0;
    if (write(fd, buf, (size_t)n) != n) return -1;
    return lk_read_prompt(fd, out, max, 600) ? 0 : s2_fail("LK timeout (%.*s)", n - 1, buf);
}

static int lk_read_word(int fd, uint32_t addr, uint32_t *val) {
    char out[1024], tag[16];
    if (lk_cmd(fd, out, sizeof out, "dw 0x%x 4", addr) < 0) return -1;
    snprintf(tag, sizeof tag, "0x%08x:", addr);
    for (char *q = out; *q; q++) if (*q >= 'A' && *q <= 'F') *q = (char)(*q + 32);
    char *p = strstr(out, tag);
    if (!p) return -1;
    *val = (uint32_t)strtoul(p + strlen(tag), NULL, 16);
    return 0;
}

static int lk_read_3words(int fd, uint32_t addr, uint32_t *w0, uint32_t *w1, uint32_t *w2) {
    char out[1024], tag[16];
    if (lk_cmd(fd, out, sizeof out, "dw 0x%x 12", addr) < 0) return -1;
    snprintf(tag, sizeof tag, "0x%08x:", addr);
    for (char *q = out; *q; q++) if (*q >= 'A' && *q <= 'F') *q = (char)(*q + 32);
    char *p = strstr(out, tag);
    if (!p) return -1;
    char *cur = p + strlen(tag), *end = NULL;
    *w0 = (uint32_t)strtoul(cur, &end, 16);
    if (!end || end == cur) return -1;
    cur = end;
    *w1 = (uint32_t)strtoul(cur, &end, 16);
    if (!end || end == cur) return -1;
    cur = end;
    *w2 = (uint32_t)strtoul(cur, &end, 16);
    if (!end || end == cur) return -1;
    return 0;
}
static int lk_write_word(int fd, uint32_t addr, uint32_t val) {
    char out[512];
    return lk_cmd(fd, out, sizeof out, "mw 0x%x 0x%08x", addr, val);
}

static int set_agent(int on, int ms) {
    char v[PROP_VALUE_MAX];
    if (__system_property_set(AGENT_PROP, on ? "1" : "0") != 0)
        return s2_fail("cannot %s dji_sdrs_agent", on ? "start" : "stop");
    for (int t = 0;; t += 50) {
        if (__system_property_get(AGENT_SVC, v) > 0 && !strcmp(v, on ? "running" : "stopped")) return 0;
        if (t >= ms) return -1;
        usleep(50000);
    }
}

static void ensure_power(const char *pin) {
    int fd = open(pin, O_RDWR | O_CLOEXEC);
    if (fd < 0) return;
    char v = '1';
    if (pread(fd, &v, 1, 0) == 1 && v == '0') (void)pwrite(fd, "1", 1, 0);
    close(fd);
}

static int reset_radio(int wait_ms) {
    int fd = open(TG_PATH_RADIO_RESET, O_WRONLY | O_CLOEXEC);
    if (fd < 0) return s2_fail("open %s: %s", TG_PATH_RADIO_RESET, strerror(errno));
    int ok = write(fd, "0", 1) == 1;
    ensure_power(TG_PATH_RADIO_POWER_1);
    ensure_power(TG_PATH_RADIO_POWER_2);
    usleep(20000);
    ok &= write(fd, "1", 1) == 1;
    close(fd);
    char path[64];
    for (int i = 0; i < wait_ms / 20 &&
         (usb_find(0x2ca3, 0x1020, path) || usb_find((int)TG_S2DSP_USB_VID, (int)TG_S2DSP_USB_PID, path));
         i++) {
        usleep(20000);
    }
    return ok ? 0 : -1;
}

int s2_radio_stock(int wait) {
    (void)set_agent(0, wait ? AGENT_MS : 500);
    if (reset_radio(wait ? 2000 : 300) < 0) return -1;
    if (set_agent(1, wait ? AGENT_MS : 500) < 0) return -1;
    if (!wait) return 0;
    int fd = usb_wait(0x2ca3, 0x1020, 20000, NULL);
    if (fd < 0) return s2_fail("stock radio did not re-enumerate");
    close(fd);
    return 0;
}

int s2_radio_load_volatile(const s2_load_plan *plan, const volatile int *stop) {
    if (!plan) return -1;
    if (plan->ap_standalone) {
        if (!plan->ap_hook || plan->ap_hook_len < 256u ||
            plan->ap_hook_len > (size_t)TG_S2DSP_AP_STANDALONE_MAX) {
            return s2_fail("standalone AP image size invalid (%zu B, max %u B)",
                           plan->ap_hook_len, (unsigned)TG_S2DSP_AP_STANDALONE_MAX);
        }
    } else if (plan->ap_hook && plan->ap_hook_len > S2_HOOK_MAX) {
        return s2_fail("AP hook exceeds 24 KiB budget");
    }
    if (set_agent(0, AGENT_MS) < 0) return -1;
    if (reset_radio(2000) < 0) return -1;

    int fd = usb_wait(0x2ca3, 0x0040, 8000, stop);
    if (fd < 0) return s2_fail("Sparrow2 ROM did not enumerate");
    int r = send_bootloader(fd);
    close(fd);
    if (r < 0) return -1;

    fd = usb_wait(0x18d1, 0xd00d, 8000, stop);
    if (fd < 0) return s2_fail("Sparrow2 LK fastboot did not enumerate");

    int tty = lk_open();
    char out[1024];
    r = -1;
    if (tty < 0) goto done;

    for (int i = 0; i < 8 && r < 0; i++) {
        if (write(tty, "\r", 1) != 1) break;
        r = lk_read_prompt(tty, out, sizeof out, 300) ? 0 : -1;
    }
    if (r < 0) { s2_fail("no LK console prompt"); goto done; }
    r = -1;

    /* Hold boot after stock ap.img only when flashing stock ap.img (standalone AP skips ap.img). */
    if (!plan->ap_standalone) {
        if (lk_cmd(tty, out, sizeof out, "mb 0x%x 0x57", S2_LK_AFTER_AP) < 0) goto done;
    }

    /* Standalone L1C path (FPVOS_L1C_LITE=1 / --l1c-lite): zero stock l1c/cp/dsp (and zero stock ap when ap_standalone). */
    if (plan->l1c_standalone && plan->l1c_standalone_len > 0u) {
        if (plan->l1c_standalone_len > 65536u) {
            s2_fail("standalone L1C image exceeds 64 KiB budget");
            goto done;
        }
        for (size_t i = 0; i < sizeof k_stage_l1c_lite / sizeof *k_stage_l1c_lite; i++) {
            if ((stop && *stop) || fb_file(fd, k_stage_l1c_lite[i].part, k_stage_l1c_lite[i].file) < 0) goto done;
        }
        /* Zero shared L1C control/RFC/TXDFE/sched SHARERAM blocks (0x733f8100..0x733f86ff). */
        uint8_t zeros[1536];
        memset(zeros, 0, sizeof zeros);
        uint32_t l1c_ctrl = (uint32_t)TG_S2DSP_L1C_CTRL_BASE;
        uint32_t l1c_itcm = (uint32_t)TG_S2DSP_L1C_ITCM_GLOBAL;
        uint32_t l1c_dtcm = (uint32_t)TG_S2DSP_L1C_DTCM_GLOBAL;
        size_t slen = (plan->l1c_standalone_len + 0xfffu) & ~(size_t)0xfffu;
        uint32_t vec0 = rd_le32(plan->l1c_standalone), vec1 = rd_le32(plan->l1c_standalone + 4u);
        uint32_t rb0 = 0u, rb1 = 0u;
        if (fb_send(fd, NULL, zeros, sizeof zeros) < 0 ||
            lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x%x", S2_DOWNLOAD_BUF, l1c_ctrl, (unsigned)sizeof zeros) < 0 ||
            fb_send(fd, NULL, plan->l1c_standalone, plan->l1c_standalone_len) < 0 ||
            lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x%x", S2_DOWNLOAD_BUF, l1c_itcm, (unsigned)slen) < 0 ||
            lk_read_word(tty, l1c_itcm, &rb0) < 0 || rb0 != vec0 ||
            lk_read_word(tty, l1c_itcm + 4u, &rb1) < 0 || rb1 != vec1) {
            s2_fail("standalone L1C staging/verify failed at 0x%08x", l1c_itcm);
            goto done;
        }
        /* Kick standalone L1C out of reset (exact LK tbb[7] sequence). */
        uint32_t rv = 0u;
        if (lk_write_word(tty, (uint32_t)TG_S2DSP_L1C_SYS_GATE1, 0u) < 0 ||
            lk_read_word(tty, (uint32_t)TG_S2DSP_L1C_RST_STAT, &rv) < 0 ||
            lk_write_word(tty, (uint32_t)TG_S2DSP_L1C_RST_CLR, (~rv) | (1u << 4)) < 0 ||
            lk_read_word(tty, (uint32_t)TG_S2DSP_L1C_RST_STAT, &rv) < 0 ||
            lk_write_word(tty, (uint32_t)TG_S2DSP_L1C_RST_SET, rv | (1u << 4)) < 0 ||
            lk_write_word(tty, (uint32_t)TG_S2DSP_L1C_SYS_GATE0, 0u) < 0) {
            s2_fail("standalone L1C reset kickoff failed");
            goto done;
        }
        /* Confirm standalone L1C mailbox magic, version, and advancing heartbeat via single aligned dw. */
        uint32_t magic = 0u, ver = 0u, hb0 = 0u, hb1 = 0u;
        int alive = 0;
        for (int i = 0; i < 20 && (!stop || !*stop); i++) {
            usleep(50000);
            uint32_t m = 0u, v = 0u, h = 0u;
            if (lk_read_3words(tty, l1c_dtcm, &m, &v, &h) == 0) {
                magic = m; ver = v; hb1 = h;
                if (m == (uint32_t)TG_S2DSP_L1C_LITE_MAGIC && v == 1u) {
                    if (hb0 == 0u) hb0 = h;
                    else if (h != hb0) { alive = 1; break; }
                }
            }
        }
        if (!alive) {
            uint32_t state = 0u, afe = 0u, txid = 0u, cfsr = 0u, hfsr = 0u;
            char dump[1024];
            if (lk_cmd(tty, dump, sizeof dump, "dw 0x%x 32", l1c_dtcm) == 0) {
                fprintf(stderr, "s2_loader: standalone L1C mbox dump:\n%s\n", dump);
            }
            (void)lk_read_word(tty, l1c_dtcm + 0x0cu, &state);
            (void)lk_read_word(tty, l1c_dtcm + 0x2cu, &afe);
            (void)lk_read_word(tty, l1c_dtcm + 0x6cu, &txid);
            (void)lk_read_word(tty, l1c_dtcm + 0x94u, &cfsr);
            (void)lk_read_word(tty, l1c_dtcm + 0x98u, &hfsr);
            s2_fail("standalone L1C did not publish advancing heartbeat (magic=0x%08x ver=%u hb=%u state=%u afe=%u txid=0x%08x cfsr=0x%08x hfsr=0x%08x)",
                    magic, ver, hb1, state, afe, txid, cfsr, hfsr);
            goto done;
        }
        uint32_t afe_ok = 0u;
        (void)lk_read_word(tty, l1c_dtcm + 0x2cu, &afe_ok);
        fprintf(stderr, "s2_loader: standalone L1C alive (%zu B -> 0x%08x, ver=%u hb=%u->%u afe=%u)\n",
                plan->l1c_standalone_len, l1c_itcm, ver, hb0, hb1, afe_ok);

        if (plan->ap_standalone) {
            size_t alen = (plan->ap_hook_len + 0xfffu) & ~(size_t)0xfffu;
            uint32_t ap_base = (uint32_t)TG_S2DSP_AP_STANDALONE_BASE;
            uint32_t avec0 = rd_le32(plan->ap_hook + 0u), avec1 = rd_le32(plan->ap_hook + 4u);
            uint32_t arb0 = 0u, arb1 = 0u;
            if (fb_send(fd, NULL, plan->ap_hook, plan->ap_hook_len) < 0 ||
                lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x%x", S2_DOWNLOAD_BUF, ap_base, (unsigned)alen) < 0 ||
                lk_read_word(tty, ap_base, &arb0) < 0 || arb0 != avec0 ||
                lk_read_word(tty, ap_base + 4u, &arb1) < 0 || arb1 != avec1) {
                s2_fail("standalone AP staging/verify failed at 0x%08x (got 0x%08x/0x%08x, want 0x%08x/0x%08x)",
                        ap_base, arb0, arb1, avec0, avec1);
                goto done;
            }
            fprintf(stderr, "s2_loader: staged standalone DWC3 AP at 0x%08x (%zu B, sp=0x%08x pc=0x%08x, standalone L1C)\n",
                    ap_base, plan->ap_hook_len, avec0, avec1);
        } else {
            /* Stage stock ap.img (held at S2_LK_AFTER_AP) + our AP bridge hook and chain AP. */
            if ((stop && *stop) || fb_file(fd, "modem-sparrow-ap", SET_DIR "ap.img") < 0) goto done;
            uint32_t sw = 0u;
            if (lk_read_word(tty, S2_START_SLOT, &sw) != 0 || sw != S2_START_WORD) {
                s2_fail("AP firmware signature mismatch (0x%x=0x%08x)", S2_START_SLOT, sw);
                goto done;
            }
            if (plan->ap_hook && plan->ap_hook_len > 0u) {
                size_t alen = (plan->ap_hook_len + 0xfffu) & ~(size_t)0xfffu;
                if (fb_send(fd, NULL, plan->ap_hook, plan->ap_hook_len) < 0 ||
                    lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x%x", S2_DOWNLOAD_BUF, S2_HOOK_AT, (unsigned)alen) < 0 ||
                    lk_write_word(tty, S2_START_SLOT, S2_HOOK_AT | 1u) < 0) {
                    goto done;
                }
                fprintf(stderr, "s2_loader: staged AP bridge hook at 0x%08x (%zu B, standalone L1C mode)\n",
                        S2_HOOK_AT, plan->ap_hook_len);
            }
        }
        if (lk_write_word(tty, 0xe000e010u, 0x00000004u) < 0 ||
            lk_write_word(tty, 0x48040024u, 0x00736867u) < 0 ||
            lk_write_word(tty, 0x48040028u, 0x00000001u) < 0) {
            goto done;
        }
        fprintf(stderr, "s2_loader: chaining %s AP at 0x400 (standalone L1C)...\n",
                plan->ap_standalone ? "standalone DWC3" : "stock");
        tcflush(tty, TCIFLUSH);
        if (write(tty, "chain 0x400\r", 12) == 12) r = 0;
        goto done;
    }
    size_t stage_n = sizeof k_stage / sizeof *k_stage;
    if (plan->ap_standalone && stage_n > 0u) stage_n--; /* skip modem-sparrow-ap */
    for (size_t i = 0; i < stage_n; i++) {
        if ((stop && *stop) || fb_file(fd, k_stage[i].part, k_stage[i].file) < 0) goto done;
    }

    /* Firmware safety gate: verify expected fw 01.00.1600 words before touching AP/L1C RAM. */
    uint32_t w = 0;
    int known = plan->ap_standalone ? 1 : (lk_read_word(tty, S2_START_SLOT, &w) == 0 && w == S2_START_WORD);
    for (size_t i = 0; known && i < sizeof k_band_5g / sizeof *k_band_5g; i++) {
        known = lk_read_word(tty, k_band_5g[i].addr, &w) == 0 && w == k_band_5g[i].stock;
    }
    if (!known) {
        s2_fail("firmware signature mismatch (w=0x%08x); aborting volatile patch", w);
        goto done;
    }

    /* Bench aid: FPVOS_LK_DUMP="ADDR:WORDS[,ADDR:WORDS...]" (hex addr, <= 64 words each) prints stock L1C
     * tables through the LK console before hand-off. Read-only. */
    for (const char *dp = getenv("FPVOS_LK_DUMP"); dp && *dp;) {
        unsigned da = 0u, dn = 0u;
        if (sscanf(dp, "%x:%u", &da, &dn) == 2 && da >= 0x71000000u && da < 0x71280000u && dn <= 64u) {
            fprintf(stderr, "LKDUMP 0x%08x:", da & ~3u);
            for (uint32_t di = 0u; di < dn; di++) {
                uint32_t dv = 0u;
                if (lk_read_word(tty, (da & ~3u) + di * 4u, &dv) < 0) { fprintf(stderr, " ????????"); break; }
                fprintf(stderr, " %08x", dv);
            }
            fprintf(stderr, "\n");
        }
        dp = strchr(dp, ',');
        if (dp) dp++;
    }

    if (plan->l1c_hook && plan->l1c_hook_len > 0u) {
        uint32_t ipc_site = (uint32_t)TG_S2DSP_L1C_IPC_HOOK_SITE;
        uint32_t l1c_base = (uint32_t)TG_S2DSP_L1C_HOOK_BASE;
        uint32_t l1c_ctrl = (uint32_t)TG_S2DSP_L1C_CTRL_BASE;
        uint32_t cur_ipc = 0u, cur_tail = 0u;
        if (lk_read_word(tty, ipc_site, &cur_ipc) < 0 || cur_ipc != S2_L1C_IPC_STOCK) {
            s2_fail("L1C IPC site 0x%08x mismatch (got 0x%08x, want 0x%08x)",
                    ipc_site, cur_ipc, S2_L1C_IPC_STOCK);
            goto done;
        }
        if (lk_read_word(tty, l1c_base, &cur_tail) < 0 || cur_tail != 0u) {
            s2_fail("L1C hook target 0x%08x not empty (got 0x%08x)", l1c_base, cur_tail);
            goto done;
        }
        /* Zero shared L1C control/stat, RFC cmd, TXDFE desc and TX scheduler blocks (0x733f8100..0x733f86ff). */
        uint8_t zeros[1536];
        memset(zeros, 0, sizeof zeros);
        size_t llen = (plan->l1c_hook_len + 0xffu) & ~(size_t)0xffu;
        if (fb_send(fd, NULL, zeros, sizeof zeros) < 0 ||
            lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x%x", S2_DOWNLOAD_BUF, l1c_ctrl, (unsigned)sizeof zeros) < 0 ||
            fb_send(fd, NULL, plan->l1c_hook, plan->l1c_hook_len) < 0 ||
            lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x%x", S2_DOWNLOAD_BUF, l1c_base, (unsigned)llen) < 0 ||
            lk_write_word(tty, ipc_site, S2_L1C_IPC_PATCHED) < 0 ||
            lk_read_word(tty, ipc_site, &cur_ipc) < 0 || cur_ipc != S2_L1C_IPC_PATCHED) {
            s2_fail("L1C hook staging/verify failed at 0x%08x", l1c_base);
            goto done;
        }
        /* Stage optional 16-byte BLLK ITCM tail veneer @ 0x7104d000 -> 0x73069005 & patch RFC BL @ 0x71017abc. */
        uint32_t rfc_site = (uint32_t)TG_S2DSP_L1C_RFC_HOOK_SITE;
        uint32_t rfc_ven  = (uint32_t)TG_S2DSP_L1C_RFC_VENEER_BASE;
        uint32_t cur_rfc = 0u;
        if (lk_read_word(tty, rfc_site, &cur_rfc) == 0 && cur_rfc == S2_L1C_RFC_STOCK) {
            /* movw r12, #0x9005; movt r12, #0x7306; bx r12; nop; nop; nop */
            static const uint32_t k_veneer[4] = { 0x0c05f249u, 0x3c06f2c7u, 0xbf004760u, 0xbf00bf00u };
            int vok = 1;
            for (uint32_t vi = 0u; vi < 4u && vok; vi++) {
                uint32_t rb = 0u;
                vok = (lk_write_word(tty, rfc_ven + vi * 4u, k_veneer[vi]) == 0 &&
                       lk_read_word(tty, rfc_ven + vi * 4u, &rb) == 0 && rb == k_veneer[vi]);
            }
            if (!vok ||
                lk_write_word(tty, rfc_site, S2_L1C_RFC_PATCHED) < 0 ||
                lk_read_word(tty, rfc_site, &cur_rfc) < 0 || cur_rfc != S2_L1C_RFC_PATCHED) {
                s2_fail("L1C RFC veneer/BL patch failed at 0x%08x", rfc_site);
                goto done;
            }
            fprintf(stderr, "s2_loader: staged L1C RXDFE+RFC bridge at 0x%08x (%zu B, IPC @ 0x%08x, RFC @ 0x%08x)\n",
                    l1c_base, plan->l1c_hook_len, ipc_site, rfc_site);
        } else {
            fprintf(stderr, "s2_loader: staged L1C RXDFE bridge at 0x%08x (%zu B, BL @ 0x%08x; RFC 0x%08x=0x%08x skipped)\n",
                    l1c_base, plan->l1c_hook_len, ipc_site, rfc_site, cur_rfc);
        }
        /* Stage 16-byte RXDFE veneer @ 0x7104d010 -> 0x73069009 & patch halfword-aligned BL @ 0x7101523e. */
        uint32_t dfe_site = (uint32_t)TG_S2DSP_L1C_RXDFE_HOOK_SITE;
        uint32_t dfe_ven  = (uint32_t)TG_S2DSP_L1C_RXDFE_VENEER_BASE;
        uint32_t dfe_a0 = dfe_site & ~3u;
        uint32_t dw0 = 0u, dw1 = 0u;
        if (lk_read_word(tty, dfe_a0, &dw0) == 0 && lk_read_word(tty, dfe_a0 + 4u, &dw1) == 0) {
            uint16_t hw1 = (uint16_t)(dw0 >> 16);
            uint16_t hw2 = (uint16_t)(dw1 & 0xffffu);
            if ((hw1 & 0xf800u) == 0xf000u && (hw2 & 0xd000u) == 0xd000u) {
                static const uint32_t k_dfe_ven[4] = { 0x0c09f249u, 0x3c06f2c7u, 0xbf004760u, 0xbf00bf00u };
                int vok = 1;
                for (uint32_t vi = 0u; vi < 4u && vok; vi++) {
                    uint32_t rb = 0u;
                    vok = (lk_write_word(tty, dfe_ven + vi * 4u, k_dfe_ven[vi]) == 0 &&
                           lk_read_word(tty, dfe_ven + vi * 4u, &rb) == 0 && rb == k_dfe_ven[vi]);
                }
                uint32_t nw[2] = {
                    (dw0 & 0x0000ffffu) | ((S2_L1C_RXDFE_PATCH & 0xffffu) << 16),
                    (dw1 & 0xffff0000u) | (S2_L1C_RXDFE_PATCH >> 16),
                };
                uint32_t rb0 = 0u, rb1 = 0u;
                if (vok &&
                    fb_send(fd, NULL, (const uint8_t *)nw, sizeof nw) == 0 &&
                    lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x8", S2_DOWNLOAD_BUF, dfe_a0) == 0 &&
                    lk_read_word(tty, dfe_a0, &rb0) == 0 && rb0 == nw[0] &&
                    lk_read_word(tty, dfe_a0 + 4u, &rb1) == 0 && rb1 == nw[1]) {
                    fprintf(stderr, "s2_loader: patched L1C RXDFE_COMMIT BL @ 0x%08x (stock=0x%04x%04x -> 0x%08x)\n",
                            dfe_site, hw2, hw1, S2_L1C_RXDFE_PATCH);
                } else {
                    s2_fail("L1C RXDFE veneer/BL patch failed at 0x%08x", dfe_site);
                    goto done;
                }
            }

            /* 4th L1C vector: Band-4 scan-lock @ 0x7302a878 -> 0x7306900c */
            uint32_t sl_site = TG_S2DSP_L1C_SCAN_LOCK_SITE;
            uint32_t sl_orig = 0u, sl_rb = 0u;
            if (lk_read_word(tty, sl_site, &sl_orig) == 0 && sl_orig == S2_L1C_SCAN_STOCK) {
                if (lk_write_word(tty, sl_site, S2_L1C_SCAN_PATCH) == 0 &&
                    lk_read_word(tty, sl_site, &sl_rb) == 0 && sl_rb == S2_L1C_SCAN_PATCH) {
                    fprintf(stderr, "s2_loader: patched L1C SCAN_LOCK BL @ 0x%08x (stock=0x%08x -> 0x%08x)\n",
                            sl_site, sl_orig, sl_rb);
                } else {
                    s2_fail("L1C SCAN_LOCK patch failed at 0x%08x", sl_site);
                    goto done;
                }
            } else {
                fprintf(stderr, "s2_loader: note: L1C SCAN_LOCK @ 0x%08x=0x%08x (want 0x%08x), skipped\n",
                        sl_site, sl_orig, S2_L1C_SCAN_STOCK);
            }
        }
    }

    if (plan->ap_hook && plan->ap_hook_len > 0u) {
        size_t alen = (plan->ap_hook_len + 0xfffu) & ~(size_t)0xfffu;
        if (plan->ap_standalone) {
            uint32_t ap_base = (uint32_t)TG_S2DSP_AP_STANDALONE_BASE;
            uint32_t vec0 = rd_le32(plan->ap_hook + 0u), vec1 = rd_le32(plan->ap_hook + 4u);
            uint32_t rb0 = 0u, rb1 = 0u;
            if (fb_send(fd, NULL, plan->ap_hook, plan->ap_hook_len) < 0 ||
                lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x%x", S2_DOWNLOAD_BUF, ap_base, (unsigned)alen) < 0 ||
                lk_read_word(tty, ap_base, &rb0) < 0 || rb0 != vec0 ||
                lk_read_word(tty, ap_base + 4u, &rb1) < 0 || rb1 != vec1) {
                s2_fail("standalone AP staging/verify failed at 0x%08x (got 0x%08x/0x%08x, want 0x%08x/0x%08x)",
                        ap_base, rb0, rb1, vec0, vec1);
                goto done;
            }
            fprintf(stderr, "s2_loader: staged standalone DWC3 AP at 0x%08x (%zu B, sp=0x%08x pc=0x%08x)\n",
                    ap_base, plan->ap_hook_len, vec0, vec1);
        } else {
            if (fb_send(fd, NULL, plan->ap_hook, plan->ap_hook_len) < 0 ||
                lk_cmd(tty, out, sizeof out, "mc 0x%x 0x%x 0x%x", S2_DOWNLOAD_BUF, S2_HOOK_AT, (unsigned)alen) < 0 ||
                lk_write_word(tty, S2_START_SLOT, S2_HOOK_AT | 1u) < 0) {
                goto done;
            }
            fprintf(stderr, "s2_loader: staged AP bridge hook at 0x%08x (%zu B)\n", S2_HOOK_AT, plan->ap_hook_len);
        }
    }

    if (plan->widen_5g_band) {
        for (size_t i = 0; i < sizeof k_band_5g / sizeof *k_band_5g; i++) {
            if (lk_write_word(tty, k_band_5g[i].addr, k_band_5g[i].wide) < 0) goto done;
        }
    }

    /* Clean AP hand-off matching LK's stock exit hook (stop SysTick + sysctrl flags + chain 0x400),
     * without re-flashing dsp.img or touching the already-running CEVA-XC DSP. */
    if (lk_write_word(tty, 0xe000e010u, 0x00000004u) < 0 ||
        lk_write_word(tty, 0x48040024u, 0x00736867u) < 0 ||
        lk_write_word(tty, 0x48040028u, 0x00000001u) < 0) {
        goto done;
    }
    fprintf(stderr, "s2_loader: chaining %s AP at 0x400...\n", plan->ap_standalone ? "standalone DWC3" : "stock");
    tcflush(tty, TCIFLUSH);
    if (write(tty, "chain 0x400\r", 12) == 12) r = 0;

done:
    if (tty >= 0) close(tty);
    close(fd);
    if (r < 0) return -1;

    int live = plan->ap_standalone
             ? usb_wait((int)TG_S2DSP_USB_VID, (int)TG_S2DSP_USB_PID, 8000, stop)
             : usb_wait(0x2ca3, 0x1020, 10000, stop);
    if (live < 0) {
        return s2_fail("Sparrow2 %s did not enumerate after volatile load",
                       plan->ap_standalone ? "standalone DWC3 USB3 (1209:5332)" : "stock USB (2ca3:1020)");
    }
    close(live);
    if (plan->ap_standalone) {
        fprintf(stderr, "s2_loader: standalone Sparrow2 DWC3 USB 3.0 (%04x:%04x) ready\n",
                (unsigned)TG_S2DSP_USB_VID, (unsigned)TG_S2DSP_USB_PID);
    }
    return 0;
}

#define FPVS_USB_IFACE      10u
#define FPVS_MAGIC          0x53565046u
#define FPVS_CMD_RDSHM      2u
#define FPVS_CMD_TUNE_5G    4u
#define FPVS_CMD_WRSHM         8u
#define FPVS_CMD_TX_INFO       11u
#define FPVS_CMD_TX_STAGE      12u
#define FPVS_CMD_L1C_STAT      15u
#define FPVS_CMD_STREAM_FIQ    16u
#define FPVS_CMD_RFC_SPLICE    17u
#define FPVS_CMD_TX_STAGE_AT   18u
#define FPVS_CMD_SCHED_CTL     19u
#define FPVS_CMD_STREAM_DUPLEX 20u
#define FPVS_CMD_DSP_CTL       21u
#define FPVS_SCHED_OP_CONFIG   1u
#define FPVS_SCHED_OP_START    2u
#define FPVS_SCHED_OP_ANCHOR   3u
#define FPVS_SCHED_OP_STOP     4u
#define FPVS_SCHED_OP_STATUS   5u
#define FPVS_SCHED_OP_READY    6u
#define FPVS_DUPLEX_MAGIC      0x57505646u

struct __attribute__((packed)) fpvs_req { uint32_t magic, cmd, a0, a1; };
struct __attribute__((packed)) fpvs_rsp { uint32_t magic, cmd, status, len; };

static int bridge_open(int *out_ep_in, int *out_ep_out, int *out_standalone) {
    char path[64];
    /* Prefer standalone bare-metal DWC3 USB 3.0 AP (1209:5332, interface 0, EP 0x01/0x81). */
    if (usb_find((int)TG_S2DSP_USB_VID, (int)TG_S2DSP_USB_PID, path)) {
        int fd = open(path, O_RDWR | O_CLOEXEC);
        if (fd < 0) return -1;
        unsigned iface = 0u;
        if (ioctl(fd, USBDEVFS_CLAIMINTERFACE, &iface) < 0) {
            close(fd);
            return -1;
        }
        *out_ep_in = (int)TG_S2DSP_USB_EP_IN;
        *out_ep_out = (int)TG_S2DSP_USB_EP_OUT;
        if (out_standalone) *out_standalone = 1;
        return fd;
    }
    if (!usb_find(0x2ca3, 0x1020, path)) return -1;
    int fd = open(path, O_RDWR | O_CLOEXEC);
    if (fd < 0) return -1;

    uint8_t desc[4096];
    ssize_t n = pread(fd, desc, sizeof desc, 0);
    int ours = 0, ep_in = 0, ep_out = 0;
    for (ssize_t i = 0; i + 2 <= n && desc[i] >= 2 && i + desc[i] <= n; i += desc[i]) {
        if (desc[i + 1] == 4 && desc[i] >= 9) ours = (desc[i + 2] == FPVS_USB_IFACE && desc[i + 3] == 0);
        if (desc[i + 1] == 5 && desc[i] >= 7 && ours && (desc[i + 3] & 3) == 2) {
            if (desc[i + 2] & 0x80) ep_in = desc[i + 2];
            else ep_out = desc[i + 2];
        }
    }
    unsigned iface = FPVS_USB_IFACE;
    if (!ep_in || !ep_out || ioctl(fd, USBDEVFS_CLAIMINTERFACE, &iface) < 0) {
        close(fd);
        return -1;
    }
    *out_ep_in = ep_in;
    *out_ep_out = ep_out;
    if (out_standalone) *out_standalone = 0;
    return fd;
}

int s2_bridge_is_standalone(void) {
    char path[64];
    return usb_find((int)TG_S2DSP_USB_VID, (int)TG_S2DSP_USB_PID, path) ? 1 : 0;
}

static int bridge_xfer_ex(uint32_t cmd, uint32_t a0, uint32_t a1,
                          const void *tx_data, size_t tx_len,
                          void *rx_data, size_t rx_cap, uint32_t *out_len,
                          uint32_t *out_status, int timeout_ms) {
    uint64_t deadline = mono_us() + (uint64_t)timeout_ms * 1000u;
    do {
        int ep_in = 0, ep_out = 0, standalone = 0;
        int fd = bridge_open(&ep_in, &ep_out, &standalone);
        if (fd >= 0) {
            struct fpvs_req req = { FPVS_MAGIC, cmd, a0, a1 };
            struct fpvs_rsp rsp;
            memset(&rsp, 0, sizeof rsp);
            int ok = usb_bulk(fd, ep_out, &req, (unsigned)sizeof req, 1500) == (int)sizeof req;
            if (ok && tx_data && tx_len > 0u) {
                size_t sent = 0u;
                while (sent < tx_len) {
                    unsigned chunk = (tx_len - sent > 4096u) ? 4096u : (unsigned)(tx_len - sent);
                    int k = usb_bulk(fd, ep_out, (const uint8_t *)tx_data + sent, chunk, 1500);
                    if (k <= 0) { ok = 0; break; }
                    sent += (size_t)k;
                }
            }
            if (ok) {
                int rn = 0;
                for (int z = 0; z < 4; z++) {
                    rn = usb_bulk(fd, ep_in, &rsp, (unsigned)sizeof rsp, 4000);
                    if (rn != 0) break; /* skip trailing 0-byte ZLP after 512B-aligned IN transfers */
                }
                ok = rn == (int)sizeof rsp &&
                     rsp.magic == FPVS_MAGIC && rsp.cmd == cmd && rsp.len <= rx_cap;
            }
            if (ok && rsp.len > 0u && rx_data) {
                size_t got = 0u;
                int zlp_skips = 0;
                while (got < rsp.len) {
                    unsigned chunk = (rsp.len - got > 16384u) ? 16384u : (unsigned)(rsp.len - got);
                    int k = usb_bulk(fd, ep_in, (uint8_t *)rx_data + got, chunk, 4000);
                    if (k == 0 && ++zlp_skips <= 8) continue;
                    if (k <= 0) { ok = 0; break; }
                    got += (size_t)k;
                }
            }
            close(fd);
            if (ok) {
                if (out_len) *out_len = rsp.len;
                if (out_status) *out_status = rsp.status;
                if (rsp.status == 0u || out_status != NULL) return 0;
            } else {
                fprintf(stderr, "s2_loader: bridge_xfer cmd=%u a0=0x%x a1=0x%x fail (rsp magic=0x%x cmd=%u st=0x%x len=%u)\n",
                        cmd, a0, a1, rsp.magic, rsp.cmd, rsp.status, rsp.len);
            }
        }
        usleep(100000);
    } while (mono_us() < deadline);
    return -1;
}

int s2_bridge_read_shm(uint32_t addr, void *out, size_t len, int timeout_ms) {
    if (!out || len == 0u || len > 4096u) return -1;
    uint32_t got = 0;
    return (bridge_xfer_ex(FPVS_CMD_RDSHM, addr, (uint32_t)len, NULL, 0u, out, len, &got, NULL, timeout_ms) == 0 &&
            got == len) ? 0 : -1;
}

int s2_bridge_write_shm(uint32_t addr, const void *data, size_t len, int timeout_ms) {
    if (!data || len == 0u || len > 4096u || (len & 3u) != 0u) return -1;
    return bridge_xfer_ex(FPVS_CMD_WRSHM, addr, (uint32_t)len, data, len, NULL, 0u, NULL, NULL, timeout_ms);
}

static void unpack_rx_stats(const uint32_t w[11], s2_rx_stats *out) {
    out->cur_nf        = w[0];
    out->meta          = w[1];
    out->rx_power[0]   = w[2];
    out->rx_power[1]   = w[3];
    out->rx_power[2]   = w[4];
    out->rx_power[3]   = w[5];
    out->rx_ticks[0]   = w[6];
    out->rx_ticks[1]   = w[7];
    out->rx_ticks[2]   = w[8];
    out->rx_ticks[3]   = w[9];
    out->search_br     = w[10];
}

int s2_bridge_tune_5g(uint32_t freq_mhz, uint32_t bw_code, s2_rx_stats *out, int timeout_ms) {
    if (freq_mhz < 5130u || freq_mhz > 5969u) return -1;
    uint32_t nf = freq_mhz - 3186u;
    uint32_t w[11] = { 0 };
    uint32_t got = 0, st = 0;
    if (bridge_xfer_ex(FPVS_CMD_TUNE_5G, nf, bw_code, NULL, 0u, w, sizeof w, &got, &st, timeout_ms) < 0)
        return -1;
    if (out && got == sizeof w) unpack_rx_stats(w, out);
    if (st != 0u || got != sizeof w) {
        fprintf(stderr, "s2_loader: tune_5g(%u MHz nf=0x%04x) failed: st=0x%08x got=%u cur_nf=0x%08x ms=%u rx_ticks0=%u rx_pwr0=0x%08x br=0x%08x dsp_hb=0x%08x\n",
                freq_mhz, nf, st, got, w[0], w[1], w[6], w[2], w[10], w[11]);
        s2_l1c_stat ls;
        if (s2_bridge_l1c_stat(&ls, 1000) == 0) {
            fprintf(stderr, "s2_loader: tune_5g diag l1c(magic=0x%08x ipc=%u c44b=%u rfc=%u rxdfe=%u msg=0x%x)\n",
                    ls.magic, ls.ipc_calls, ls.c44b_calls, ls.rfc_calls, ls.rxdfe_calls, ls.last_msg_id);
        }
        uint32_t sinfo[24] = { 0 };
        if (s2_bridge_read_shm(0x61000400u, sinfo, sizeof sinfo, 1000) == 0) {
            fprintf(stderr, "s2_loader: tune_5g diag sinfo(rdy=0x%08x cp_alive=0x%08x l1c_alive=0x%08x role=0x%02x dsp_alive=0x%08x)\n",
                    sinfo[8], sinfo[9], sinfo[10], (sinfo[18] >> 24) & 0xffu, sinfo[21]);
        }
        uint32_t ipc_tbl[2 + 25 * 5];
        if (s2_bridge_read_shm((uint32_t)TG_S2DSP_IPC_TABLE_BASE, ipc_tbl, sizeof ipc_tbl, 1000) == 0 &&
            ipc_tbl[0] == 0xdeadbeefu) {
            static const uint32_t k_chs[11] = { 0u, 1u, 10u, 11u, 12u, 13u, 14u, 15u, 16u, 19u, 20u };
            fprintf(stderr, "s2_loader: tune_5g diag ipc:");
            for (size_t i = 0; i < sizeof k_chs / sizeof *k_chs; i++) {
                uint32_t ch = k_chs[i];
                uint32_t r0 = ipc_tbl[2u + ch * 5u];
                uint32_t dp = ipc_tbl[2u + ch * 5u + 4u];
                uint32_t src = r0 & 0xffu, dst = (r0 >> 8) & 0xffu, ctype = (r0 >> 24) & 0xffu;
                uint32_t own = (ctype == 0u || ctype == 2u) ? src : dst;
                uint32_t ga = dp;
                if ((dp & 0xff000000u) == 0x20000000u) {
                    if (own == 0x20u) ga = 0x70200000u | (dp & 0x00ffffffu);
                    else if (own == 0x40u) ga = 0x71200000u | (dp & 0x00ffffffu);
                }
                uint32_t dw[11] = { 0 };
                if (ga >= 0x61000000u && s2_bridge_read_shm(ga, dw, sizeof dw, 500) == 0) {
                    fprintf(stderr, " ch%u(%x:%u/%u %u/%u)",
                            ch, dp, dw[6], dw[7], dw[8], dw[9]);
                } else if (dp != 0u || ch >= 10u) {
                    fprintf(stderr, " ch%u(%x)", ch, dp);
                }
            }
            fprintf(stderr, "\n");
        }
        return -1;
    }
    return 0;
}

static uint8_t *g_dsp_boot_ref;
static size_t   g_dsp_boot_ref_len;
static uint8_t *g_dsp_img_ref;
static size_t   g_dsp_img_ref_len;

static void dsp_ref_save(uint8_t **dst, size_t *dst_len, const uint8_t *src, size_t len) {
    uint8_t *copy = malloc(len);
    if (!copy) return;
    memcpy(copy, src, len);
    free(*dst);
    *dst = copy;
    *dst_len = len;
}

static void verify_dsp_shm(uint32_t addr, const uint8_t *ref, size_t len, const char *what) {
    if (!ref || len == 0u) return;
    uint8_t got[4096];
    size_t diff = 0u, first = len;
    uint32_t first_got = 0u, first_want = 0u;
    for (size_t off = 0u; off < len; off += sizeof got) {
        size_t n = len - off < sizeof got ? len - off : sizeof got;
        size_t pad = (n + 3u) & ~(size_t)3u;
        if (s2_bridge_read_shm(addr + (uint32_t)off, got, pad, 1000) != 0) {
            printf("dsp: SHARERAM %s readback failed at 0x%08x\n", what, addr + (uint32_t)off);
            return;
        }
        for (size_t i = 0u; i < n; i++) {
            if (got[i] != ref[off + i]) {
                if (first == len) {
                    first = off + i;
                    size_t woff = i & ~(size_t)3u;
                    first_got = rd_le32(got + woff);
                    uint8_t wb[4] = { 0, 0, 0, 0 };
                    for (size_t k = 0u; k < 4u && off + woff + k < len; k++) wb[k] = ref[off + woff + k];
                    first_want = rd_le32(wb);
                }
                diff++;
            }
        }
    }
    if (diff == 0u) {
        printf("dsp: SHARERAM %s (0x%08x, %zu B) reads back intact\n", what, addr, len);
    } else {
        printf("dsp: SHARERAM %s (0x%08x) CORRUPTED (%zu/%zu B, first +0x%zx: got %08x want %08x)\n",
               what, addr, diff, len, first, first_got, first_want);
    }
}
void s2_dsp_image_report(void) {
    static const char *const st[] = { "stock", "armed", "running", "FAILED" };
    uint32_t w[16], w2[16], flag = 0u, dsp_pll = 0u, dsp_sel = 0u, dsp_div = 0u;
    if (s2_bridge_dsp_status(w, 1000) != 0) { printf("dsp: no status\n"); return; }
    const uint32_t state = w[0] & 3u, failed_starts = (w[0] >> 8) & 0xffu;
    if (state == 0u) return;
    usleep(20000);
    (void)s2_bridge_dsp_status(w2, 1000);
    (void)s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_ASSERT_FLAG_SHM, &flag, 4u, 1000);
    const int pmu_ok =
        s2_bridge_read_shm((uint32_t)TG_S2DSP_DSP_PMU_BASE + 0x020u, &dsp_pll, 4u, 1000) == 0 &&
        s2_bridge_read_shm((uint32_t)TG_S2DSP_DSP_PMU_BASE + 0x0fcu, &dsp_sel, 4u, 1000) == 0 &&
        s2_bridge_read_shm((uint32_t)TG_S2DSP_DSP_PMU_BASE + 0x114u, &dsp_div, 4u, 1000) == 0;
    printf("dsp: %s, failed starts %u, start %.0f us, blocks=%u late=%u wrong=%u, avg %.1f max %.1f us",
           st[state], failed_starts, w[1] / 122.88, w[2], w[3], w[4],
           w[2] ? w[5] * 8.0 / w[2] / 624.0 : 0.0, w[6] / 624.0);
    if (pmu_ok) {
        printf(", pll=%08x(m=%u,lk=%u) div=%04x sel=%04x",
               dsp_pll, dsp_pll & 0xfffu, (dsp_pll >> 31) & 1u, dsp_div & 0xffffu, dsp_sel & 0xffffu);
    }
    printf(", L1C %s (assert %08x)\n", w2[14] != w[14] && w2[15] != w[15] ? "runs" : "STOPPED", flag);
    if (state == 3u || failed_starts > 0u) {
        printf("dsp: diag mb=%08x/%08x jobs=%u vec=%08x stall=%u c44b=%u\n",
               w[9], w[10], w[11], w[12], w[13], w[7]);
        verify_dsp_shm((uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE, g_dsp_boot_ref, g_dsp_boot_ref_len, "bootstrap");
        verify_dsp_shm((uint32_t)TG_S2DSP_DSP_IMAGE_BASE, g_dsp_img_ref, g_dsp_img_ref_len, "program");
    }
}

static int write_shm_all(uint32_t addr, const uint8_t *p, size_t len) {
    uint8_t buf[4096];
    for (size_t off = 0u; off < len; off += sizeof buf) {
        size_t n = len - off < sizeof buf ? len - off : sizeof buf, pad = (n + 3u) & ~(size_t)3u;
        memset(buf, 0, sizeof buf);
        memcpy(buf, p + off, n);
        uint8_t got[4096];
        const char *what = NULL;
        if (s2_bridge_write_shm(addr + (uint32_t)off, buf, pad, 1000) != 0) what = "write";
        else if (s2_bridge_read_shm(addr + (uint32_t)off, got, pad, 1000) != 0) what = "read back";
        else if (memcmp(got, buf, pad) != 0) what = "compare";
        if (what) {
            fprintf(stderr, "s2_loader: DSP image: %s failed at 0x%08x\n", what, addr + (uint32_t)off);
            return -1;
        }
    }
    return 0;
}

int s2_bridge_dsp_image(const uint8_t *boot, size_t boot_len, const uint8_t *image, size_t image_len) {
    if (!boot || !image || boot_len == 0u || boot_len > 0x1000u || image_len == 0u || image_len > (size_t)(TG_S2DSP_DSP_MAPS_BASE - TG_S2DSP_DSP_IMAGE_BASE)) return -1;
    if (write_shm_all((uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE, boot, boot_len) != 0 ||
        write_shm_all((uint32_t)TG_S2DSP_DSP_IMAGE_BASE, image, image_len) != 0) return -1;
    dsp_ref_save(&g_dsp_boot_ref, &g_dsp_boot_ref_len, boot, boot_len);
    dsp_ref_save(&g_dsp_img_ref, &g_dsp_img_ref_len, image, image_len);
    uint32_t w[16], got = 0u;
    if (bridge_xfer_ex(FPVS_CMD_DSP_CTL, 0u, (uint32_t)TG_S2DSP_DSP_IMAGE_BOOT_BASE, NULL, 0u, w, sizeof w, &got, NULL, 1000) == 0 &&
        got == sizeof w) return 0;
    fprintf(stderr, "s2_loader: DSP image: no answer to the arm command\n");
    return -1;
}

uint32_t s2_bridge_dsp_maps(const uint32_t *maps, size_t words) {
    const uint32_t at = (uint32_t)TG_S2DSP_DSP_MAPS_BASE;
    if (!maps || words != FPVOS_MAPS_WORDS) return 0u;
    return write_shm_all(at, (const uint8_t *)maps, FPVOS_MAPS_FIRST * 4u) == 0 &&
           write_shm_all((uint32_t)TG_S2DSP_DSP_MAPS2_BASE, (const uint8_t *)(maps + FPVOS_MAPS_FIRST), (words - FPVOS_MAPS_FIRST) * 4u) == 0 ? at : 0u;
}

int s2_bridge_dsp_status(uint32_t out[16], int timeout_ms) {
    uint32_t got = 0u;
    return (bridge_xfer_ex(FPVS_CMD_DSP_CTL, 1u, 0u, NULL, 0u, out, 64u, &got, NULL, timeout_ms) == 0 && got == 64u) ? 0 : -1;
}

int s2_bridge_tx_info(s2_tx_info *out, int timeout_ms) {
    if (!out) return -1;
    uint32_t w[11] = { 0 };
    uint32_t got = 0;
    if (bridge_xfer_ex(FPVS_CMD_TX_INFO, 0u, 0u, NULL, 0u, w, sizeof w, &got, NULL, timeout_ms) < 0 ||
        got != sizeof w) {
        return -1;
    }
    out->tx_buf_base      = w[0];
    out->tx_buf_max_bytes = w[1];
    out->dwt_now          = w[2];
    out->ap_tick          = w[3];
    out->bb_now           = w[4];
    out->bb_cycle         = w[5];
    for (int i = 0; i < 4; i++) out->band4_tx_gain[i] = w[6 + i];
    out->staged_samples   = w[10];
    return 0;
}

int s2_bridge_tx_stage(const void *iq_ci16, size_t n_samples, int timeout_ms) {
    if (!iq_ci16 || n_samples == 0u || n_samples > S2_TX_MAX_SAMPLES) return -1;
    size_t total = n_samples * 4u;
    const uint8_t *src = (const uint8_t *)iq_ci16;
    for (size_t off = 0u; off < total; ) {
        size_t chunk = (total - off > 4096u) ? 4096u : (total - off);
        uint32_t staged = 0u, got = 0u;
        if (bridge_xfer_ex(FPVS_CMD_TX_STAGE, (uint32_t)off, (uint32_t)chunk,
                           src + off, chunk, &staged, sizeof staged, &got, NULL, timeout_ms) < 0) {
            return -1;
        }
        off += chunk;
    }
    return 0;
}

int s2_bridge_l1c_stat(s2_l1c_stat *out, int timeout_ms) {
    if (!out) return -1;
    uint32_t w[32] = { 0 };
    uint32_t got = 0u;
    if (bridge_xfer_ex(FPVS_CMD_L1C_STAT, 0u, 0u, NULL, 0u, w, sizeof w, &got, NULL, timeout_ms) < 0 ||
        got != sizeof w) {
        return -1;
    }
    out->magic           = w[0];
    out->ipc_calls       = w[1];
    out->c44b_calls      = w[2];
    out->iq_frames       = w[3];
    out->last_seq        = w[4];
    out->last_bb28       = w[5];
    out->last_msg_id     = w[6];
    out->last_src        = w[7];
    for (int i = 0; i < 4; i++) out->last_banks[i] = w[8 + i];
    out->last_ant        = w[12];
    out->bad_banks       = w[13];
    out->rfc_calls       = w[14];
    out->rfc_idle_slots  = w[15];
    out->rfc_splices_ok  = w[16];
    out->rfc_splices_err = w[17];
    out->rfc_last_bb28   = w[18];
    out->rfc_last_dcnt   = w[19];
    for (int i = 0; i < 6; i++) out->rfc_sample[i] = w[20 + i];
    out->rxdfe_calls     = w[26];
    out->rxdfe_cfg0      = w[27];
    out->rxdfe_desc1c    = w[28];
    out->rxdfe_forced    = w[29];
    out->ap_tx_ok        = w[30];
    out->ap_tx_err       = w[31];
    return 0;
}

int s2_bridge_rfc_txdfe_splice(uint32_t target_sf,
                               const uint32_t *spi_words, size_t spi_cnt,
                               const uint32_t *desc_words, size_t desc_cnt,
                               const uint32_t txdfe_desc[36],
                               s2_rfc_splice_res *out, int timeout_ms) {
    if (!spi_words || !desc_words || spi_cnt < 2u || spi_cnt > 64u ||
        desc_cnt < 5u || desc_cnt > 32u) {
        return -1;
    }
    uint32_t pay[132];
    size_t n = 0u;
    for (size_t i = 0; i < spi_cnt; i++) pay[n++] = spi_words[i];
    for (size_t i = 0; i < desc_cnt; i++) pay[n++] = desc_words[i];
    if (txdfe_desc) {
        for (size_t i = 0; i < 36u; i++) pay[n++] = txdfe_desc[i];
    }

    uint32_t w[6] = { 0 };
    uint32_t got = 0u, st = 0u;
    uint32_t a0 = (uint32_t)spi_cnt | ((uint32_t)desc_cnt << 16) | (txdfe_desc ? (1u << 30) : 0u);
    if (bridge_xfer_ex(FPVS_CMD_RFC_SPLICE, a0, target_sf,
                       pay, (uint32_t)(n * 4u),
                       w, sizeof w, &got, &st, timeout_ms) < 0) {
        return -1;
    }
    if (out && got == sizeof w) {
        out->status          = w[0];
        out->exec_bb28       = w[1];
        out->rfc_calls       = w[2];
        out->rfc_idle_slots  = w[3];
        out->rfc_splices_ok  = w[4];
        out->rfc_splices_err = w[5];
    }
    return (st == 0u && got == sizeof w && w[0] == 1u) ? 0 : -1;
}

int s2_bridge_rfc_splice(uint32_t target_sf,
                         const uint32_t *spi_words, size_t spi_cnt,
                         const uint32_t *desc_words, size_t desc_cnt,
                         s2_rfc_splice_res *out, int timeout_ms) {
    return s2_bridge_rfc_txdfe_splice(target_sf, spi_words, spi_cnt, desc_words, desc_cnt, NULL, out, timeout_ms);
}

static int stream_impl(uint32_t cmd, uint32_t ant_select, uint32_t n_frames,
                       s2_fiq_slot_cb cb, void *ctx,
                       s2_duplex_pull_cb pull, void *pull_ctx,
                       const volatile int *stop,
                       uint32_t *out_frames, int timeout_ms);

int s2_bridge_stream_fiq_cb(uint32_t ant_select, uint32_t n_frames,
                            s2_fiq_slot_cb cb, void *ctx,
                            const volatile int *stop,
                            uint32_t *out_frames, int timeout_ms) {
    if (!cb || n_frames == 0u || n_frames > S2_FIQ_MAX_FRAMES) return -1;
    return stream_impl(FPVS_CMD_STREAM_FIQ, ant_select, n_frames, cb, ctx, NULL, NULL,
                       stop, out_frames, timeout_ms);
}

int s2_bridge_stream_duplex(uint32_t ant_select, uint32_t n_frames,
                            s2_fiq_slot_cb cb, void *ctx,
                            s2_duplex_pull_cb pull, void *pull_ctx,
                            const volatile int *stop,
                            uint32_t *out_frames, int timeout_ms) {
    if (!cb || !pull || (n_frames != S2_DUPLEX_CONTINUOUS && (n_frames == 0u || n_frames > S2_DUPLEX_MAX_FRAMES)))
        return -1;
    return stream_impl(FPVS_CMD_STREAM_DUPLEX, ant_select, n_frames, cb, ctx, pull, pull_ctx,
                       stop, out_frames, timeout_ms);
}

/* The telemetry and the last word to their places */
static void slot_unfold(uint8_t slot[S2_FIQ_SLOT_BYTES], size_t wire) {
    if (wire == S2_FIQ_SLOT_BYTES) return;
    if (wire == S2_WIRE_WORDS) {
        memcpy(slot + S2_FIQ_TLM_OFF, slot + S2_WIRE_WORDS_TLM, S2_WIRE_TLM_BYTES);
        memcpy(slot + S2_FIQ_SLOT_BYTES - 4u, slot + S2_WIRE_WORDS - 4u, 4u);
        return;
    }
    memcpy(slot + S2_FIQ_TLM_OFF, slot + S2_FIQ_TLM_OFF - wire, S2_FIQ_SLOT_BYTES - S2_FIQ_TLM_OFF);
}

static int stream_impl(uint32_t cmd, uint32_t ant_select, uint32_t n_frames,
                       s2_fiq_slot_cb cb, void *ctx,
                       s2_duplex_pull_cb pull, void *pull_ctx,
                       const volatile int *stop,
                       uint32_t *out_frames, int timeout_ms) {
    uint8_t *slot_buf = malloc(S2_FIQ_SLOT_BYTES);
    if (!slot_buf) return -1;

    int ep_in = 0, ep_out = 0, standalone = 0;
    int fd = bridge_open(&ep_in, &ep_out, &standalone);
    if (fd < 0) {
        free(slot_buf);
        return -1;
    }

    const int continuous = (cmd == FPVS_CMD_STREAM_DUPLEX && n_frames == S2_DUPLEX_CONTINUOUS);
    if (continuous && !standalone) {
        close(fd);
        free(slot_buf);
        return -1;
    }

    struct fpvs_req req = { FPVS_MAGIC, cmd, ant_select, n_frames };
    struct fpvs_rsp rsp;
    memset(&rsp, 0, sizeof rsp);
    int ok = (usb_bulk(fd, ep_out, &req, (unsigned)sizeof req, 1500) == (int)sizeof req);
    if (ok) {
        int rn = 0;
        for (int z = 0; z < 4; z++) {
            rn = usb_bulk(fd, ep_in, &rsp, (unsigned)sizeof rsp, timeout_ms);
            if (rn != 0) break;
        }
        uint32_t want_len = continuous ? S2_DUPLEX_CONTINUOUS : (uint32_t)((uint64_t)n_frames * S2_FIQ_SLOT_BYTES);
        ok = (rn == (int)sizeof rsp && rsp.magic == FPVS_MAGIC &&
              rsp.cmd == cmd && rsp.status == 0u && rsp.len == want_len);
    }

    size_t slot_fill = 0u;
    uint32_t got_frames = 0u;
    if (ok) {
        /* Queued 32 KiB async URBs with dedicated staging buffers so ZLPs never scramble order. The chip
         * itself holds only ~4 ms: 32 of them (1 MB, 16 ms) cover the times this thread runs late. */
        enum { N_URBS = 32, URB_CHUNK = 32768 };
        struct usbdevfs_urb urbs[N_URBS];
        uint8_t *ubufs[N_URBS];
        memset(urbs, 0, sizeof urbs);
        memset(ubufs, 0, sizeof ubufs);
        int inflight = 0;

        for (int i = 0; i < N_URBS; i++) {
            ubufs[i] = malloc(URB_CHUNK);
            if (!ubufs[i]) { ok = 0; break; }
            urbs[i].type = USBDEVFS_URB_TYPE_BULK;
            urbs[i].endpoint = (unsigned char)ep_in;
            urbs[i].buffer = ubufs[i];
            urbs[i].buffer_length = URB_CHUNK;
            urbs[i].usercontext = &urbs[i];
            if (ioctl(fd, USBDEVFS_SUBMITURB, &urbs[i]) < 0) { ok = 0; break; }
            inflight++;
        }

        /* Duplex OUT:
         * - Standalone DWC3 AP (1209:5332): atomic single-URB [16 B hdr | payload] with
         *   USBDEVFS_URB_ZERO_PACKET (immune to short-after-long length mix-up, no HB filler needed).
         * - Legacy stock AP (2ca3:1020): 2-URB (header then payload), one URB in flight + HB filler. */
#define DUPLEX_OUTQ 8
        struct usbdevfs_urb ourb[2 * DUPLEX_OUTQ];
        uint8_t *obuf = pull ? malloc((size_t)DUPLEX_OUTQ * (16u + S2_DUPLEX_MAX_CHUNK)) : NULL;
        int opend[DUPLEX_OUTQ];
        int out_inflight = 0;
        int pay_q = -1;    /* legacy 2-URB: OUT queue entry whose payload is still to be sent */
        int filler_q = -1; /* legacy 2-URB: OUT queue entry holding the trailing HB filler */
        memset(ourb, 0, sizeof ourb);
        memset(opend, 0, sizeof opend);
        if (pull && !obuf) ok = 0;

        uint64_t deadline = mono_us() + (uint64_t)timeout_ms * 1000u;
        uint64_t last_in_us = mono_us();
        int aborted = 0;
        int draining = 0, end_sent = 0;
        uint64_t drain_until = 0;
        while (ok && !aborted && (continuous || got_frames < n_frames) && inflight > 0) {
            if (pull && !draining && mono_us() - last_in_us > 1500000u) { ok = 0; break; }
            if (stop && *stop) {
                if (!pull) { aborted = 1; break; }
                if (!draining) { draining = 1; drain_until = mono_us() + 200000u; }
                if (end_sent && out_inflight == 0) { aborted = 1; break; }
                if (mono_us() > drain_until) { aborted = 1; break; }
                if (!end_sent && out_inflight == 0 && pay_q < 0) {
                    uint32_t hdr[4] = { FPVS_DUPLEX_MAGIC, S2_DUPLEX_OP_END, 0u, 0u };
                    memcpy(obuf, hdr, sizeof hdr);
                    struct usbdevfs_urb *h = &ourb[0];
                    memset(h, 0, sizeof *h);
                    h->type = USBDEVFS_URB_TYPE_BULK;
                    h->endpoint = (unsigned char)ep_out;
                    h->buffer = obuf;
                    h->buffer_length = 16;
                    h->usercontext = h;
                    if (ioctl(fd, USBDEVFS_SUBMITURB, h) < 0) { aborted = 1; break; }
                    opend[0]++;
                    out_inflight++;
                    end_sent = 1;
                }
            }
            const int can_send_out = continuous || (n_frames - got_frames > 4u);
            if (standalone) {
                /* Standalone DWC3 AP: atomic single-URB [16 B hdr | payload], up to 4 pipelined. */
                while (ok && pull && !draining && out_inflight < 4 && can_send_out) {
                    int q = -1;
                    for (int i = 0; i < DUPLEX_OUTQ; i++) if (opend[i] == 0) { q = i; break; }
                    if (q < 0) break;
                    s2_duplex_pkt pk;
                    memset(&pk, 0, sizeof pk);
                    if (pull(pull_ctx, &pk) != 1) break;
                    if (pk.len > S2_DUPLEX_MAX_CHUNK || (pk.len & 3u) != 0u) continue;
                    uint8_t *b = obuf + (size_t)q * (16u + S2_DUPLEX_MAX_CHUNK);
                    uint32_t hdr[4] = { FPVS_DUPLEX_MAGIC, pk.op, pk.a0, pk.a1 };
                    memcpy(b, hdr, sizeof hdr);
                    if (pk.len) memcpy(b + 16u, pk.data, pk.len);
                    struct usbdevfs_urb *h = &ourb[2 * q];
                    memset(h, 0, sizeof *h);
                    h->type = USBDEVFS_URB_TYPE_BULK;
                    h->endpoint = (unsigned char)ep_out;
                    h->flags = USBDEVFS_URB_ZERO_PACKET;
                    h->buffer = b;
                    h->buffer_length = (int)(16u + pk.len);
                    h->usercontext = h;
                    if (ioctl(fd, USBDEVFS_SUBMITURB, h) < 0) { ok = 0; break; }
                    opend[q]++;
                    out_inflight++;
                }
            } else {
                /* Legacy stock AP: stop sending 4 frames before the end, one URB at a time + HB filler. */
                if (ok && pay_q >= 0 && out_inflight == 0) {
                    struct usbdevfs_urb *d = &ourb[2 * pay_q + 1];
                    pay_q = -1;
                    if (ioctl(fd, USBDEVFS_SUBMITURB, d) < 0) { ok = 0; break; }
                    out_inflight++;
                }
                while (ok && pull && !draining && out_inflight == 0 && can_send_out) {
                    int q = -1;
                    for (int i = 0; i < DUPLEX_OUTQ; i++) if (opend[i] == 0) { q = i; break; }
                    if (q < 0) break;
                    s2_duplex_pkt pk;
                    memset(&pk, 0, sizeof pk);
                    if (pull(pull_ctx, &pk) != 1) break;
                    if (pk.len > S2_DUPLEX_MAX_CHUNK || (pk.len & 3u) != 0u) continue;
                    uint8_t *b = obuf + (size_t)q * (16u + S2_DUPLEX_MAX_CHUNK);
                    uint32_t hdr[4] = { FPVS_DUPLEX_MAGIC, pk.op, pk.a0, pk.a1 };
                    memcpy(b, hdr, sizeof hdr);
                    if (pk.len) memcpy(b + 16u, pk.data, pk.len);
                    struct usbdevfs_urb *h = &ourb[2 * q];
                    memset(h, 0, sizeof *h);
                    h->type = USBDEVFS_URB_TYPE_BULK;
                    h->endpoint = (unsigned char)ep_out;
                    h->buffer = b;
                    h->buffer_length = 16;
                    h->usercontext = h;
                    if (ioctl(fd, USBDEVFS_SUBMITURB, h) < 0) { ok = 0; break; }
                    opend[q]++;
                    out_inflight++;
                    if (pk.len) {
                        struct usbdevfs_urb *d = &ourb[2 * q + 1];
                        *d = *h;
                        d->buffer = b + 16u;
                        d->buffer_length = (int)pk.len;
                        d->usercontext = d;
                        d->status = 0;
                        d->actual_length = 0;
                        opend[q]++;
                        pay_q = q;
                    }
                }
                if (ok && pull && !draining && filler_q < 0 && out_inflight == 0 && can_send_out) {
                    for (int i = 0; i < DUPLEX_OUTQ; i++) if (opend[i] == 0) { filler_q = i; break; }
                    if (filler_q >= 0) {
                        uint8_t *b = obuf + (size_t)filler_q * (16u + S2_DUPLEX_MAX_CHUNK);
                        uint32_t hdr[4] = { FPVS_DUPLEX_MAGIC, S2_DUPLEX_OP_HB, 0u, 0u };
                        memcpy(b, hdr, sizeof hdr);
                        struct usbdevfs_urb *h = &ourb[2 * filler_q];
                        memset(h, 0, sizeof *h);
                        h->type = USBDEVFS_URB_TYPE_BULK;
                        h->endpoint = (unsigned char)ep_out;
                        h->buffer = b;
                        h->buffer_length = 16;
                        h->usercontext = h;
                        if (ioctl(fd, USBDEVFS_SUBMITURB, h) < 0) { ok = 0; break; }
                        opend[filler_q]++;
                        out_inflight++;
                    }
                }
            }
            struct pollfd pfd = { .fd = fd, .events = POLLOUT };
            int rem_ms;
            if (continuous) {
                rem_ms = 2;
            } else {
                rem_ms = (int)((deadline > mono_us()) ? ((deadline - mono_us()) / 1000u + 1u) : 0u);
                if (rem_ms > (pull ? 2 : 50)) rem_ms = pull ? 2 : 50;
                if (rem_ms <= 0) { ok = 0; break; }
            }
            int pr = poll(&pfd, 1, rem_ms);
            if (pr < 0) {
                if (errno == EINTR) continue;
                ok = 0;
                break;
            }
            if (pr == 0) continue;
            while (inflight > 0 && (continuous || got_frames < n_frames) && !aborted) {
                struct usbdevfs_urb *u = NULL;
                if (ioctl(fd, USBDEVFS_REAPURBNDELAY, &u) < 0) {
                    if (errno == EAGAIN || errno == EINTR) break;
                    ok = 0;
                    break;
                }
                if (u >= &ourb[0] && u < &ourb[2 * DUPLEX_OUTQ]) {
                    out_inflight--;
                    opend[(u - &ourb[0]) / 2]--;
                    if ((int)((u - &ourb[0]) / 2) == filler_q) filler_q = -1;
                    if (u->status != 0) { ok = 0; break; }
                    continue;
                }
                inflight--;
                if (u->status != 0) { ok = 0; break; }
                last_in_us = mono_us();
                const uint8_t *src = (const uint8_t *)u->buffer;
                size_t rem = (size_t)u->actual_length;
                size_t copy_len = rem;
                while (copy_len > 0u && (continuous || got_frames < n_frames)) {
                    const size_t wire = slot_fill < 64u ? 64u : slot_wire_bytes(slot_buf);
                    size_t need = wire - slot_fill;
                    size_t take = (copy_len < need) ? copy_len : need;
                    memcpy(slot_buf + slot_fill, src, take);
                    src += take;
                    slot_fill += take;
                    copy_len -= take;
                    if (slot_fill > 64u && slot_fill == wire) {
                        slot_unfold(slot_buf, wire);
                        slot_fill = 0u;
                        got_frames++;
                        if (cb(slot_buf, ctx) != 0) {
                            aborted = 1;
                            break;
                        }
                    }
                }
                if (!aborted && (continuous || got_frames < n_frames) && !(stop && *stop)) {
                    u->actual_length = 0;
                    u->status = 0;
                    if (ioctl(fd, USBDEVFS_SUBMITURB, u) < 0) { ok = 0; break; }
                    inflight++;
                }
            }
        }
        /* Let a host packet that is still going out finish (the AP may be mid-payload). */
        for (int w = 0; ok && out_inflight > 0 && w < 200; w++) {
            struct usbdevfs_urb *u = NULL;
            if (ioctl(fd, USBDEVFS_REAPURBNDELAY, &u) == 0) {
                if (u >= &ourb[0] && u < &ourb[2 * DUPLEX_OUTQ]) out_inflight--;
                else inflight--;
            } else {
                usleep(1000);
            }
        }
        /* Always discard & reap every remaining in-flight URB before freeing staging buffers! */
        if (inflight > 0 || out_inflight > 0) {
            for (int i = 0; i < N_URBS; i++) (void)ioctl(fd, USBDEVFS_DISCARDURB, &urbs[i]);
            if (out_inflight > 0)
                for (int i = 0; i < 2 * DUPLEX_OUTQ; i++) (void)ioctl(fd, USBDEVFS_DISCARDURB, &ourb[i]);
            while (inflight > 0 || out_inflight > 0) {
                struct usbdevfs_urb *u = NULL;
                if (ioctl(fd, USBDEVFS_REAPURB, &u) == 0) {
                    if (u >= &ourb[0] && u < &ourb[2 * DUPLEX_OUTQ]) out_inflight--;
                    else inflight--;
                } else if (errno != EINTR) {
                    break;
                }
            }
        }
        free(obuf);
        for (int i = 0; i < N_URBS; i++) free(ubufs[i]);
        if ((aborted || !ok) && pull) {
            if (!end_sent) {
                uint32_t end_hdr[4] = { FPVS_DUPLEX_MAGIC, S2_DUPLEX_OP_END, 0u, 0u };
                (void)usb_bulk(fd, ep_out, end_hdr, (unsigned)sizeof end_hdr, 100);
            }
            /* The AP may have one in-flight IN chunk queued: flush it before the next command. */
            uint8_t *junk = malloc(URB_CHUNK);
            int quiet = 0;
            uint64_t flush_end = mono_us() + 1500000u;
            while (junk && quiet < 3 && mono_us() < flush_end) {
                int r = usb_bulk(fd, ep_in, junk, URB_CHUNK, 30u);
                quiet = (r <= 0) ? quiet + 1 : 0;
            }
            free(junk);
        }
        if (aborted) ok = 0;
    }
    close(fd);
    free(slot_buf);
    if (out_frames) *out_frames = got_frames;
    return (ok && !continuous && got_frames == n_frames) ? 0 : -1;
}

static int sched_ctl(uint32_t op, const uint32_t *pay, size_t nwords, s2_sched_tlm *out, int timeout_ms) {
    uint32_t w[20] = { 0 };
    uint32_t got = 0u, st = 0u;
    if (bridge_xfer_ex(FPVS_CMD_SCHED_CTL, op, (uint32_t)(nwords * 4u), pay, nwords * 4u,
                       w, sizeof w, &got, &st, timeout_ms) < 0) {
        return -1;
    }
    if (out) sched_tlm_parse(w, got / 4u, out);
    if (st != 0u) fprintf(stderr, "s2_loader: sched op %u rejected (0x%08x)\n", op, st);
    return st == 0u ? 0 : -1;
}

int s2_bridge_sched_config(const s2_sched_cfg *c, s2_sched_tlm *out, int timeout_ms) {
    if (!c || !c->spi_words || !c->desc_words || c->spi_cnt < 2u || c->spi_cnt > 64u ||
        c->desc_cnt < 5u || c->desc_cnt > 32u) {
        return -1;
    }
    int live = (c->flags & S2_SCHED_F_LIVE) != 0u;
    if (live && (!c->txdfe[0] || !c->txdfe[1])) return -1;
    uint32_t pay[10 + 64 + 32 + 72];
    size_t n = 0u;
    pay[n++] = c->flags;
    pay[n++] = c->period_q8;
    pay[n++] = c->lat_total;
    pay[n++] = c->burst_ticks;
    pay[n++] = (uint32_t)c->spi_cnt;
    pay[n++] = (uint32_t)c->desc_cnt;
    pay[n++] = c->slot_addr[0];
    pay[n++] = c->slot_addr[1];
    pay[n++] = c->slot_nsamp[0];
    pay[n++] = c->slot_nsamp[1];
    for (size_t i = 0; i < c->spi_cnt; i++) pay[n++] = c->spi_words[i];
    for (size_t i = 0; i < c->desc_cnt; i++) pay[n++] = c->desc_words[i];
    if (live) {
        for (int k = 0; k < 2; k++)
            for (int i = 0; i < 36; i++) pay[n++] = c->txdfe[k][i];
    }
    return sched_ctl(FPVS_SCHED_OP_CONFIG, pay, n, out, timeout_ms);
}

int s2_bridge_sched_start(uint32_t anchor_tx, uint32_t anchor_frac, uint32_t first_seq,
                          s2_sched_tlm *out, int timeout_ms) {
    uint32_t pay[3] = { anchor_tx, anchor_frac, first_seq };
    return sched_ctl(FPVS_SCHED_OP_START, pay, 3u, out, timeout_ms);
}

int s2_bridge_sched_stop(s2_sched_tlm *out, int timeout_ms) {
    return sched_ctl(FPVS_SCHED_OP_STOP, NULL, 0u, out, timeout_ms);
}

int s2_bridge_sched_ready(uint32_t slot, uint32_t seq, s2_sched_tlm *out, int timeout_ms) {
    uint32_t pay[2] = { slot, seq };
    return sched_ctl(FPVS_SCHED_OP_READY, pay, 2u, out, timeout_ms);
}

int s2_bridge_tx_stage_at(uint32_t addr, const void *data, size_t len, int timeout_ms) {
    if (!data || len == 0u || (len & 3u) != 0u || (addr & 3u) != 0u) return -1;
    const uint8_t *src = (const uint8_t *)data;
    for (size_t off = 0u; off < len; ) {
        size_t chunk = (len - off > S2_DUPLEX_MAX_CHUNK) ? S2_DUPLEX_MAX_CHUNK : (len - off);
        uint32_t got = 0u, st = 0u;
        if (bridge_xfer_ex(FPVS_CMD_TX_STAGE_AT, addr + (uint32_t)off, (uint32_t)chunk,
                           src + off, chunk, NULL, 0u, &got, &st, timeout_ms) < 0 || st != 0u) {
            return -1;
        }
        off += chunk;
    }
    return 0;
}

typedef struct {
    uint8_t *dst;
    size_t   cap;
    size_t   off;
} fiq_buf_sink;

static int fiq_copy_cb(const uint8_t slot[S2_FIQ_SLOT_BYTES], void *ctx) {
    fiq_buf_sink *s = (fiq_buf_sink *)ctx;
    if (s->off + S2_FIQ_SLOT_BYTES > s->cap) return -1;
    memcpy(s->dst + s->off, slot, S2_FIQ_SLOT_BYTES);
    s->off += S2_FIQ_SLOT_BYTES;
    return 0;
}

int s2_bridge_stream_fiq(uint32_t ant_select, uint32_t n_frames,
                         uint8_t *out_buf, size_t out_cap,
                         uint32_t *out_frames, int timeout_ms) {
    if (!out_buf || n_frames == 0u || n_frames > S2_FIQ_MAX_FRAMES ||
        out_cap < (size_t)n_frames * S2_FIQ_SLOT_BYTES) {
        return -1;
    }
    fiq_buf_sink sink = { .dst = out_buf, .cap = out_cap, .off = 0u };
    return s2_bridge_stream_fiq_cb(ant_select, n_frames, fiq_copy_cb, &sink,
                                   NULL, out_frames, timeout_ms);
}

#else /* Non-Android host stub */

int s2_radio_load_volatile(const s2_load_plan *plan, const volatile int *stop) {
    (void)plan; (void)stop;
    fprintf(stderr, "s2_loader: Sparrow2 hardware unavailable on host\n");
    return -1;
}

int s2_radio_stock(int wait) {
    (void)wait;
    fprintf(stderr, "s2_loader: Sparrow2 hardware unavailable on host\n");
    return -1;
}

int s2_bridge_read_shm(uint32_t addr, void *out, size_t len, int timeout_ms) {
    (void)addr; (void)out; (void)len; (void)timeout_ms;
    return -1;
}

int s2_bridge_write_shm(uint32_t addr, const void *data, size_t len, int timeout_ms) {
    (void)addr; (void)data; (void)len; (void)timeout_ms;
    return -1;
}

int s2_bridge_tune_5g(uint32_t freq_mhz, uint32_t bw_code, s2_rx_stats *out, int timeout_ms) {
    (void)freq_mhz; (void)bw_code; (void)out; (void)timeout_ms;
    return -1;
}

int s2_bridge_dsp_image(const uint8_t *boot, size_t boot_len, const uint8_t *image, size_t image_len) {
    (void)boot; (void)boot_len; (void)image; (void)image_len;
    return -1;
}

uint32_t s2_bridge_dsp_maps(const uint32_t *maps, size_t words) {
    (void)maps; (void)words;
    return 0u;
}

int s2_bridge_dsp_status(uint32_t out[16], int timeout_ms) {
    (void)out; (void)timeout_ms;
    return -1;
}

void s2_dsp_image_report(void) {
}

int s2_bridge_tx_info(s2_tx_info *out, int timeout_ms) {
    (void)out; (void)timeout_ms;
    return -1;
}

int s2_bridge_tx_stage(const void *iq_ci16, size_t n_samples, int timeout_ms) {
    (void)iq_ci16; (void)n_samples; (void)timeout_ms;
    return -1;
}

int s2_bridge_l1c_stat(s2_l1c_stat *out, int timeout_ms) {
    (void)out; (void)timeout_ms;
    return -1;
}

int s2_bridge_rfc_txdfe_splice(uint32_t target_sf,
                               const uint32_t *spi_words, size_t spi_cnt,
                               const uint32_t *desc_words, size_t desc_cnt,
                               const uint32_t txdfe_desc[36],
                               s2_rfc_splice_res *out, int timeout_ms) {
    (void)target_sf; (void)spi_words; (void)spi_cnt;
    (void)desc_words; (void)desc_cnt; (void)txdfe_desc; (void)out; (void)timeout_ms;
    return -1;
}

int s2_bridge_rfc_splice(uint32_t target_sf,
                         const uint32_t *spi_words, size_t spi_cnt,
                         const uint32_t *desc_words, size_t desc_cnt,
                         s2_rfc_splice_res *out, int timeout_ms) {
    (void)target_sf; (void)spi_words; (void)spi_cnt;
    (void)desc_words; (void)desc_cnt; (void)out; (void)timeout_ms;
    return -1;
}

int s2_bridge_stream_fiq_cb(uint32_t ant_select, uint32_t n_frames,
                            s2_fiq_slot_cb cb, void *ctx,
                            const volatile int *stop,
                            uint32_t *out_frames, int timeout_ms) {
    (void)ant_select; (void)n_frames; (void)cb; (void)ctx;
    (void)stop; (void)out_frames; (void)timeout_ms;
    return -1;
}

int s2_bridge_stream_fiq(uint32_t ant_select, uint32_t n_frames,
                         uint8_t *out_buf, size_t out_cap,
                         uint32_t *out_frames, int timeout_ms) {
    (void)ant_select; (void)n_frames; (void)out_buf;
    (void)out_cap; (void)out_frames; (void)timeout_ms;
    return -1;
}

int s2_bridge_is_standalone(void) {
    return 0;
}

int s2_bridge_stream_duplex(uint32_t ant_select, uint32_t n_frames,
                            s2_fiq_slot_cb cb, void *ctx,
                            s2_duplex_pull_cb pull, void *pull_ctx,
                            const volatile int *stop,
                            uint32_t *out_frames, int timeout_ms) {
    (void)ant_select; (void)n_frames; (void)cb; (void)ctx; (void)pull; (void)pull_ctx;
    (void)stop; (void)out_frames; (void)timeout_ms;
    return -1;
}

int s2_bridge_sched_config(const s2_sched_cfg *cfg, s2_sched_tlm *out, int timeout_ms) {
    (void)cfg; (void)out; (void)timeout_ms;
    return -1;
}

int s2_bridge_sched_start(uint32_t anchor_tx, uint32_t anchor_frac, uint32_t first_seq,
                          s2_sched_tlm *out, int timeout_ms) {
    (void)anchor_tx; (void)anchor_frac; (void)first_seq; (void)out; (void)timeout_ms;
    return -1;
}

int s2_bridge_sched_stop(s2_sched_tlm *out, int timeout_ms) {
    (void)out; (void)timeout_ms;
    return -1;
}

int s2_bridge_sched_ready(uint32_t slot, uint32_t seq, s2_sched_tlm *out, int timeout_ms) {
    (void)slot; (void)seq; (void)out; (void)timeout_ms;
    return -1;
}

int s2_bridge_tx_stage_at(uint32_t addr, const void *data, size_t len, int timeout_ms) {
    (void)addr; (void)data; (void)len; (void)timeout_ms;
    return -1;
}

#endif /* __ANDROID__ */

void s2_sched_tlm_from_slot(const uint8_t slot[S2_FIQ_SLOT_BYTES], s2_sched_tlm *out) {
    if (!out) return;
    uint32_t w[16] = { 0 };
    if (slot) memcpy(w, slot + S2_FIQ_TLM_OFF, sizeof w);
    sched_tlm_parse(w, slot ? 16u : 0u, out);
}

void s2_fiq_slot_copy(uint8_t dst[S2_FIQ_SLOT_BYTES], const uint8_t src[S2_FIQ_SLOT_BYTES]) {
    const size_t wire = slot_wire_bytes(src);
    memcpy(dst, src, wire);
    if (wire == S2_FIQ_SLOT_BYTES) return;
    memcpy(dst + S2_FIQ_TLM_OFF, src + S2_FIQ_TLM_OFF, S2_WIRE_TLM_BYTES);
    memcpy(dst + S2_FIQ_SLOT_BYTES - 4u, src + S2_FIQ_SLOT_BYTES - 4u, 4u);
}
