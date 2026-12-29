/*
 * video_out.c — Goggles 3 VC8000D hardware HEVC/H.264 decode + zero-copy
 * VIDEO0 plane scan-out + core.display gui_hide lease.
 *
 * Hardware HAL offsets and FIFO drop reclamation follow tinkerglass
 * mods/pcdisplay/bridge/{hwdec.c,dispout.c} (AGPL-3.0-or-later).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include "video_out.h"

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#if defined(__linux__)
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#endif
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_enlarge.h"
#include "fpvos_hz.h"
#include "fpvos_lead.h"
#include "fpvos_panel.h"
#include "fpvos_picture.h"
#include "fpvos_sps.h"
#include "panel_out.h"
#include "tg_contract.h"
#include "tg_fpvos_contract.h"

/* VC8000D / DUSS HAL descriptor layout (zv902 fw 01.00.1600) */
#define STRM_DESC_SZ  0x1c8u
#define STRM_MEM      0x20u
#define STRM_W        0x30u
#define STRM_H        0x34u
#define STRM_LEN      0x40u
#define STRM_PTS      0x1c0u

#define FRM_DESC_SZ   0x330u
#define FRM_MEM       0x20u
#define FRM_FMT       0x28u
#define FRM_PTS       0x30u
#define FRM_W         0x38u
#define FRM_H         0x3cu
#define FRM_STRIDE    0x40u
#define FRM_LUMA_H    0x4cu
#define FRM_VALID_A   0x50u
#define FRM_UV_STRIDE 0x5cu
#define FRM_UV_OFF    0x60u
#define FRM_UV_H      0x68u
#define FRM_VALID_B   0x6cu
#define FRM_PLANES    0xb0u

#define PIXFMT_NV12   2u
/* The layer over the video, as tinkerglass's mods/pcdisplay uses it on the Goggles 3: GFX1, straight-alpha BGRA (a uint32 of
 * 0xAARRGGBB). Not yet seen on the N3. */
#define PIXFMT_ARGB8  20015u
#define PLANE_GFX1    6
#define N_OVER_BUFS   3
#define PANEL_W       1920
#define PANEL_H       1080
#define PLANE_VIDEO0  4
#define ACQUIRE_MODE  6
#define N_STRM_BUFS   8
#define N_FRAME_BUFS  12
#define N_WAITING     3  /* pictures that wait for their refresh */
#define N_BIG_BUFS    7  /* enlarged pictures: those, on the panel, the next, one being made, and one to spare */
#define N_SCALED      (2 * N_BIG_BUFS) /* the 2D engine's: the enlarged ones, then the box's (fpvos_video_slot) */
#define STRM_BUF_SZ   (1u << 20)
#define N_TIMINGS     128 /* two seconds of pictures */
#define N_ARRIVED     16  /* pictures ready between two refreshes */
#define STRIDE_ALIGN  256 /* LCDC VIDEO0 takes NV12 with no other */
/* A strip decoder's buffers, and pictures put together: as many as N_BIG_BUFS, for the same places */
#define N_STRIP_STRM   4
#define N_STRIP_FRAMES 8
#define N_JOINED       7
#define STRIPS_DEAD    90 /* pictures sent to the strip decoders with none coming out: they do not work */

#define U32(p, o) (*(uint32_t *)((uint8_t *)(p) + (o)))
#define U64(p, o) (*(uint64_t *)((uint8_t *)(p) + (o)))
#define PTR(p, o) (*(void **)((uint8_t *)(p) + (o)))

typedef struct { const char *name; void *attach, *detach, *rsv; } hal_dev_t;
typedef int (*disp_pop_cb)(void *inst, int8_t plane, void *fb, void *user);

typedef struct __attribute__((packed)) {
    uint32_t codec, one;
    void *strm_empty_cb, *frame_start_cb, *frame_full_cb, *error_cb;
    void *user[4];
    uint8_t pad[0x50 - 72];
} vdec_open_cfg_t;

typedef struct { void **frames, **strms; uint32_t nframes, nstrm; } vdec_pool_t;

typedef struct __attribute__((packed)) {
    uint64_t z0, z1;
    vdec_pool_t *pool;
    uint32_t scale_w, scale_h;
    uint32_t stride_align;
    uint32_t flag24;
    uint8_t  no_reorder;
    uint8_t  pad29[3];
    uint32_t val2c;
} vdec_start_cfg_t;

typedef struct __attribute__((packed)) {
    uint8_t  enable;
    uint8_t  glb_alpha_en;
    uint8_t  pre_blend;
    uint8_t  _pad0;
    uint32_t glb_alpha_val;
    uint8_t  alg;
    uint8_t  order;
    uint8_t  _pad1[2];
    uint32_t pos;
    int32_t  hoffset;
    int32_t  voffset;
} disp_blend_t;

static struct {
    int loaded;
    int (*initialize)(hal_dev_t *tbl);
    int (*device_open)(const char *name, void *cfg, void **h);
    int (*device_start)(void *h, void *cfg);
    int (*device_stop)(void *h, void *cfg);
    int (*device_close)(void *h);
    int (*mem_alloc)(void *ion, void **mem, uint32_t size, uint32_t align, uint32_t a5, uint32_t a6);
    int (*mem_map)(void *mem, void **va);
    int (*mem_free)(void *mem);
    int (*decstrm)(void *vdec, void *req);
    int (*display_open)(void *dev, void **disp, uint8_t vop);
    int (*display_close)(void *dev, void **disp);
    int (*aquire_plane)(void *disp, uint8_t mode, int8_t *plane);
    int (*release_plane)(void *disp, int8_t plane);
    int (*reg_pop_cb)(void *disp, int8_t plane, disp_pop_cb cb, void *user);
    int (*push_frame)(void *disp, int8_t plane, void *fb);
    int (*blending_set)(void *disp, int8_t plane, void *cfg);
    int (*wait_sync)(void *disp); /* may be missing */
    int (*mem_sync)(void *mem, uint32_t dir); /* may be missing */
} H;

/* The HAL has one decoder per registered name, and a name opens once: one for whole pictures, one for each strip */
static const char *const VDEC_NAME[1 + FPVOS_STRIPS_MAX] = { "/dev/vdec0", "/dev/vdec1", "/dev/vdec2", "/dev/vdec3", "/dev/vdec4" };
static hal_dev_t g_hal_devs[1 + FPVOS_STRIPS_MAX + 3]; /* those, ion, display, end */
static void *g_hal_lib;

/* The decoder of one strip */
typedef struct {
    fpvos_video_out *v;
    void *vdec;
    int w, h, stride;
    vdec_pool_t pool;
    void *strm[N_STRIP_STRM], *strm_va[N_STRIP_STRM];
    int strm_busy[N_STRIP_STRM];
    void *frame[N_STRIP_FRAMES], *frame_va[N_STRIP_FRAMES];
    uint8_t *first; /* its first keyframe, kept until every strip's is here and every decoder is open */
    size_t first_len;
    uint64_t first_pts;
    int first_w, first_h;
    int answered;   /* under mu: a picture or an error has come out */
} strip_dec;

/* The decoded strips of one picture */
typedef struct { void *fb[FPVOS_STRIPS_MAX]; uint64_t pts; unsigned have; } strip_set;

struct fpvos_video_out {
    int hide_fd;
    int ui_shown;       /* the lease lets the UI show over the picture */
    int keys;           /* FPVOS_KEYS_*: the buttons the lease keeps from the UI. Both under lease_mu */
    pthread_mutex_t lease_mu;
    void *over[N_OVER_BUFS], *over_va[N_OVER_BUFS];
    int8_t over_plane;  /* -1: no layer */
    int over_next;
    fpvos_ink over_stale[N_OVER_BUFS]; /* where each buffer differs from the picture given last */
    void *disp_dev, *disp, *ion, *vdec;
    int8_t plane;
    int w, h, stride;
    vdec_pool_t pool;
    void *strm[N_STRM_BUFS], *strm_va[N_STRM_BUFS];
    int strm_busy[N_STRM_BUFS];
    void *frame[N_FRAME_BUFS], *frame_va[N_FRAME_BUFS];

    pthread_mutex_t mu;
    pthread_cond_t strm_cv, ret_cv;
    void *ret_q[N_FRAME_BUFS * 2 + FPVOS_STRIPS_MAX * N_STRIP_FRAMES];
    int ret_n;
    pthread_t ret_thread;
    int ret_started;

    struct { void *fb; uint32_t seq; } held[32];
    struct { uint64_t pts; uint32_t decoder_us, panel_us; } timing[N_TIMINGS]; /* under mu */
    uint32_t timing_head, timing_tail;
    uint32_t ready_n;     /* pictures since the last refresh, and the newest of them. Under mu */
    uint64_t ready_pts, ready_us;

    /* 720 and 864 rows (and Picture Size < 100): a thread enlarges/scales the newest picture (fpvos_enlarge.h). Under mu but for `enlarge`. */
    int big;
    fpvos_enlarge enlarge;
    int big_w, big_h;     /* what it makes */
    uint32_t big_limit;   /* bench: the engine "fails" after so many */
    int engine;           /* the 2D engine is open */
    int slot_on, slot_x, slot_y, slot_failed; /* under mu: the box */
    int at_x, at_y;       /* where the layer is */
    pthread_cond_t big_cv;
    int helpers;          /* threads that run: this one, and the one that waits for refreshes */
    void *todo;           /* decoded, waiting */
    void *big_frame[N_SCALED], *big_va[N_SCALED];
    int big_busy[N_SCALED];
    uint32_t big_freed[N_SCALED], big_frees; /* when each came back, in order of coming back */
    atomic_uint out_of_order; /* returns that also took older pictures back */

    /* the panel locked to the camera; under mu but for `panel`, which is the refresh thread's */
    panel_out panel;
    int panel_known, follow;
    double lead;
    fpvos_panel pace;
    double capture;       /* of the picture before, by the air unit's clock */
    struct { uint64_t pts, us; } captured[N_TIMINGS];
    uint32_t captured_n;
    struct { void *fb; uint64_t pts, ready; double capture; } waiting[N_WAITING]; /* oldest first */
    int waiting_n;

    /* the camera held to the screen (fpvos_lead.h); under mu but for `lead_run` and `lead_said_us`, which are the refresh thread's */
    fpvos_hz camera_hz, screen_hz;
    fpvos_lead_run *lead_run;
    double lead_fastest;  /* 0: the camera is let be */
    int lead_tight;
    fpvos_lead_arrival arrived[N_ARRIVED];
    unsigned arrived_n;
    uint32_t lead_period, lead_anchor, lead_seq;
    uint64_t lead_said_us;

    /* pictures in strips */
    int codec, started;   /* the decoder for whole pictures: 0 not yet set up, 1 running, -1 failed */
    int strips_n;         /* how many, 0: whole pictures */
    atomic_int strips_failed;
    strip_dec strip[FPVOS_STRIPS_MAX];
    unsigned overlap;
    strip_set coming, complete; /* under mu: being decoded; all there, to be put together */
    void *joined[N_JOINED], *joined_va[N_JOINED];
    int joined_busy[N_JOINED];  /* under mu, as is when each came back */
    uint32_t joined_freed[N_JOINED], joined_frees;
    atomic_uint unjoined, joins;
    atomic_int stop;
    atomic_uint decoded, pushed, skipped, errors;
    atomic_uint early;    /* skipped before the display got them */
    atomic_int have_dropped; /* the kernel counts too; its count when we began: */
    atomic_uint dropped;
};

static uint64_t mono_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static int align_up(int v, int a) { return (v + a - 1) & ~(a - 1); }

#if TG_S2DSP_BOARD_N3
/* N3: libduml_vcodec's debug hub asserts when a process other than DJI's opens
 * the decoder (its inotify watch fails). The hub only writes debug dumps, and
 * every caller takes 0 as success, so stand in for it. mod.json exports these
 * names (--export-dynamic-symbol) so they bind before libcodec_debug_hub.so. */
#define HUB_STUB(name) int name(void); int name(void) { return 0; }
HUB_STUB(debug_hub_init)
HUB_STUB(debug_hub_deinit)
HUB_STUB(debug_hub_set_dump_enable)
HUB_STUB(debug_hub_set_dump_disable)
HUB_STUB(debug_hub_dump_debuggerd)
HUB_STUB(debug_hub_dump_frame_buffer)
HUB_STUB(debug_hub_dump_stream_buffer)
#endif

/* `decoders`: how many of VDEC_NAME are to be there */
static int hal_load_once(int decoders) {
    if (H.loaded) return H.loaded > 0 ? 0 : -1;
    H.loaded = -1;

    void *hh = dlopen("libduml_hal.so", RTLD_NOW | RTLD_GLOBAL);
    void *vc = dlopen("libduml_vcodec.so", RTLD_NOW | RTLD_GLOBAL);
    if (!hh || !vc) {
        fprintf(stderr, "video_out: dlopen failed: %s\n", dlerror());
        return -1;
    }

#define SYM(lib, f, name) do { \
    void *p_ = dlsym((lib), (name)); \
    if (!p_) { fprintf(stderr, "video_out: missing %s\n", (name)); return -1; } \
    memcpy(&H.f, &p_, sizeof p_); \
} while (0)

    SYM(hh, initialize,    "duss_hal_initialize");
    SYM(hh, device_open,   "duss_hal_device_open");
    SYM(hh, device_start,  "duss_hal_device_start");
    SYM(hh, device_stop,   "duss_hal_device_stop");
    SYM(hh, device_close,  "duss_hal_device_close");
    SYM(hh, mem_alloc,     "duss_hal_mem_alloc");
    SYM(hh, mem_map,       "duss_hal_mem_map");
    SYM(hh, mem_free,      "duss_hal_mem_free");
    SYM(vc, decstrm,       "duss_hal_vdec_decstrm");
    SYM(hh, display_open,  "duss_hal_display_open");
    SYM(hh, display_close, "duss_hal_display_close");
    SYM(hh, aquire_plane,  "duss_hal_display_aquire_plane");
    SYM(hh, release_plane, "duss_hal_display_release_plane");
    SYM(hh, reg_pop_cb,    "duss_hal_display_register_frame_cycle_callback");
    SYM(hh, push_frame,    "duss_hal_display_push_frame");
    SYM(hh, blending_set,  "duss_hal_display_plane_blending_set");
#undef SYM
    void *tg_ = dlsym(hh, "duss_hal_display_wait_sync_signal");
    memcpy(&H.wait_sync, &tg_, sizeof tg_);
    void *ms = dlsym(hh, "duss_hal_mem_sync");
    memcpy(&H.mem_sync, &ms, sizeof ms);

    void *av = dlsym(vc, "duss_hal_attach_vdec");
    void *dv = dlsym(vc, "duss_hal_detach_vdec");
    void *ai = dlsym(hh, "duss_hal_attach_ion_mem");
    void *di = dlsym(hh, "duss_hal_detach_ion_mem");
    void *ad = dlsym(hh, "duss_hal_attach_disp");
    void *dd = dlsym(hh, "duss_hal_detach_disp");
    if (!ai) ai = dlsym(RTLD_DEFAULT, "duss_hal_attach_ion_mem");
    if (!di) di = dlsym(RTLD_DEFAULT, "duss_hal_detach_ion_mem");
    if (!av || !dv || !ai || !di || !ad || !dd) {
        fprintf(stderr, "video_out: attach/detach HAL symbols missing\n");
        return -1;
    }

    int n = 0;
    for (; n < decoders; n++) g_hal_devs[n] = (hal_dev_t){ VDEC_NAME[n], av, dv, NULL };
    g_hal_devs[n++] = (hal_dev_t){ "/dev/ion0",        ai, di, NULL };
    g_hal_devs[n++] = (hal_dev_t){ "/dev/dji_display", ad, dd, NULL };
    g_hal_devs[n] = (hal_dev_t){ NULL, NULL, NULL, NULL };

    if (H.initialize(g_hal_devs) != 0) {
        fprintf(stderr, "video_out: duss_hal_initialize failed\n");
        return -1;
    }
    g_hal_lib = hh;
    H.loaded = 1;
    return 0;
}

#define LEASE_LEN 64

/* Always the same length: core.display may read it at any time. keys=: what it keeps from the UI. */
static void lease_line(char out[LEASE_LEN + 1], int alpha, int keys) {
    int n = snprintf(out, LEASE_LEN, "%d alpha=%03d", (int)getpid(), alpha);
    if (keys == FPVOS_KEYS_OK)
        n += snprintf(out + n, (size_t)(LEASE_LEN - n), " keys=%d,%d,%d", TG_KEY_OK_CODE, TG_KEY_BACK_CODE,
                      TG_KEY_UP_CODE); /* up: DJI's camera settings, which mean nothing here */
    else if (keys == FPVOS_KEYS_MENU)
        n += snprintf(out + n, (size_t)(LEASE_LEN - n), " keys=%d,%d,%d,%d,%d,%d", TG_KEY_OK_CODE, TG_KEY_BACK_CODE,
                      TG_KEY_UP_CODE, TG_KEY_DOWN_CODE, TG_KEY_LEFT_CODE, TG_KEY_RIGHT_CODE);
    memset(out + n, ' ', (size_t)(LEASE_LEN - n));
    out[LEASE_LEN - 1] = '\n';
    out[LEASE_LEN] = 0;
}

/* lease_mu is held. An open menu hides the UI, which would otherwise draw over it. */
static int lease_write(fpvos_video_out *v, int ui_shown, int keys) {
    char msg[LEASE_LEN + 1];
    /* unseen is an alpha of 1: core.display takes every button from a UI at 0 */
    const int alpha = keys == FPVOS_KEYS_MENU || ui_shown == FPVOS_UI_HIDDEN ? 0 : ui_shown == FPVOS_UI_SHOWN ? 255 : 1;
    lease_line(msg, alpha, keys);
    if (pwrite(v->hide_fd, msg, LEASE_LEN, 0) != LEASE_LEN) return -1;
    v->ui_shown = ui_shown;
    v->keys = keys;
    return 0;
}

static int gui_hide_begin(void) {
    const char *run_root = getenv("TG_RUN_ROOT");
    if (!run_root || !*run_root) run_root = TG_PATH_RUN;
    char hide_path[256], ack_path[256];
    snprintf(hide_path, sizeof hide_path, "%s/" TG_FILE_GUI_HIDE, run_root);
    snprintf(ack_path, sizeof ack_path, "%s/" TG_FILE_GUI_HIDDEN, run_root);

    int fd = open(hide_path, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
        close(fd);
        return -1;
    }
    char msg[LEASE_LEN + 1];
    lease_line(msg, 0, FPVOS_KEYS_NONE);
    if (ftruncate(fd, 0) == 0) (void)write(fd, msg, LEASE_LEN);

    for (int i = 0; i < 50; i++) {
        if (access(ack_path, F_OK) == 0) return fd;
        usleep(20000);
    }
    unlink(hide_path);
    close(fd);
    return -1;
}

void fpvos_video_show_ui(fpvos_video_out *v, int show) { /* FPVOS_UI_* */
    if (!v || v->hide_fd < 0) return;
    pthread_mutex_lock(&v->lease_mu);
    if (v->ui_shown != show) (void)lease_write(v, show, v->keys);
    pthread_mutex_unlock(&v->lease_mu);
}

void fpvos_video_claim_keys(fpvos_video_out *v, int keys) {
    if (!v || v->hide_fd < 0) return;
    pthread_mutex_lock(&v->lease_mu);
    if (v->keys != keys) (void)lease_write(v, v->ui_shown, keys);
    pthread_mutex_unlock(&v->lease_mu);
}

/* ---- the layer over the video ---- */

/* its buffers are ours to reuse in turn: nothing to take back */
static int on_over_pop(void *inst, int8_t plane, void *fb, void *user) {
    (void)inst; (void)plane; (void)fb; (void)user;
    return 0;
}

int fpvos_video_overlay_open(fpvos_video_out *v) {
    if (!v || !v->ion || v->over_plane >= 0) return -1;
    int8_t plane = PLANE_GFX1;
    if (H.aquire_plane(v->disp, ACQUIRE_MODE, &plane) != 0) return -1;
    disp_blend_t b = { .enable = 1, .glb_alpha_val = 255, .order = 1 }; /* by each pixel's alpha, over VIDEO0, under the UI */
    if (plane != PLANE_GFX1 || H.blending_set(v->disp, plane, &b) != 0 || H.reg_pop_cb(v->disp, plane, on_over_pop, NULL) != 0)
        goto fail;
    const uint32_t size = PANEL_W * PANEL_H * 4;
    for (int i = 0; i < N_OVER_BUFS; i++) {
        void *f = calloc(1, FRM_DESC_SZ);
        if (!f || H.mem_alloc(v->ion, (void **)((uint8_t *)f + FRM_MEM), size, 0x80, 0, 0) != 0 ||
            H.mem_map(PTR(f, FRM_MEM), &v->over_va[i]) != 0 || !v->over_va[i]) {
            free(f);
            goto fail;
        }
        U32(f, FRM_FMT) = PIXFMT_ARGB8;
        U32(f, FRM_W) = PANEL_W;
        U32(f, FRM_H) = PANEL_H;
        U32(f, FRM_STRIDE) = PANEL_W * 4;
        U32(f, FRM_LUMA_H) = PANEL_H;
        U32(f, FRM_VALID_A) = size;
        U32(f, FRM_PLANES) = 1u;
        v->over[i] = f;
        fpvos_ink_full(&v->over_stale[i]);
    }
    v->over_plane = plane;
    return 0;
fail: /* what was allocated goes with the process */
    (void)H.release_plane(v->disp, plane);
    return -1;
}

static int overlay_push(fpvos_video_out *v, const uint32_t *argb, const fpvos_ink *dirty) {
    _Static_assert(PANEL_W == FPVOS_INK_W && PANEL_H == FPVOS_INK_H, "fpvos_layers.h is for another screen");
    if (!v || v->over_plane < 0) return -1;
    /* in turn: at a few pictures a second, or 30 of the panels moving, the one before last is long off the panel */
    const int i = v->over_next;
    v->over_next = (i + 1) % N_OVER_BUFS;
    for (int k = 0; k < N_OVER_BUFS; k++) {
        if (dirty) fpvos_ink_or(&v->over_stale[k], dirty);
        else fpvos_ink_full(&v->over_stale[k]);
    }
    fpvos_ink_copy(v->over_va[i], argb, &v->over_stale[i]);
    fpvos_ink_reset(&v->over_stale[i]);
    if (H.mem_sync && H.mem_sync(PTR(v->over[i], FRM_MEM), 1) != 0) return -1;
    return H.push_frame(v->disp, v->over_plane, v->over[i]) == 0 ? 0 : -1;
}

int fpvos_video_overlay_show(fpvos_video_out *v, const uint32_t *argb) { return overlay_push(v, argb, NULL); }

int fpvos_video_overlay_show_dirty(fpvos_video_out *v, const uint32_t *argb, const fpvos_ink *dirty) {
    return overlay_push(v, argb, dirty);
}

static void gui_hide_end(int fd) {
    if (fd < 0) return;
    const char *run_root = getenv("TG_RUN_ROOT");
    if (!run_root || !*run_root) run_root = TG_PATH_RUN;
    char hide_path[256], ack_path[256];
    snprintf(hide_path, sizeof hide_path, "%s/" TG_FILE_GUI_HIDE, run_root);
    snprintf(ack_path, sizeof ack_path, "%s/" TG_FILE_GUI_HIDDEN, run_root);
    unlink(hide_path);
    close(fd);
    for (int i = 0; i < 25 && access(ack_path, F_OK) == 0; i++) usleep(20000);
}

static void queue_frame_return(fpvos_video_out *v, void *fb) {
    pthread_mutex_lock(&v->mu);
    if (v->ret_n < (int)(sizeof v->ret_q / sizeof v->ret_q[0])) v->ret_q[v->ret_n++] = fb;
    pthread_cond_signal(&v->ret_cv);
    pthread_mutex_unlock(&v->mu);
}

/* The display does not need it any more */
static void release_shown(fpvos_video_out *v, void *fb) {
    for (int i = 0; fb && i < N_SCALED; i++) {
        if (v->big_frame[i] != fb) continue;
        pthread_mutex_lock(&v->mu);
        v->big_busy[i] = 0;
        v->big_freed[i] = ++v->big_frees;
        pthread_cond_broadcast(&v->big_cv);
        pthread_mutex_unlock(&v->mu);
        return;
    }
    for (int i = 0; fb && i < N_JOINED; i++) {
        if (v->joined[i] != fb) continue;
        pthread_mutex_lock(&v->mu);
        v->joined_busy[i] = 0;
        v->joined_freed[i] = ++v->joined_frees;
        pthread_cond_broadcast(&v->big_cv);
        pthread_mutex_unlock(&v->mu);
        return;
    }
    queue_frame_return(v, fb);
}

static int give_frame_to_vdec(fpvos_video_out *v, void *fb) {
    U32(fb, FRM_VALID_A) = 0;
    U32(fb, FRM_VALID_B) = 0;
    U64(fb, FRM_PTS) = 0;
    void *req[2] = { fb, NULL };
    void *vdec = v->vdec;
    for (int k = 0; k < v->strips_n; k++) /* back to the decoder it is from */
        for (int i = 0; i < N_STRIP_FRAMES; i++)
            if (v->strip[k].frame[i] == fb) vdec = v->strip[k].vdec;
    return H.decstrm(vdec, req);
}

static void *return_worker(void *arg) {
    fpvos_video_out *v = arg;
    for (;;) {
        pthread_mutex_lock(&v->mu);
        while (v->ret_n == 0 && !atomic_load(&v->stop)) pthread_cond_wait(&v->ret_cv, &v->mu);
        if (atomic_load(&v->stop) && v->ret_n == 0) {
            pthread_mutex_unlock(&v->mu);
            break;
        }
        void *fb = v->ret_q[--v->ret_n];
        pthread_mutex_unlock(&v->mu);
        if (give_frame_to_vdec(v, fb) != 0) atomic_fetch_add(&v->errors, 1);
    }
    return NULL;
}

/* Under mu: the panel begins a refresh at `now`, with the newest picture that is ready. The older ones are never seen.
 * (When the display gives a picture back says nothing: skipped ones come back as well, and in no fixed order.) */
static void note_refresh(fpvos_video_out *v, uint64_t now) {
    fpvos_hz_add(&v->screen_hz, (double)now, (double)now);
    const uint32_t n = v->ready_n;
    v->ready_n = 0u;
    if (n == 0u) return;
    atomic_fetch_add(&v->skipped, n - 1u);
    if (v->timing_head - v->timing_tail >= N_TIMINGS) return;
    const uint32_t k = v->timing_head++ % N_TIMINGS;
    v->timing[k].pts = v->ready_pts;
    v->timing[k].decoder_us = (uint32_t)(v->ready_us - v->ready_pts);
    v->timing[k].panel_us = now > v->ready_us ? (uint32_t)(now - v->ready_us) : 0u;
}

/* The kernel's own count of pictures it dropped on the plane, since it started. 0: cannot tell, as before the first picture */
static int kernel_dropped(uint32_t *dropped) {
    FILE *f = fopen("/proc/display/plane", "r"); /* VOP 0, then plane 4, come first */
    if (!f) return 0;
    char line[160];
    int have = 0;
    while (!have && fgets(line, sizeof line, f) && !strstr(line, "plane 5")) {
        const char *p = strstr(line, "frame total drop: ");
        if (p) have = sscanf(p, "frame total drop: %u", dropped) == 1;
    }
    fclose(f);
    return have;
}

static int on_disp_pop(void *inst, int8_t plane, void *fb, void *user) {
    (void)inst; (void)plane;
    fpvos_video_out *v = user;
    if (!fb) return 0;

    void *rel[32];
    int nrel = 0;
    pthread_mutex_lock(&v->mu);
    int me = -1;
    for (int i = 0; i < 32; i++) {
        if (v->held[i].fb == fb) { me = i; break; }
    }
    if (me >= 0) {
        uint32_t seq = v->held[me].seq;
        /* Per-VOP FIFO: reclaim older frames, should the display drop one without a callback. */
        for (int i = 0; i < 32; i++) {
            if (!v->held[i].fb) continue;
            if (i != me && (int32_t)(v->held[i].seq - seq) >= 0) continue;
            rel[nrel++] = v->held[i].fb;
            v->held[i].fb = NULL;
        }
    }
    pthread_mutex_unlock(&v->mu);
    if (nrel > 1) atomic_fetch_add(&v->out_of_order, 1u);

    for (int i = 0; i < nrel; i++) release_shown(v, rel[i]);
    return 0;
}

static int cb_strm_empty(void *user, void *desc) {
    fpvos_video_out *v = user;
    pthread_mutex_lock(&v->mu);
    for (int i = 0; i < N_STRM_BUFS; i++) {
        if (v->strm[i] == desc) { v->strm_busy[i] = 0; break; }
    }
    pthread_cond_signal(&v->strm_cv);
    pthread_mutex_unlock(&v->mu);
    return 0;
}

static int cb_frame_start(void *user, void *desc) {
    (void)user; (void)desc;
    return 0;
}

static int place_at(fpvos_video_out *v, int x, int y);

/* Before a picture goes to the display: the layer where this kind of picture belongs */
static void move_layer(fpvos_video_out *v, const void *fb) {
    int x = -1, y = -1;
    pthread_mutex_lock(&v->mu);
    for (int i = N_BIG_BUFS; i < N_SCALED; i++)
        if (v->big_frame[i] == fb) x = v->slot_x, y = v->slot_y;
    pthread_mutex_unlock(&v->mu);
    if (x < 0) {
        const int w = (int)U32(fb, FRM_W), h = (int)U32(fb, FRM_H);
        x = w < PANEL_W ? ((PANEL_W - w) / 2) & ~1 : 0;
        y = h < PANEL_H ? ((PANEL_H - h) / 2) & ~1 : 0;
    }
    if (x != v->at_x || y != v->at_y) (void)place_at(v, x, y);
}

/* Hands a picture that is ready since `now` to the display */
static void show_picture(fpvos_video_out *v, void *desc, uint64_t pts, uint64_t now) {
    pthread_mutex_lock(&v->mu);
    int slot = -1;
    for (int i = 0; i < 32; i++) {
        if (!v->held[i].fb) { slot = i; break; }
    }
    uint32_t seq = atomic_fetch_add(&v->pushed, 1);
    if (slot >= 0) {
        v->held[slot].fb = desc;
        v->held[slot].seq = seq;
        v->ready_n++;
        v->ready_pts = pts;
        v->ready_us = now;
    }
    for (int i = 0; !v->follow && v->lead_fastest > 0.0 && v->arrived_n < N_ARRIVED && i < N_TIMINGS; i++) {
        if (!v->captured[i].us || v->captured[i].pts != pts) continue;
        v->arrived[v->arrived_n++] = (fpvos_lead_arrival){ .t_us = now, .cap_us = v->captured[i].us };
        v->captured[i].us = 0u;
        break;
    }
    pthread_mutex_unlock(&v->mu);

    move_layer(v, desc);
    if (slot < 0 || H.push_frame(v->disp, v->plane, desc) != 0) {
        if (slot >= 0) {
            pthread_mutex_lock(&v->mu);
            v->held[slot].fb = NULL;
            pthread_mutex_unlock(&v->mu);
        }
        atomic_fetch_add(&v->errors, 1);
        release_shown(v, desc);
    }
}

/* It came too late, or too early after the one before */
static void never_shown(fpvos_video_out *v, void *fb) {
    atomic_fetch_add(&v->pushed, 1);
    atomic_fetch_add(&v->early, 1);
    release_shown(v, fb);
}

/* ---- the panel locked to the camera (fpvos_panel.h) ---- */
#define PUSH_LEAD_US 500.0 /* a picture is handed over this long before its refresh */

static void sleep_until(double t) {
    const struct timespec ts = { .tv_sec = (time_t)(t / 1e6), .tv_nsec = (long)(fmod(t, 1e6) * 1e3) };
    while (t > 0.0 && clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, NULL) == EINTR) { }
}

/* The newest of the pictures whose time has come goes out, for the refresh at `refresh`; without a lock the newest of all */
static void show_due(fpvos_video_out *v, double refresh) {
    void *old[N_WAITING], *fb = NULL;
    uint64_t pts = 0u, ready = 0u;
    int n = 0, k = 0;
    pthread_mutex_lock(&v->mu);
    while (k < v->waiting_n && (!v->pace.locked || fpvos_panel_due(&v->pace, v->waiting[k].capture, refresh))) {
        if (fb) old[n++] = fb;
        fb = v->waiting[k].fb;
        pts = v->waiting[k].pts;
        ready = v->waiting[k++].ready;
    }
    v->waiting_n -= k;
    memmove(v->waiting, v->waiting + k, (size_t)v->waiting_n * sizeof v->waiting[0]);
    pthread_mutex_unlock(&v->mu);
    for (int i = 0; i < n; i++) never_shown(v, old[i]);
    if (fb) show_picture(v, fb, pts, ready);
}

/* A picture is ready: to the display, or if the panel is locked, to those that wait for their refresh */
static void picture_ready(fpvos_video_out *v, void *fb, uint64_t pts, uint64_t now) {
    void *old = NULL;
    int waits = 0;
    pthread_mutex_lock(&v->mu);
    if (v->follow) {
        double capture = v->capture + v->pace.nominal; /* unless the air unit says */
        for (int i = 0; i < N_TIMINGS; i++) {
            if (!v->captured[i].us || v->captured[i].pts != pts) continue;
            capture = (double)v->captured[i].us;
            v->captured[i].us = 0u;
            fpvos_panel_picture(&v->pace, capture, (double)now);
            break;
        }
        v->capture = capture;
        waits = v->pace.locked;
        if (waits) {
            if (v->waiting_n == N_WAITING) {
                old = v->waiting[0].fb;
                memmove(v->waiting, v->waiting + 1, (N_WAITING - 1) * sizeof v->waiting[0]);
                v->waiting_n--;
            }
            v->waiting[v->waiting_n].fb = fb;
            v->waiting[v->waiting_n].pts = pts;
            v->waiting[v->waiting_n].ready = now;
            v->waiting[v->waiting_n++].capture = capture;
        }
    }
    pthread_mutex_unlock(&v->mu);
    if (old) never_shown(v, old);
    if (!waits) show_picture(v, fb, pts, now);
}

/* Returns 0 if the panel is not to be locked any more */
static int lock_panel(fpvos_video_out *v) {
    pthread_mutex_lock(&v->mu);
    const fpvos_panel p = v->pace;
    pthread_mutex_unlock(&v->mu);
    if (!p.want) return 1;
    double refresh = 0.0;
    const double t0 = (double)mono_us();
    const int ok = panel_out_align(&v->panel, p.h, p.v, p.at, &refresh) == 0;
    pthread_mutex_lock(&v->mu);
    if (ok) fpvos_panel_done(&v->pace, refresh, (double)mono_us());
    pthread_mutex_unlock(&v->mu);
    if (ok) printf("panel: locked to the camera: %.3f Hz, %d x %d, it was dark for %.0f ms%s", 1e6 / fpvos_panel_period(p.h, p.v), p.h, p.v,
                   ((double)mono_us() - t0) / 1e3, p.locked ? "" : "\n");
    if (ok && p.locked) printf("; pictures had waited %.1f ms too long\n", p.off / 1e3);
    fflush(stdout);
    return ok;
}

static void unlock_panel(fpvos_video_out *v, const char *why) {
    pthread_mutex_lock(&v->mu);
    v->follow = 0;
    v->pace.locked = v->pace.want = 0;
    pthread_mutex_unlock(&v->mu);
    show_due(v, 0.0);
    if (why) printf("panel: %s, not locked any more\n", why);
    fflush(stdout);
    (void)panel_out_restore(&v->panel);
}

/* At a refresh: what the screen asks of the camera */
static void lead_step(fpvos_video_out *v, uint64_t vb) {
    fpvos_lead_run *r = v->lead_run;
    if (!r) return;
    fpvos_lead_arrival in[N_ARRIVED];
    pthread_mutex_lock(&v->mu);
    const unsigned n = v->arrived_n;
    memcpy(in, v->arrived, n * sizeof in[0]);
    v->arrived_n = 0u;
    const double fastest = v->follow ? 0.0 : v->lead_fastest;
    r->tight = v->lead_tight;
    const double screen = fpvos_hz_over(&v->screen_hz) >= 2.0 ? fpvos_hz_of(&v->screen_hz) : 0.0;
    /* by the air unit's own clock: the first pictures come late after a pause, and by ours that reads as another rate for seconds */
    const double camera_us = fpvos_hz_over(&v->camera_hz) >= 2.0 ? v->camera_hz.period : 0.0;
    pthread_mutex_unlock(&v->mu);
    const int was_running = r->running, was_held = r->running && r->lead.held;
    if (fpvos_lead_vblank(r, vb, in, n, screen > 0.0 ? 1e6 / screen : 0.0, camera_us, fastest)) {
        pthread_mutex_lock(&v->mu);
        v->lead_period = r->period_q8, v->lead_anchor = r->anchor, v->lead_seq = r->seq;
        pthread_mutex_unlock(&v->mu);
    }
    const int held = r->running && r->lead.held;
    if (r->running != was_running)
        printf("lead: %s\n", r->running ? "on: the air unit's camera is to follow the screen's refresh" : r->why);
    if (held != was_held) printf("lead: %s\n", held ? "the camera is in step" : "the camera is out of step");
    if (r->running && r->lead.have && vb - v->lead_said_us >= 5000000u) {
        v->lead_said_us = vb;
        printf("lead: expected wait %.2f ms, %.1f%% too late (%u pictures), the camera %+.0f us from its grid, "
               "frame %.3f us on its clock\n", r->lead.wait_us / 1e3, r->lead.late * 100.0, (unsigned)r->lead.n,
               r->lead.follow_err, r->lead.T);
    }
    if (r->running != was_running || held != was_held) fflush(stdout);
}

/* Waits for each refresh: notes which picture it shows, and hands over the next one in time if the panel is locked */
static void *refresh_worker(void *arg) {
    fpvos_video_out *v = arg;
    int bad = 0, astray = 0;
    uint64_t looked = 0u;
#if defined(__linux__)
    (void)prctl(PR_SET_TIMERSLACK, 1000ul); /* ns; this thread only */
    (void)setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), -15);
#endif
    while (!atomic_load(&v->stop) && bad < 100) {
        pthread_mutex_lock(&v->mu);
        const int follow = v->follow;
        pthread_mutex_unlock(&v->mu);
        if (follow && !lock_panel(v)) unlock_panel(v, "it cannot be set");
        if (H.wait_sync(v->disp) != 0) {
            if (++bad == 20 && follow) unlock_panel(v, "it does not say when it refreshes");
            usleep(10000);
            continue;
        }
        bad = 0;
        const uint64_t now = mono_us();
        pthread_mutex_lock(&v->mu);
        note_refresh(v, now);
        if (v->follow) fpvos_panel_refresh(&v->pace, (double)now);
        const int locked = v->pace.locked;
        const double next = locked ? fpvos_panel_next(&v->pace, (double)now + v->lead + 100.0) : 0.0;
        pthread_mutex_unlock(&v->mu);
        lead_step(v, now);
        uint32_t dropped;
        if (!atomic_load(&v->have_dropped) && atomic_load(&v->pushed) && kernel_dropped(&dropped)) {
            atomic_store(&v->dropped, dropped);
            atomic_store(&v->have_dropped, 1);
        }
        if (now - looked > 1000000u) {
            looked = now;
            pthread_mutex_lock(&v->mu);
            const int again = fpvos_panel_astray(&v->pace);
            pthread_mutex_unlock(&v->mu);
            astray = again ? astray + 1 : 0;
            if (again) {
                printf("panel: it does not refresh at the rate it was set to\n");
                panel_out_again(&v->panel);
            }
            if (follow && !panel_out_is_ours(&v->panel)) unlock_panel(v, "another program has set it");
            else if (astray > 3) unlock_panel(v, "it cannot be set");
        }
        if (locked) sleep_until(next - v->lead);
        show_due(v, next);
    }
    unlock_panel(v, NULL);
    pthread_mutex_lock(&v->mu);
    v->helpers--;
    pthread_cond_broadcast(&v->big_cv);
    pthread_mutex_unlock(&v->mu);
    return NULL;
}

int fpvos_video_follow(fpvos_video_out *v, unsigned fps) {
    if (!v || !v->panel_known) return -1;
    const char *lead = getenv("FPVOS_PANEL_LEAD"), *part = getenv("FPVOS_PANEL_PART"); /* bench: us; 0..1 */
    pthread_mutex_lock(&v->mu);
    v->lead = lead ? strtod(lead, NULL) : PUSH_LEAD_US;
    const int r = fpvos_panel_init(&v->pace, fps, v->lead);
    if (part) v->pace.part = strtod(part, NULL);
    v->follow = r == 0;
    pthread_mutex_unlock(&v->mu);
    return r;
}

void fpvos_video_lead_camera(fpvos_video_out *v, double fastest_hz, int tight) {
    if (!v) return;
    pthread_mutex_lock(&v->mu);
    v->lead_fastest = fastest_hz;
    v->lead_tight = tight;
    pthread_mutex_unlock(&v->mu);
}

uint32_t fpvos_video_lead(fpvos_video_out *v, uint32_t *period_q8, uint32_t *anchor) {
    *period_q8 = *anchor = 0u;
    if (!v) return 0u;
    pthread_mutex_lock(&v->mu);
    *period_q8 = v->lead_period, *anchor = v->lead_anchor;
    const uint32_t seq = v->lead_seq;
    pthread_mutex_unlock(&v->mu);
    return seq;
}

void fpvos_video_rates(fpvos_video_out *v, double *camera_hz, double *camera_s, double *screen_hz, double *screen_s) {
    *camera_hz = *camera_s = *screen_hz = *screen_s = 0.0;
    if (!v) return;
    pthread_mutex_lock(&v->mu);
    *camera_hz = fpvos_hz_of(&v->camera_hz), *camera_s = fpvos_hz_over(&v->camera_hz);
    *screen_hz = fpvos_hz_of(&v->screen_hz), *screen_s = fpvos_hz_over(&v->screen_hz);
    pthread_mutex_unlock(&v->mu);
}

void fpvos_video_captured(fpvos_video_out *v, uint64_t pts_us, uint64_t capture_us) {
    if (!v) return;
    pthread_mutex_lock(&v->mu);
    fpvos_hz_add(&v->camera_hz, (double)capture_us, (double)pts_us);
    const uint32_t i = v->captured_n++ % N_TIMINGS;
    v->captured[i].pts = pts_us;
    v->captured[i].us = capture_us;
    pthread_mutex_unlock(&v->mu);
}

int fpvos_video_panel_reset(void) {
    void *dev = NULL, *disp = NULL;
    uint32_t zero = 0;
    if (hal_load_once(1) < 0 || H.device_open("/dev/dji_display", &zero, &dev) != 0 || H.display_open(dev, &disp, 0) != 0) return 1;
    const int r = panel_out_reset(g_hal_lib, disp);
    (void)H.display_close(dev, &disp);
    (void)H.device_close(dev);
    return r ? 1 : 0;
}

static int place_at(fpvos_video_out *v, int x, int y) {
    disp_blend_t b = {
        .enable = 1,
        .glb_alpha_en = 1,
        .glb_alpha_val = 255,
        .alg = 0,
        .order = 0,
        .pos = 0,
        .hoffset = x,
        .voffset = y,
    };
    v->at_x = x, v->at_y = y;
    return H.blending_set(v->disp, v->plane, &b);
}

/* Where on the panel a picture of this size goes: the middle */
static int place(fpvos_video_out *v, int w, int h) {
    return place_at(v, w < PANEL_W ? ((PANEL_W - w) / 2) & ~1 : 0, h < PANEL_H ? ((PANEL_H - h) / 2) & ~1 : 0);
}

int fpvos_video_slot(fpvos_video_out *v, int on, int x, int y) {
    if (!v) return 0;
    pthread_mutex_lock(&v->mu);
    v->slot_on = on, v->slot_x = x, v->slot_y = y;
    const int can = v->engine && !v->slot_failed;
    pthread_mutex_unlock(&v->mu);
    return can;
}

static void strips_fail(fpvos_video_out *v, const char *why) {
    if (!atomic_exchange(&v->strips_failed, 1)) fprintf(stderr, "video_out: strips: %s\n", why);
}

/* The strips of one picture, stacked: each without the rows it shares with its neighbours. 0: done */
static int compose(fpvos_video_out *v, void *to, const strip_set *set) {
    int y = 0;
    for (int k = 0; k < v->strips_n; k++) {
        const int top = k ? (int)v->overlap : 0, bottom = k + 1 < v->strips_n ? (int)v->overlap : 0, rows = v->strip[k].h - top - bottom;
        if (rows <= 0 || y + rows > v->h) return -1;
        const int r = fpvos_enlarge_rows(&v->enlarge, to, set->fb[k], v->w, top, rows, y);
        if (r) return r;
        y += rows;
    }
    return y == v->h ? 0 : -1;
}

/* mu is held, and released while it works: a complete set of strips becomes the picture that is next */
static void join_strips(fpvos_video_out *v) {
    if (!v->complete.have) return;
    int j = -1; /* the longest free: one that only just came back may still be on the panel, and writing into it would tear the picture */
    for (int i = 0; i < N_JOINED; i++)
        if (!v->joined_busy[i] && (j < 0 || v->joined_freed[i] < v->joined_freed[j])) j = i;
    if (j < 0) return;
    const strip_set set = v->complete;
    v->complete.have = 0u;
    v->joined_busy[j] = 1;
    pthread_mutex_unlock(&v->mu);
    void *to = v->joined[j], *old = NULL;
    const int r = atomic_load(&v->stop) ? -1 : compose(v, to, &set);
    for (int k = 0; k < v->strips_n; k++) queue_frame_return(v, set.fb[k]);
    if (r) {
        if (!atomic_load(&v->stop)) strips_fail(v, "the 2D engine does not put them together");
        release_shown(v, to);
        pthread_mutex_lock(&v->mu);
        return;
    }
    U64(to, FRM_PTS) = set.pts;
    atomic_store(&v->unjoined, 0u);
    atomic_fetch_add(&v->joins, 1u);
    atomic_fetch_add(&v->decoded, 1u);
    pthread_mutex_lock(&v->mu);
    old = v->todo;
    v->todo = to;
    if (!old) return;
    pthread_mutex_unlock(&v->mu);
    never_shown(v, old);
    pthread_mutex_lock(&v->mu);
}

/* Puts strips together and enlarges/scales, whichever is wanted */
static void *enlarge_worker(void *arg) {
    fpvos_video_out *v = arg;
    int failed = 0;
    pthread_mutex_lock(&v->mu);
    while (!atomic_load(&v->stop)) {
        join_strips(v);
        const int slot = v->slot_on && !v->slot_failed, big = v->big && !failed;
        int b = -1;
        /* The longest free: one that only just came back may still be on the panel, and writing into it tears the picture */
        for (int i = slot ? N_BIG_BUFS : 0, end = i + N_BIG_BUFS; v->todo && (slot || big) && i < end; i++)
            if (v->big_frame[i] && !v->big_busy[i] && (b < 0 || v->big_freed[i] < v->big_freed[b])) b = i;
        if (!v->todo || (b < 0 && (slot || big))) {
            pthread_cond_wait(&v->big_cv, &v->mu);
            continue;
        }
        void *from = v->todo;
        v->todo = NULL;
        if (b >= 0) v->big_busy[b] = 1;
        pthread_mutex_unlock(&v->mu);
        const uint64_t pts = U64(from, FRM_PTS);
        int made = 0;
        if (b >= 0) {
            const int r = !slot && v->enlarge.n == v->big_limit ? -1 :
                fpvos_enlarge_picture_to(&v->enlarge, v->big_frame[b], from, slot ? FPVOS_SLOT_W : v->big_w, slot ? FPVOS_SLOT_H : v->big_h);
            made = !r;
            if (r) {
                fprintf(stderr, "video_out: the 2D engine fails (%d), %s\n", r, slot ? "no picture in the box" : "the picture stays small");
                pthread_mutex_lock(&v->mu);
                if (slot) v->slot_failed = 1;
                else failed = 1;
                pthread_mutex_unlock(&v->mu);
            }
        }
        if (atomic_load(&v->stop)) { /* the display may be closed */
            pthread_mutex_lock(&v->mu);
            break;
        }
        if (made) {
            release_shown(v, from);
            picture_ready(v, v->big_frame[b], pts, mono_us());
        } else { /* as it is, in the middle */
            if (b >= 0) release_shown(v, v->big_frame[b]);
            picture_ready(v, from, pts, mono_us());
        }
        pthread_mutex_lock(&v->mu);
    }
    v->helpers--;
    pthread_cond_broadcast(&v->big_cv);
    pthread_mutex_unlock(&v->mu);
    return NULL;
}

static int cb_frame_full(void *user, void *desc) {
    fpvos_video_out *v = user;
    const uint64_t now = mono_us();
    const int whole = U32(desc, FRM_VALID_A) != 0 && U32(desc, FRM_VALID_B) != 0;
    if ((!whole && U64(desc, FRM_PTS) == 0) || atomic_load(&v->stop)) { /* an empty buffer coming back */
        queue_frame_return(v, desc);
        return 0;
    }
    if (whole) {
        atomic_fetch_add(&v->decoded, 1);
    } else {
        /* A picture with damage: the decoder leaves the plane sizes out. Show it all the same, the
         * stream repairs itself by intra refresh and has no regular keyframes to wait for. */
        U32(desc, FRM_VALID_A) = (uint32_t)(v->stride * v->h);
        U32(desc, FRM_VALID_B) = (uint32_t)(v->stride * v->h / 2);
    }

    pthread_mutex_lock(&v->mu);
    const int boxed = v->engine && v->slot_on && !v->slot_failed;
    pthread_mutex_unlock(&v->mu);

    if (!v->big && !boxed) {
        picture_ready(v, desc, U64(desc, FRM_PTS), now);
        return 0;
    }
    pthread_mutex_lock(&v->mu);
    void *old = v->todo; /* the display would skip it as well */
    v->todo = desc;
    pthread_cond_broadcast(&v->big_cv);
    pthread_mutex_unlock(&v->mu);
    if (old) {
        never_shown(v, old);
    }
    return 0;
}

static int cb_error(void *user, int code) {
    fpvos_video_out *v = user;
    (void)code;
    atomic_fetch_add(&v->errors, 1);
    return 0;
}

/* An NV12 picture's description for the HAL, with memory of `size` bytes */
static void *make_frame(fpvos_video_out *v, int w, int h, int stride, uint32_t size, void **va) {
    void *f = calloc(1, FRM_DESC_SZ);
    if (!f || H.mem_alloc(v->ion, (void **)((uint8_t *)f + FRM_MEM), size, 0x80, 0, 0) != 0 ||
        H.mem_map(PTR(f, FRM_MEM), va) != 0 || !*va) {
        free(f);
        return NULL;
    }
    U32(f, FRM_FMT) = PIXFMT_NV12;
    U32(f, FRM_W) = (uint32_t)w;
    U32(f, FRM_H) = (uint32_t)h;
    U32(f, FRM_STRIDE) = (uint32_t)stride;
    U32(f, FRM_LUMA_H) = (uint32_t)h;
    U32(f, FRM_UV_STRIDE) = (uint32_t)stride;
    U32(f, FRM_UV_OFF) = (uint32_t)(h * stride);
    U32(f, FRM_UV_H) = (uint32_t)(h / 2);
    U32(f, FRM_PLANES) = 2u;
    return f;
}

static int start_helper(fpvos_video_out *v, void *(*run)(void *)) {
    pthread_t t;
    pthread_mutex_lock(&v->mu);
    const int r = pthread_create(&t, NULL, run, v);
    if (r == 0) {
        v->helpers++;
        (void)pthread_detach(t);
    }
    pthread_mutex_unlock(&v->mu);
    return r;
}

/* A decoder for pictures of this kind: `user` gets its callbacks. NULL: none */
static void *decoder_open(const char *name, int codec, void *user, void *strm_empty, void *frame_full, void *error) {
    vdec_open_cfg_t oc;
    memset(&oc, 0, sizeof oc);
    oc.codec = (codec == FPVOS_CODEC_HEVC) ? 1u : 0u;
    oc.one = 1u;
    oc.strm_empty_cb = strm_empty;
    oc.frame_start_cb = (void *)(uintptr_t)cb_frame_start;
    oc.frame_full_cb = frame_full;
    oc.error_cb = error;
    for (int i = 0; i < 4; i++) oc.user[i] = user;
    void *vdec = NULL;
    if (H.device_open(name, &oc, &vdec) == 0) return vdec;
    fprintf(stderr, "video_out: %s open failed\n", name);
    return NULL;
}

/* Its input buffers and its pictures, of width x height, and it takes them. 0: it runs */
static int decoder_run(fpvos_video_out *v, void *vdec, vdec_pool_t *pool, void **strm_va, void **frame_va, int width, int height, int stride) {
    const long pg = sysconf(_SC_PAGESIZE);
    const uint32_t fsize = (uint32_t)align_up((stride * align_up(height, 16) * 3) / 2 + (int)pg, (int)pg);
    for (uint32_t i = 0; i < pool->nstrm; i++) {
        void *s = calloc(1, STRM_DESC_SZ);
        if (!s || H.mem_alloc(v->ion, (void **)((uint8_t *)s + STRM_MEM), STRM_BUF_SZ, 0x80, 0, 0) != 0 ||
            H.mem_map(PTR(s, STRM_MEM), &strm_va[i]) != 0 || !strm_va[i]) {
            free(s);
            return -1;
        }
        U32(s, STRM_W) = (uint32_t)width;
        U32(s, STRM_H) = (uint32_t)height;
        pool->strms[i] = s;
    }
    for (uint32_t i = 0; i < pool->nframes; i++)
        if (!(pool->frames[i] = make_frame(v, width, height, stride, fsize, &frame_va[i]))) return -1;
    vdec_start_cfg_t sc;
    memset(&sc, 0, sizeof sc);
    sc.pool = pool;
    sc.stride_align = STRIDE_ALIGN;
    sc.no_reorder = 1u;
    if (H.device_start(vdec, &sc) != 0) {
        fprintf(stderr, "video_out: the decoder does not start\n");
        return -1;
    }
    for (uint32_t i = 0; i < pool->nframes; i++)
        if (give_frame_to_vdec(v, pool->frames[i]) != 0) return -1;
    return 0;
}

/* The decoder for whole pictures */
static int decoder_start(fpvos_video_out *v) {
    v->stride = align_up(align_up(v->w, 16), STRIDE_ALIGN);
    v->vdec = decoder_open(VDEC_NAME[0], v->codec, v, (void *)(uintptr_t)cb_strm_empty, (void *)(uintptr_t)cb_frame_full, (void *)(uintptr_t)cb_error);
    v->pool = (vdec_pool_t){ v->frame, v->strm, N_FRAME_BUFS, N_STRM_BUFS };
    return v->vdec ? decoder_run(v, v->vdec, &v->pool, v->strm_va, v->frame_va, v->w, v->h, v->stride) : -1;
}

/* ---- pictures in strips ---- */

static int cb_strip_strm_empty(void *user, void *desc) {
    strip_dec *d = user;
    fpvos_video_out *v = d->v;
    pthread_mutex_lock(&v->mu);
    for (int i = 0; i < N_STRIP_STRM; i++)
        if (d->strm[i] == desc) d->strm_busy[i] = 0;
    pthread_cond_broadcast(&v->strm_cv);
    pthread_mutex_unlock(&v->mu);
    return 0;
}

/* The strips of a picture are collected; with the last one it goes to the worker. A newer picture's strip ends the wait. */
static int cb_strip_frame_full(void *user, void *desc) {
    strip_dec *d = user;
    fpvos_video_out *v = d->v;
    const int k = (int)(d - v->strip);
    const int whole = U32(desc, FRM_VALID_A) != 0 && U32(desc, FRM_VALID_B) != 0;
    const uint64_t pts = U64(desc, FRM_PTS);
    pthread_mutex_lock(&v->mu);
    d->answered = 1;
    pthread_cond_broadcast(&v->strm_cv);
    pthread_mutex_unlock(&v->mu);
    if ((!whole && pts == 0) || atomic_load(&v->stop)) {
        queue_frame_return(v, desc);
        return 0;
    }
    if (!whole) {
        U32(desc, FRM_VALID_A) = (uint32_t)(d->stride * d->h);
        U32(desc, FRM_VALID_B) = (uint32_t)(d->stride * d->h / 2);
    }
    void *back[2 * FPVOS_STRIPS_MAX];
    int n = 0;
    pthread_mutex_lock(&v->mu);
    if (pts < v->coming.pts) {
        back[n++] = desc;
    } else {
        if (pts > v->coming.pts) {
            for (int i = 0; i < FPVOS_STRIPS_MAX; i++)
                if (v->coming.have >> i & 1u) back[n++] = v->coming.fb[i];
            v->coming.have = 0u;
            v->coming.pts = pts;
        }
        if (v->coming.have >> k & 1u) back[n++] = v->coming.fb[k];
        v->coming.fb[k] = desc;
        v->coming.have |= 1u << k;
        if (v->coming.have == (1u << v->strips_n) - 1u) {
            for (int i = 0; i < FPVOS_STRIPS_MAX; i++)
                if (v->complete.have >> i & 1u) back[n++] = v->complete.fb[i];
            v->complete = v->coming;
            v->coming.have = 0u;
            pthread_cond_broadcast(&v->big_cv);
        }
    }
    pthread_mutex_unlock(&v->mu);
    for (int i = 0; i < n; i++) queue_frame_return(v, back[i]);
    return 0;
}

static int cb_strip_error(void *user, int code) {
    strip_dec *d = user;
    (void)code;
    atomic_fetch_add(&d->v->errors, 1);
    pthread_mutex_lock(&d->v->mu);
    d->answered = 1;
    pthread_cond_broadcast(&d->v->strm_cv);
    pthread_mutex_unlock(&d->v->mu);
    return 0;
}

static int strip_start(fpvos_video_out *v, strip_dec *d, int width, int height) {
    d->v = v;
    d->w = width;
    d->h = height;
    d->stride = align_up(align_up(width, 16), STRIDE_ALIGN);
    d->vdec = decoder_open(VDEC_NAME[1 + (d - v->strip)], FPVOS_CODEC_HEVC, d, (void *)(uintptr_t)cb_strip_strm_empty,
                           (void *)(uintptr_t)cb_strip_frame_full, (void *)(uintptr_t)cb_strip_error);
    d->pool = (vdec_pool_t){ d->frame, d->strm, N_STRIP_FRAMES, N_STRIP_STRM };
    return d->vdec ? decoder_run(v, d->vdec, &d->pool, d->strm_va, d->frame_va, width, height, d->stride) : -1;
}

/* Whether the strips make the picture that everything behind the decoders is set up for */
static int strips_fit(const fpvos_video_out *v) {
    int height = -2 * (int)v->overlap * (v->strips_n - 1);
    for (int k = 0; k < v->strips_n; k++) {
        if (v->strip[k].first_w != v->w) return 0;
        height += v->strip[k].first_h;
    }
    return height == v->h;
}

static int strip_decoders(const fpvos_video_out *v) {
    int n = 0;
    for (int k = 0; k < FPVOS_STRIPS_MAX; k++) n += v->strip[k].vdec != NULL;
    return n;
}

int fpvos_video_strips_failed(const fpvos_video_out *v) { return v ? atomic_load(&v->strips_failed) : 0; }

uint32_t fpvos_video_strips_joined(const fpvos_video_out *v) { return v ? atomic_load(&v->joins) : 0u; }

static struct timespec in_ms(long ms) {
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    t.tv_nsec += ms * 1000000L;
    t.tv_sec += t.tv_nsec / 1000000000L;
    t.tv_nsec %= 1000000000L;
    return t;
}

static int strip_feed(fpvos_video_out *v, strip_dec *d, const uint8_t *au, size_t len, uint64_t pts_us) {
    const struct timespec dl = in_ms(200);
    int idx = -1;
    pthread_mutex_lock(&v->mu);
    for (;;) {
        for (int i = 0; i < N_STRIP_STRM && idx < 0; i++)
            if (!d->strm_busy[i]) idx = i;
        if (idx >= 0 || pthread_cond_timedwait(&v->strm_cv, &v->mu, &dl) != 0) break;
    }
    if (idx >= 0) d->strm_busy[idx] = 1;
    pthread_mutex_unlock(&v->mu);
    if (idx < 0) {
        strips_fail(v, "a decoder takes nothing more");
        return -2;
    }
    void *s = d->strm[idx];
    memcpy(d->strm_va[idx], au, len);
    U32(s, STRM_LEN) = (uint32_t)len;
    U64(s, STRM_PTS) = pts_us;
    void *req[2] = { NULL, s };
    if (H.decstrm(d->vdec, req) == 0) return 0;
    pthread_mutex_lock(&v->mu);
    d->strm_busy[idx] = 0;
    pthread_mutex_unlock(&v->mu);
    atomic_fetch_add(&v->errors, 1);
    return -3;
}

static void strips_forget_first(fpvos_video_out *v) {
    for (int k = 0; k < FPVOS_STRIPS_MAX; k++) {
        free(v->strip[k].first);
        v->strip[k].first = NULL;
    }
}

/* Every strip's first keyframe is here. All the decoders are opened with none of them decoding, then each decodes its first picture alone; from
 * the next picture on they run side by side. */
static int strips_open(fpvos_video_out *v) {
    if (!strips_fit(v)) {
        strips_fail(v, "they do not make the picture that was asked for");
        return -4;
    }
    for (int k = 0; k < v->strips_n; k++)
        if (strip_start(v, &v->strip[k], v->strip[k].first_w, v->strip[k].first_h) != 0) {
            strips_fail(v, "no decoder for one of them");
            return -4;
        }
    for (int k = 0; k < v->strips_n; k++) {
        strip_dec *d = &v->strip[k];
        const int r = strip_feed(v, d, d->first, d->first_len, d->first_pts);
        if (r != 0) return r;
        const struct timespec dl = in_ms(100);
        pthread_mutex_lock(&v->mu);
        while (!d->answered && pthread_cond_timedwait(&v->strm_cv, &v->mu, &dl) == 0) { }
        const int answered = d->answered;
        pthread_mutex_unlock(&v->mu);
        if (!answered) printf("video_out: strip %d: no first picture within 100 ms\n", k);
    }
    strips_forget_first(v);
    atomic_fetch_add(&v->unjoined, 1u);
    printf("video_out: %d strips of a %dx%d picture, %u rows shared at each join: their decoders run\n", v->strips_n, v->w, v->h, v->overlap);
    fflush(stdout);
    return 0;
}

int fpvos_video_submit_strip(fpvos_video_out *v, unsigned k, unsigned overlap, const uint8_t *au, size_t len, uint64_t pts_us) {
    if (!v || !au || len == 0u || len > STRM_BUF_SZ || (int)k >= v->strips_n || v->started || atomic_load(&v->strips_failed)) return -1;
    strip_dec *d = &v->strip[k];
    if (!d->vdec) { /* its size is in the first keyframe */
        int w = 0, h = 0;
        if (!fpvos_hevc_size(au, len, &w, &h)) return 0;
        uint8_t *copy = malloc(len);
        if (!copy) return -1;
        memcpy(copy, au, len);
        free(d->first);
        d->first = copy, d->first_len = len, d->first_pts = pts_us;
        d->first_w = w, d->first_h = h;
        v->overlap = overlap;
        for (int j = 0; j < v->strips_n; j++) /* of one picture, or what follows would not fit the older ones */
            if (!v->strip[j].first || v->strip[j].first_pts != pts_us) return 0;
        for (int j = 0; j < v->strips_n; j++) printf("video_out: strip %d is %dx%d\n", j, v->strip[j].first_w, v->strip[j].first_h);
        fflush(stdout); /* should a decoder take the goggles with it */
        return strips_open(v);
    }
    const int r = strip_feed(v, d, au, len, pts_us);
    if (r == 0 && (int)k == v->strips_n - 1 && atomic_fetch_add(&v->unjoined, 1u) >= STRIPS_DEAD) strips_fail(v, "no picture comes out of the decoders");
    return r;
}

static int g_picture = 100;

void fpvos_video_picture_size(int percent) { g_picture = percent; }

fpvos_video_out *fpvos_video_open(int codec, int width, int height, int hide_gui, int strips) {
    if (strips < 2 || strips > FPVOS_STRIPS_MAX) strips = 0;
    if (width <= 0 || height <= 0 || hal_load_once(1 + strips) < 0) return NULL;
    fpvos_video_out *v = calloc(1, sizeof *v);
    if (!v) return NULL;

    v->hide_fd = -1;
    v->panel.guard = -1;
    v->plane = PLANE_VIDEO0;
    v->over_plane = -1;
    pthread_mutex_init(&v->lease_mu, NULL);
    v->w = width;
    v->h = height;
    v->codec = codec;
    v->strips_n = strips;
    v->started = !strips;
    v->lead_run = calloc(1, sizeof *v->lead_run); /* NULL: the camera is let be */
    pthread_mutex_init(&v->mu, NULL);
    pthread_cond_init(&v->strm_cv, NULL);
    pthread_cond_init(&v->ret_cv, NULL);
    pthread_cond_init(&v->big_cv, NULL);
    atomic_init(&v->stop, 0);
    const char *limit = getenv("FPVOS_ENLARGE"); /* bench: so many pictures, then as if the engine failed; 0: none */
    v->big_limit = limit ? (uint32_t)strtoul(limit, NULL, 0) : UINT32_MAX;
    const int big_w = fpvos_enlarge_width(width, height);
    v->engine = v->big_limit && fpvos_enlarge_open(&v->enlarge, g_hal_lib, big_w) == 0;
    v->big = (big_w || g_picture < 100) && v->engine;
    if (strips && !v->engine) strips_fail(v, "there is no 2D engine to put them together");
    int show_w = width, show_h = height;
    if (v->big) fpvos_picture_dims(big_w ? big_w : width, big_w ? FPVOS_ENLARGE_TO_H : height, g_picture, &show_w, &show_h);
    v->big_w = show_w, v->big_h = show_h;

    if (hide_gui) {
        v->hide_fd = gui_hide_begin();
        if (v->hide_fd < 0) {
            fprintf(stderr, "video_out: core.display gui_hide lease unavailable\n");
            goto fail;
        }
    }

    uint32_t zero = 0;
    if (H.device_open("/dev/dji_display", &zero, &v->disp_dev) != 0 ||
        H.display_open(v->disp_dev, &v->disp, 0) != 0 ||
        H.aquire_plane(v->disp, ACQUIRE_MODE, &v->plane) != 0) {
        fprintf(stderr, "video_out: cannot acquire VIDEO0 plane\n");
        goto fail;
    }

    if (place(v, show_w, show_h) != 0 ||
        H.reg_pop_cb(v->disp, v->plane, on_disp_pop, v) != 0) {
        fprintf(stderr, "video_out: VIDEO0 blending/callback setup failed\n");
        goto fail;
    }

    v->panel_known = !TG_S2DSP_BOARD_N3 && /* the N3 panel runs at 60 Hz, not 100 */
        panel_out_open(&v->panel, g_hal_lib, v->disp) == 0;

    if (H.device_open("/dev/ion0", &zero, &v->ion) != 0 ||
        H.device_start(v->ion, &zero) != 0) {
        fprintf(stderr, "video_out: /dev/ion0 open/start failed\n");
        goto fail;
    }

    if (!v->strips_n && decoder_start(v) != 0) goto fail; /* else with the first whole picture, if no strips come */
    if (v->big) {
        const int stride = align_up(show_w, STRIDE_ALIGN), size = stride * show_h * 3 / 2;
        for (int i = 0; i < N_BIG_BUFS; i++) {
            void *f = v->big_frame[i] = make_frame(v, show_w, show_h, stride, (uint32_t)align_up(size, (int)sysconf(_SC_PAGESIZE)), &v->big_va[i]);
            if (!f) goto fail;
            U32(f, FRM_VALID_A) = (uint32_t)(stride * show_h);
            U32(f, FRM_VALID_B) = (uint32_t)(stride * show_h / 2);
        }
    }

    if (v->engine) { /* the Stats box's scaled frames */
        const int bstride = align_up(FPVOS_SLOT_W, STRIDE_ALIGN), size = bstride * FPVOS_SLOT_H * 3 / 2;
        for (int i = N_BIG_BUFS; i < N_SCALED; i++) {
            void *f = v->big_frame[i] = make_frame(v, FPVOS_SLOT_W, FPVOS_SLOT_H, bstride, (uint32_t)align_up(size, (int)sysconf(_SC_PAGESIZE)), &v->big_va[i]);
            if (!f) goto fail;
            U32(f, FRM_VALID_A) = (uint32_t)(bstride * FPVOS_SLOT_H);
            U32(f, FRM_VALID_B) = (uint32_t)(bstride * FPVOS_SLOT_H / 2);
        }
    }

    if (v->strips_n) {
        const int stride = align_up(width, STRIDE_ALIGN), size = stride * height * 3 / 2;
        for (int i = 0; i < N_JOINED; i++) {
            void *f = v->joined[i] = make_frame(v, width, height, stride, (uint32_t)align_up(size, (int)sysconf(_SC_PAGESIZE)), &v->joined_va[i]);
            if (!f) goto fail;
            U32(f, FRM_VALID_A) = (uint32_t)(stride * height);
            U32(f, FRM_VALID_B) = (uint32_t)(stride * height / 2);
        }
    }
    if (pthread_create(&v->ret_thread, NULL, return_worker, v) != 0) goto fail;
    v->ret_started = 1;
    if ((v->engine || strips) && start_helper(v, enlarge_worker) != 0) goto fail;
    if (H.wait_sync) (void)start_helper(v, refresh_worker);
    return v;

fail:
    fpvos_video_close(v);
    return NULL;
}

int fpvos_video_submit_au(fpvos_video_out *v, const uint8_t *au, size_t len, uint64_t pts_us) {
    if (!v || !au || len == 0u || len > STRM_BUF_SZ) return -1;
    if (!v->started) { /* strips were wanted, and none came */
        v->started = strip_decoders(v) == 0 && decoder_start(v) == 0 ? 1 : -1;
        if (v->started < 0) strips_fail(v, "no decoder for whole pictures after them");
    }
    if (v->started < 0) return -4;

    struct timespec dl;
    clock_gettime(CLOCK_REALTIME, &dl);
    dl.tv_nsec += 200 * 1000000L;
    if (dl.tv_nsec >= 1000000000L) { dl.tv_sec++; dl.tv_nsec -= 1000000000L; }

    pthread_mutex_lock(&v->mu);
    int idx = -1;
    for (;;) {
        for (int i = 0; i < N_STRM_BUFS; i++) {
            if (!v->strm_busy[i]) { idx = i; break; }
        }
        if (idx >= 0) break;
        if (pthread_cond_timedwait(&v->strm_cv, &v->mu, &dl) != 0) break;
    }
    if (idx >= 0) v->strm_busy[idx] = 1;
    pthread_mutex_unlock(&v->mu);
    if (idx < 0) return -2;

    void *s = v->strm[idx];
    memcpy(v->strm_va[idx], au, len);
    U32(s, STRM_LEN) = (uint32_t)len;
    U64(s, STRM_PTS) = pts_us;
    void *req[2] = { NULL, s };
    if (H.decstrm(v->vdec, req) != 0) {
        pthread_mutex_lock(&v->mu);
        v->strm_busy[idx] = 0;
        pthread_mutex_unlock(&v->mu);
        atomic_fetch_add(&v->errors, 1);
        return -3;
    }
    return 0;
}

void fpvos_video_close(fpvos_video_out *v) {
    if (!v) return;
    atomic_store(&v->stop, 1);
    pthread_mutex_lock(&v->mu);
    pthread_cond_broadcast(&v->ret_cv);
    pthread_cond_broadcast(&v->strm_cv);
    pthread_cond_broadcast(&v->big_cv);
    struct timespec dl;
    clock_gettime(CLOCK_REALTIME, &dl);
    dl.tv_sec += 3; /* should the 2D engine or the panel hang: the radio must be given back all the same */
    while (v->helpers && pthread_cond_timedwait(&v->big_cv, &v->mu, &dl) == 0) { }
    const int hangs = v->helpers;
    pthread_mutex_unlock(&v->mu);
    if (hangs) fprintf(stderr, "video_out: the 2D engine or the panel does not answer\n");
    else if (v->enlarge.n)
        printf("video_out: %u pictures enlarged: %.2f ms on average, %.2f at worst\n", v->enlarge.n, (double)v->enlarge.us_sum / v->enlarge.n / 1e3, v->enlarge.us_worst / 1e3);

    if (v->ret_started) pthread_join(v->ret_thread, NULL);
    if (atomic_load(&v->out_of_order)) printf("video_out: %u display returns also took older pictures back\n", atomic_load(&v->out_of_order));
    if (v->disp) {
        if (v->over_plane >= 0) (void)H.release_plane(v->disp, v->over_plane);
        (void)H.release_plane(v->disp, v->plane);
        (void)H.display_close(v->disp_dev, &v->disp);
    }
    if (v->disp_dev) (void)H.device_close(v->disp_dev);
    gui_hide_end(v->hide_fd);
    strips_forget_first(v);
    /* Note: VC8000D close/stop is avoided in-process if active (same as pcdisplay);
     * process exit reclaims ION/vdec handles cleanly. Its threads therefore still call back into
     * `v` until then: once a decoder was opened, `v` and its locks must stay. */
    if (v->vdec || strip_decoders(v)) return;
    pthread_cond_destroy(&v->ret_cv);
    pthread_cond_destroy(&v->strm_cv);
    pthread_cond_destroy(&v->big_cv);
    pthread_mutex_destroy(&v->lease_mu);
    pthread_mutex_destroy(&v->mu);
    free(v->lead_run);
    free(v);
}

void fpvos_video_stats(const fpvos_video_out *v, uint32_t *decoded,
                       uint32_t *pushed, uint32_t *skipped, uint32_t *errors) {
    if (!v) return;
    if (decoded) *decoded = atomic_load(&v->decoded);
    if (pushed) *pushed = atomic_load(&v->pushed);
    uint32_t dropped;
    if (skipped) *skipped = atomic_load(&v->skipped) + atomic_load(&v->early); /* too few: a picture ready just before a refresh misses it as well */
    if (skipped && v->have_dropped && kernel_dropped(&dropped)) *skipped = dropped - atomic_load(&v->dropped) + atomic_load(&v->early);
    if (errors) *errors = atomic_load(&v->errors);
}

int fpvos_video_timing(fpvos_video_out *v, uint64_t *pts_us, uint32_t *decoder_us, uint32_t *panel_us) {
    if (!v) return 0;
    pthread_mutex_lock(&v->mu);
    const int have = v->timing_tail != v->timing_head;
    if (have) {
        const uint32_t k = v->timing_tail++ % N_TIMINGS;
        *pts_us = v->timing[k].pts;
        *decoder_us = v->timing[k].decoder_us;
        *panel_us = v->timing[k].panel_us;
    }
    pthread_mutex_unlock(&v->mu);
    return have;
}
