/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The hardware video decoders, in a program of their own: include/video_dec.h. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "video_dec.h"

#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/resource.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "video_hal.h"

#define N_FDS     (VIDEO_DEC_FRAMES + VIDEO_DEC_STRMS)
#define READY_MS  3000
#define GONE_MS   3000
#define DEC_NICE  (-10)
#define DEC_FD    3 /* the child's end of the socket */

const char *const g_video_dec_names[VIDEO_DEC_MAX] = { "/dev/vdec0", "/dev/vdec1", "/dev/vdec2", "/dev/vdec3", "/dev/vdec4" };

static struct {
    int (*device_open)(const char *name, void *cfg, void **h);
    int (*device_start)(void *h, void *cfg);
    int (*decstrm)(void *vdec, void *req);
    int (*get_fd)(void *mem, int *fd);
    int (*import_fd)(void *ion, void **mem, int fd);
} L;

int video_dec_symbols(void *hal, void *vcodec) {
#define SYM(lib, f, name) do { void *p_ = dlsym((lib), (name)); memcpy(&L.f, &p_, sizeof p_); } while (0)
    SYM(hal, device_open, "duss_hal_device_open");
    SYM(hal, device_start, "duss_hal_device_start");
    SYM(vcodec, decstrm, "duss_hal_vdec_decstrm");
    SYM(hal, get_fd, "duss_hal_mem_get_fd");
    SYM(hal, import_fd, "duss_hal_mem_import_fd");
#undef SYM
    return L.device_open && L.device_start && L.decstrm ? 0 : -1;
}

int video_dec_here(void) {
    const char *e = getenv(VIDEO_DEC_ENV);
    if (!e || strcmp(e, "child") != 0) return 1;
    return !L.get_fd || !L.import_fd;
}

/* ---- messages ---- */

enum { M_OPEN = 1, M_SUBMIT, M_GIVE, M_QUIT, /* to the decoder */ M_READY, M_EMPTY, M_FRAME, M_ERROR /* from it */ };

typedef struct {
    uint8_t what, which;
    uint16_t idx;    /* M_READY: 1 it runs */
    uint32_t len;
    uint64_t pts;
    uint8_t said[FRM_SAID_SZ]; /* M_FRAME */
} msg_t;

typedef struct {
    uint8_t what, which, hevc, nframes, nstrm;
    int32_t w, h, stride;
} open_msg_t;

typedef union { uint8_t what; msg_t m; open_msg_t o; } any_msg_t;

#define SHORT_MSG offsetof(msg_t, said)

static int put(int s, const void *m, size_t n) {
    ssize_t r;
    while ((r = send(s, m, n, MSG_NOSIGNAL)) < 0 && errno == EINTR) { }
    return r == (ssize_t)n ? 0 : -1;
}

/* fds: room for N_FDS; *nfds: how many came. The message's length, 0 or less: the other side is gone. */
static ssize_t take(int s, any_msg_t *m, int *fds, int *nfds) {
    union { char b[CMSG_SPACE(N_FDS * sizeof(int))]; struct cmsghdr align; } ctl;
    struct iovec io = { m, sizeof *m };
    struct msghdr mh;
    memset(&mh, 0, sizeof mh);
    memset(m, 0, sizeof *m);
    mh.msg_iov = &io, mh.msg_iovlen = 1;
    if (fds) mh.msg_control = ctl.b, mh.msg_controllen = sizeof ctl.b;
    ssize_t r;
    while ((r = recvmsg(s, &mh, MSG_CMSG_CLOEXEC)) < 0 && errno == EINTR) { }
    if (!fds) return r;
    *nfds = 0;
    struct cmsghdr *c = r > 0 ? CMSG_FIRSTHDR(&mh) : NULL;
    if (c && c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) {
        *nfds = (int)((c->cmsg_len - CMSG_LEN(0)) / sizeof(int));
        memcpy(fds, CMSG_DATA(c), (size_t)*nfds * sizeof(int));
    }
    return r;
}

/* ---- the side that has the decoders ---- */

typedef struct {
    int which;
    void *vdec;
    void *frame[VIDEO_DEC_FRAMES], *strm[VIDEO_DEC_STRMS];
    int nframes, nstrm;
    vdec_pool_t pool;
    video_dec *owner; /* in-process. NULL: this is the decoder's program */
} dec_t;

struct video_dec {
    video_dec_calls calls;
    void *user;
    int here;
    dec_t dec[VIDEO_DEC_MAX]; /* in another program: only its descriptors are used */
    pid_t pid;
    int sock;
    pthread_t reader;
    pthread_mutex_t mu;
    pthread_cond_t cv;
    int ready[VIDEO_DEC_MAX]; /* under mu: 1 runs, -1 failed */
    atomic_int gone, stopping;
};

static int g_sock = -1; /* the decoder's program */

static int cb_empty(void *user, void *desc) {
    dec_t *d = user;
    for (int i = 0; i < d->nstrm; i++) {
        if (d->strm[i] != desc) continue;
        if (d->owner) d->owner->calls.empty(d->owner->user, d->which, i);
        else (void)put(g_sock, &(msg_t){ .what = M_EMPTY, .which = (uint8_t)d->which, .idx = (uint16_t)i }, SHORT_MSG);
        break;
    }
    return 0;
}

static int cb_start(void *user, void *desc) { (void)user; (void)desc; return 0; }

static int cb_full(void *user, void *desc) {
    dec_t *d = user;
    for (int i = 0; i < d->nframes; i++) {
        if (d->frame[i] != desc) continue;
        if (d->owner) {
            d->owner->calls.frame(d->owner->user, d->which, i);
        } else {
            msg_t m = { .what = M_FRAME, .which = (uint8_t)d->which, .idx = (uint16_t)i };
            memcpy(m.said, (uint8_t *)desc + FRM_SAID, FRM_SAID_SZ);
            (void)put(g_sock, &m, sizeof m);
        }
        break;
    }
    return 0;
}

static int cb_error(void *user, int code) {
    dec_t *d = user;
    (void)code;
    if (d->owner) d->owner->calls.error(d->owner->user, d->which);
    else (void)put(g_sock, &(msg_t){ .what = M_ERROR, .which = (uint8_t)d->which }, SHORT_MSG);
    return 0;
}

static int dec_give(dec_t *d, int idx) {
    void *f = d->frame[idx], *req[2] = { f, NULL };
    U32(f, FRM_VALID_A) = 0;
    U32(f, FRM_VALID_B) = 0;
    U64(f, FRM_PTS) = 0;
    return L.decstrm(d->vdec, req);
}

static int dec_submit(dec_t *d, int idx, uint32_t len, uint64_t pts) {
    void *s = d->strm[idx], *req[2] = { NULL, s };
    U32(s, STRM_LEN) = len;
    U64(s, STRM_PTS) = pts;
    return L.decstrm(d->vdec, req);
}

/* Its descriptors are set */
static int dec_up(dec_t *d, int hevc) {
    vdec_open_cfg_t oc;
    memset(&oc, 0, sizeof oc);
    oc.codec = hevc ? 1u : 0u;
    oc.one = 1u;
    oc.strm_empty_cb = (void *)(uintptr_t)cb_empty;
    oc.frame_start_cb = (void *)(uintptr_t)cb_start;
    oc.frame_full_cb = (void *)(uintptr_t)cb_full;
    oc.error_cb = (void *)(uintptr_t)cb_error;
    for (int i = 0; i < 4; i++) oc.user[i] = d;
    if (L.device_open(g_video_dec_names[d->which], &oc, &d->vdec) != 0 || !d->vdec) {
        fprintf(stderr, "decoder: %s open failed\n", g_video_dec_names[d->which]);
        d->vdec = NULL;
        return -1;
    }
    d->pool = (vdec_pool_t){ d->frame, d->strm, (uint32_t)d->nframes, (uint32_t)d->nstrm };
    vdec_start_cfg_t sc;
    memset(&sc, 0, sizeof sc);
    sc.pool = &d->pool;
    sc.stride_align = 256u;
    sc.no_reorder = 1u;
    if (L.device_start(d->vdec, &sc) != 0) {
        fprintf(stderr, "decoder: %s start failed\n", g_video_dec_names[d->which]);
        return -1;
    }
    for (int i = 0; i < d->nframes; i++)
        if (dec_give(d, i) != 0) return -1;
    return 0;
}

/* ---- the decoder's program ---- */

static void *g_ion;

static int child_hal(void) {
    void *hh = dlopen("libduml_hal.so", RTLD_NOW | RTLD_GLOBAL), *vc = dlopen("libduml_vcodec.so", RTLD_NOW | RTLD_GLOBAL);
    if (!hh || !vc || video_dec_symbols(hh, vc) != 0 || !L.import_fd) return -1;
    static hal_dev_t dev[VIDEO_DEC_MAX + 2];
    void *av = dlsym(vc, "duss_hal_attach_vdec"), *dv = dlsym(vc, "duss_hal_detach_vdec");
    void *ai = dlsym(hh, "duss_hal_attach_ion_mem"), *di = dlsym(hh, "duss_hal_detach_ion_mem");
    void *in = dlsym(hh, "duss_hal_initialize");
    int (*initialize)(hal_dev_t *);
    memcpy(&initialize, &in, sizeof in);
    if (!av || !dv || !ai || !di || !in) return -1;
    for (int i = 0; i < VIDEO_DEC_MAX; i++) dev[i] = (hal_dev_t){ g_video_dec_names[i], av, dv, NULL };
    dev[VIDEO_DEC_MAX] = (hal_dev_t){ "/dev/ion0", ai, di, NULL };
    uint32_t zero = 0;
    return initialize(dev) == 0 && L.device_open("/dev/ion0", &zero, &g_ion) == 0 && L.device_start(g_ion, &zero) == 0 ? 0 : -1;
}

static int child_open(dec_t *d, const open_msg_t *o, const int *fds, int nfds) {
    if (o->nframes > VIDEO_DEC_FRAMES || o->nstrm > VIDEO_DEC_STRMS || nfds != o->nframes + o->nstrm || d->nframes) return -1;
    d->which = o->which;
    for (int i = 0; i < nfds; i++) {
        void *mem = NULL;
        const int r = L.import_fd(g_ion, &mem, fds[i]);
        if (r != 0 || !mem) {
            fprintf(stderr, "decoder: buffer %d: not taken: %d\n", i, r);
            return -1;
        }
        const int strm = i >= o->nframes;
        void *desc = calloc(1, strm ? STRM_DESC_SZ : FRM_DESC_SZ);
        if (!desc) return -1;
        if (strm) {
            PTR(desc, STRM_MEM) = mem;
            U32(desc, STRM_W) = (uint32_t)o->w;
            U32(desc, STRM_H) = (uint32_t)o->h;
            d->strm[i - o->nframes] = desc;
        } else {
            PTR(desc, FRM_MEM) = mem;
            hal_frame_describe(desc, o->w, o->h, o->stride);
            d->frame[i] = desc;
        }
    }
    d->nframes = o->nframes, d->nstrm = o->nstrm;
    return dec_up(d, o->hevc);
}

int video_dec_main(int fd, int parent) {
    signal(SIGINT, SIG_DFL);
    signal(SIGTERM, SIG_DFL);
    (void)prctl(PR_SET_PDEATHSIG, SIGKILL);
    (void)prctl(PR_SET_NAME, "fpvos_decoder");
    if (getppid() != parent) return 1;
    (void)setpriority(PRIO_PROCESS, 0, DEC_NICE); /* the library's threads get it too */
    g_sock = fd;
    const int works = child_hal() == 0;
    if (!works) fprintf(stderr, "decoder: the codec library does not start\n");
    static dec_t dec[VIDEO_DEC_MAX];
    any_msg_t a;
    int fds[N_FDS], nfds;
    while (take(fd, &a, fds, &nfds) > 0 && a.what != M_QUIT) {
        if (a.what == M_OPEN) {
            const int ok = works && a.o.which < VIDEO_DEC_MAX && child_open(&dec[a.o.which], &a.o, fds, nfds) == 0;
            (void)put(fd, &(msg_t){ .what = M_READY, .which = a.o.which, .idx = (uint16_t)ok }, SHORT_MSG);
            continue;
        }
        if (a.m.which >= VIDEO_DEC_MAX) continue;
        dec_t *d = &dec[a.m.which];
        if (a.what == M_GIVE && a.m.idx < d->nframes) {
            if (dec_give(d, a.m.idx) != 0) (void)cb_error(d, 0);
        } else if (a.what == M_SUBMIT && a.m.idx < d->nstrm) {
            if (dec_submit(d, a.m.idx, a.m.len, a.m.pts) != 0) {
                (void)cb_error(d, 0);
                (void)cb_empty(d, d->strm[a.m.idx]);
            }
        }
    }
    fflush(NULL);
    _exit(0); /* the kernel takes the decoders back; closing them by the library does not work */
}

/* ---- the program with the screen ---- */

static void *reader(void *arg) {
    video_dec *d = arg;
    (void)setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), DEC_NICE);
    any_msg_t a;
    while (take(d->sock, &a, NULL, NULL) > 0) {
        if (atomic_load(&d->stopping)) continue; /* what still comes is of no use */
        const msg_t *m = &a.m;
        if (m->which >= VIDEO_DEC_MAX) continue;
        dec_t *k = &d->dec[m->which];
        switch (m->what) {
        case M_READY:
            pthread_mutex_lock(&d->mu);
            d->ready[m->which] = m->idx ? 1 : -1;
            pthread_cond_broadcast(&d->cv);
            pthread_mutex_unlock(&d->mu);
            break;
        case M_EMPTY:
            if (m->idx < k->nstrm) d->calls.empty(d->user, m->which, m->idx);
            break;
        case M_FRAME:
            if (m->idx >= k->nframes) break;
            memcpy((uint8_t *)k->frame[m->idx] + FRM_SAID, m->said, FRM_SAID_SZ);
            d->calls.frame(d->user, m->which, m->idx);
            break;
        case M_ERROR:
            d->calls.error(d->user, m->which);
            break;
        default:
            break;
        }
    }
    pthread_mutex_lock(&d->mu);
    atomic_store(&d->gone, 1);
    pthread_cond_broadcast(&d->cv);
    pthread_mutex_unlock(&d->mu);
    if (!atomic_load(&d->stopping)) d->calls.gone(d->user);
    return NULL;
}

/* Between vfork and execl: this process's memory is still in use, but the table of open files is the child's own. The radio's
 * and the display's must not stay open in there. */
static void only_files(int sock) {
    if (sock == DEC_FD) (void)fcntl(DEC_FD, F_SETFD, 0);
    else (void)dup2(sock, DEC_FD);
#ifdef __NR_close_range
    if (syscall(__NR_close_range, DEC_FD + 1, ~0u, 0) == 0) return;
#endif
    for (int i = DEC_FD + 1; i < 1024; i++) (void)close(i);
}

static pid_t spawn(int sock) {
    char fd[8], parent[16];
    snprintf(fd, sizeof fd, "%d", DEC_FD);
    snprintf(parent, sizeof parent, "%d", (int)getpid());
    fflush(stdout);
    const pid_t p = vfork(); /* no copy of the page tables: the radio's threads go on meanwhile */
    if (p == 0) {
        only_files(sock);
        execl("/proc/self/exe", "fpvos_view", "decoder", fd, parent, (char *)NULL);
        _exit(127);
    }
    return p;
}

static int reap(pid_t pid, int ms) {
    for (int t = 0;; t++) {
        const pid_t w = waitpid(pid, NULL, WNOHANG);
        if (w == pid || (w < 0 && errno == ECHILD)) return 0;
        if (t >= ms) return -1;
        usleep(1000);
    }
}

video_dec *video_dec_start(const video_dec_calls *calls, void *user) {
    video_dec *d = calloc(1, sizeof *d);
    if (!d) return NULL;
    d->calls = *calls;
    d->user = user;
    d->sock = -1;
    d->here = video_dec_here();
    for (int i = 0; i < VIDEO_DEC_MAX; i++) d->dec[i].which = i;
    pthread_mutex_init(&d->mu, NULL);
    pthread_cond_init(&d->cv, NULL);
    if (d->here) {
        for (int i = 0; i < VIDEO_DEC_MAX; i++) d->dec[i].owner = d;
        return d;
    }
    int sv[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, sv) != 0) goto fail;
    d->pid = spawn(sv[1]);
    close(sv[1]);
    d->sock = sv[0];
    if (d->pid < 0) goto fail_sock;
    if (pthread_create(&d->reader, NULL, reader, d) != 0) {
        (void)kill(d->pid, SIGKILL);
        (void)reap(d->pid, GONE_MS);
        goto fail_sock;
    }
    return d;
fail_sock:
    close(d->sock);
fail:
    fprintf(stderr, "decoder: its program does not start: %s\n", strerror(errno));
    pthread_cond_destroy(&d->cv);
    pthread_mutex_destroy(&d->mu);
    free(d);
    return NULL;
}

static int send_open(video_dec *d, const open_msg_t *o, const int *fds, int nfds) {
    union { char b[CMSG_SPACE(N_FDS * sizeof(int))]; struct cmsghdr align; } ctl;
    memset(&ctl, 0, sizeof ctl);
    struct iovec io = { (void *)(uintptr_t)o, sizeof *o };
    struct msghdr mh;
    memset(&mh, 0, sizeof mh);
    mh.msg_iov = &io, mh.msg_iovlen = 1;
    mh.msg_control = ctl.b, mh.msg_controllen = CMSG_SPACE((size_t)nfds * sizeof(int));
    struct cmsghdr *c = CMSG_FIRSTHDR(&mh);
    c->cmsg_level = SOL_SOCKET, c->cmsg_type = SCM_RIGHTS, c->cmsg_len = CMSG_LEN((size_t)nfds * sizeof(int));
    memcpy(CMSG_DATA(c), fds, (size_t)nfds * sizeof(int));
    ssize_t r;
    while ((r = sendmsg(d->sock, &mh, MSG_NOSIGNAL)) < 0 && errno == EINTR) { }
    return r == (ssize_t)sizeof *o ? 0 : -1;
}

int video_dec_open(video_dec *d, int which, int hevc, int w, int h, int stride, void **frames, int nframes, void **strms, int nstrm) {
    if (!d || which < 0 || which >= VIDEO_DEC_MAX || nframes > VIDEO_DEC_FRAMES || nstrm > VIDEO_DEC_STRMS) return -1;
    dec_t *k = &d->dec[which];
    if (k->nframes) return -1; /* a decoder opens once */
    int fds[N_FDS];
    for (int i = 0; !d->here && i < nframes + nstrm; i++) {
        void *mem = i < nframes ? PTR(frames[i], FRM_MEM) : PTR(strms[i - nframes], STRM_MEM);
        if (L.get_fd(mem, &fds[i]) != 0 || fds[i] < 0) {
            fprintf(stderr, "decoder: buffer %d cannot be shared\n", i);
            return -1;
        }
    }
    memcpy(k->frame, frames, (size_t)nframes * sizeof *frames);
    memcpy(k->strm, strms, (size_t)nstrm * sizeof *strms);
    k->nstrm = nstrm, k->nframes = nframes;
    if (d->here) return dec_up(k, hevc);

    const open_msg_t o = { .what = M_OPEN, .which = (uint8_t)which, .hevc = (uint8_t)(hevc != 0), .nframes = (uint8_t)nframes,
                           .nstrm = (uint8_t)nstrm, .w = w, .h = h, .stride = stride };
    if (send_open(d, &o, fds, nframes + nstrm) != 0) return -1;
    struct timespec dl;
    clock_gettime(CLOCK_REALTIME, &dl);
    dl.tv_sec += READY_MS / 1000;
    pthread_mutex_lock(&d->mu);
    while (!d->ready[which] && !atomic_load(&d->gone) && pthread_cond_timedwait(&d->cv, &d->mu, &dl) == 0) { }
    const int ok = d->ready[which] > 0;
    pthread_mutex_unlock(&d->mu);
    return ok ? 0 : -1;
}

int video_dec_submit(video_dec *d, int which, int idx, uint32_t len, uint64_t pts) {
    if (d->here) return dec_submit(&d->dec[which], idx, len, pts);
    return put(d->sock, &(msg_t){ .what = M_SUBMIT, .which = (uint8_t)which, .idx = (uint16_t)idx, .len = len, .pts = pts }, SHORT_MSG);
}

int video_dec_give(video_dec *d, int which, int idx) {
    if (d->here) return dec_give(&d->dec[which], idx);
    return put(d->sock, &(msg_t){ .what = M_GIVE, .which = (uint8_t)which, .idx = (uint16_t)idx }, SHORT_MSG);
}

int video_dec_is_gone(video_dec *d) { return atomic_load(&d->gone); }

int video_dec_stop(video_dec *d) {
    if (!d) return 0;
    atomic_store(&d->stopping, 1);
    if (d->here) return -1;
    (void)put(d->sock, &(msg_t){ .what = M_QUIT }, SHORT_MSG);
    if (reap(d->pid, 200) != 0) {
        (void)kill(d->pid, SIGKILL);
        if (reap(d->pid, GONE_MS) != 0) {
            fprintf(stderr, "decoder: its program does not end\n");
            return -1;
        }
    }
    (void)shutdown(d->sock, SHUT_RDWR); /* the reader's end, should another program have a copy of the socket */
    pthread_join(d->reader, NULL);
    close(d->sock);
    pthread_cond_destroy(&d->cv);
    pthread_mutex_destroy(&d->mu);
    free(d);
    return 0;
}
