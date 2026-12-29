/* SPDX-License-Identifier: GPL-2.0-or-later */
/* From the OpenOFDM mod (dji-goggles-3-dangy-ofdm, view/cpu_account.h), changed to run only while asked to. */
/* Where the goggles' CPU goes, every CA_EVERY seconds, from what the kernel keeps in /proc: each core's time (user,
 * kernel, interrupts, idle), each of our threads, the busiest threads of everything else (with their scheduling: a
 * real-time thread of DJI's or of the kernel, a threaded interrupt, holds up ours where a normal one cannot) and the
 * interrupts that come most, by core. On a thread of its own at normal priority: it never holds up the decoder. */
#ifndef FPVOS_CPU_ACCOUNT_H
#define FPVOS_CPU_ACCOUNT_H

#include <dirent.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define CA_EVERY  4
#define CA_CORES  8
#define CA_HASH   4096u                 /* threads in the whole system, as a power of two */
#define CA_PROCS  512
#define CA_IRQS   256
#define CA_TOP    6

typedef struct { int tid; unsigned long long t; } ca_slot_t;
typedef struct { char label[12], name[28]; unsigned long long n[CA_CORES]; } ca_irq_t;
typedef struct { int pid; char comm[16]; double pct; } ca_proc_t;
typedef struct { int tid, pid, cpu, policy, rtprio; char comm[16]; double pct; } ca_thr_t;

static struct {
    ca_slot_t tab[2][CA_HASH];
    int cur, icur;                      /* which of each pair is this time's */
    unsigned long long core[CA_CORES][8];
    ca_irq_t irq[2][CA_IRQS];
    int n_irq[2];
    ca_proc_t proc[CA_PROCS];
    int n_proc;
    pthread_t th;
    int wanted, running;
} g_ca;

static int ca_read(const char *path, char *buf, size_t n) {
    const int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return -1;
    size_t got = 0;
    for (;;) {
        const ssize_t r = read(fd, buf + got, n - 1 - got);
        if (r <= 0) break;
        got += (size_t)r;
        if (got >= n - 1) break;
    }
    close(fd);
    buf[got] = 0;
    return (int)got;
}

/* utime + stime, name, the core it was last on, its policy and real-time priority */
static int ca_stat(const char *path, char *comm, unsigned long long *ticks, int *cpu, int *policy, int *rtprio) {
    char b[640];
    if (ca_read(path, b, sizeof b) <= 0) return -1;
    char *l = strchr(b, '('), *r = strrchr(b, ')');
    if (!l || !r || r < l) return -1;
    size_t k = (size_t)(r - l - 1);
    if (k > 15) k = 15;
    memcpy(comm, l + 1, k);
    comm[k] = 0;
    unsigned long long ut = 0, st = 0;
    char *p = r + 2;
    for (int f = 3; *p && f <= 41; f++) {
        if (f == 14) ut = strtoull(p, NULL, 10);
        else if (f == 15) st = strtoull(p, NULL, 10);
        else if (f == 39) *cpu = atoi(p);
        else if (f == 40) *rtprio = atoi(p);
        else if (f == 41) *policy = atoi(p);
        while (*p && *p != ' ') p++;
        while (*p == ' ') p++;
    }
    *ticks = ut + st;
    return 0;
}

static unsigned long long ca_swap(int tid, unsigned long long t, int *had) {
    ca_slot_t *const now = g_ca.tab[g_ca.cur], *const was = g_ca.tab[g_ca.cur ^ 1];
    unsigned h = ((unsigned)tid * 2654435761u) & (CA_HASH - 1u);
    unsigned long long before = 0;
    *had = 0;
    for (unsigned i = 0; i < CA_HASH; i++) {
        const ca_slot_t *s = &was[(h + i) & (CA_HASH - 1u)];
        if (!s->tid) break;
        if (s->tid == tid) { before = s->t; *had = 1; break; }
    }
    for (unsigned i = 0; i < CA_HASH; i++) {
        ca_slot_t *s = &now[(h + i) & (CA_HASH - 1u)];
        if (!s->tid) { s->tid = tid; s->t = t; break; }
    }
    return before;
}

#define CA_ADD(line, at, ...) do { const int w_ = snprintf((line) + (at), sizeof (line) - (at), __VA_ARGS__); \
                                     if (w_ > 0 && (size_t)w_ < sizeof (line) - (at)) (at) += (size_t)w_; } while (0)

static void ca_cores(void) {
    char b[4096], line[600];
    size_t at = 0;
    if (ca_read("/proc/stat", b, sizeof b) <= 0) return;
    at = (size_t)snprintf(line, sizeof line, "join: cpu cores (busy: user kernel irq softirq):");
    for (char *p = b; *p; ) {
        char *e = strchr(p, '\n');
        if (e) *e = 0;
        int c;
        unsigned long long v[8] = { 0 };
        if (p[0] == 'c' && p[1] == 'p' && p[2] == 'u' && p[3] >= '0' && p[3] <= '9' &&
            sscanf(p, "cpu%d %llu %llu %llu %llu %llu %llu %llu %llu", &c, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5], &v[6], &v[7]) >= 8 &&
            c >= 0 && c < CA_CORES) {
            unsigned long long d[8], all = 0;
            for (int i = 0; i < 8; i++) { d[i] = v[i] - g_ca.core[c][i]; all += d[i]; g_ca.core[c][i] = v[i]; }
            if (all && all < (1ull << 40)) {
                const double k = 100.0 / (double)all;
                CA_ADD(line, at, " c%d %.0f%% (%.0f %.0f %.0f %.0f)", c, (double)(all - d[3] - d[4]) * k,
                       (double)(d[0] + d[1]) * k, (double)d[2] * k, (double)d[5] * k, (double)d[6] * k);
            }
        }
        if (!e) break;
        p = e + 1;
    }
    fprintf(stderr, "%s\n", line);
}

static void ca_irqs(double dt) {
    static char b[65536];
    const int ld = g_ca.icur, old = ld ^ 1;
    if (ca_read("/proc/interrupts", b, sizeof b) <= 0) return;
    char *p = strchr(b, '\n');                  /* the header: CPU0 CPU1 ... */
    int cores = 0;
    for (char *q = b; p && q < p; q++) if (q[0] == 'C' && q[1] == 'P' && q[2] == 'U') cores++;
    if (cores > CA_CORES) cores = CA_CORES;
    int n = 0;
    while (p && n < CA_IRQS) {
        p++;
        char *e = strchr(p, '\n');
        if (e) *e = 0;
        char *colon = strchr(p, ':');
        if (colon) {
            ca_irq_t *q = &g_ca.irq[ld][n];
            memset(q, 0, sizeof *q);
            char *s = p;
            while (*s == ' ') s++;
            size_t k = (size_t)(colon - s);
            if (k > sizeof q->label - 1) k = sizeof q->label - 1;
            memcpy(q->label, s, k);
            char *r = colon + 1;
            for (int c = 0; c < cores; c++) { char *end; q->n[c] = strtoull(r, &end, 10); if (end == r) break; r = end; }
            while (*r == ' ') r++;
            size_t len = strlen(r);
            const char *tail = len > sizeof q->name - 1 ? r + len - (sizeof q->name - 1) : r;
            snprintf(q->name, sizeof q->name, "%s", tail);
            for (char *z = q->name; *z; z++) if (*z == ' ') *z = '_';
            n++;
        }
        p = e;
    }
    g_ca.n_irq[ld] = n;
    g_ca.icur ^= 1;
    /* the busiest, against the same line of the last time */
    int top[4] = { -1, -1, -1, -1 };
    double rate[CA_IRQS];
    for (int i = 0; i < n; i++) {
        rate[i] = 0.0;
        const ca_irq_t *q = &g_ca.irq[ld][i], *w = NULL;
        for (int j = 0; j < g_ca.n_irq[old]; j++) if (!strcmp(g_ca.irq[old][j].label, q->label)) { w = &g_ca.irq[old][j]; break; }
        if (!w) continue;
        for (int c = 0; c < cores; c++) rate[i] += (double)(q->n[c] - w->n[c]);
        rate[i] /= dt;
        for (int t = 0; t < 4; t++) {
            if (top[t] < 0 || rate[i] > rate[top[t]]) { for (int u = 3; u > t; u--) top[u] = top[u - 1]; top[t] = i; break; }
        }
    }
    char line[600];
    size_t at = (size_t)snprintf(line, sizeof line, "join: cpu irqs per s:");
    for (int t = 0; t < 4 && top[t] >= 0 && rate[top[t]] >= 50.0; t++) {
        const ca_irq_t *q = &g_ca.irq[ld][top[t]], *w = NULL;
        for (int j = 0; j < g_ca.n_irq[old]; j++) if (!strcmp(g_ca.irq[old][j].label, q->label)) { w = &g_ca.irq[old][j]; break; }
        CA_ADD(line, at, " %s %s %.0f (", q->label, q->name, rate[top[t]]);
        for (int c = 0; w && c < cores; c++) CA_ADD(line, at, "%sc%d %.0f", c ? " " : "", c, (double)(q->n[c] - w->n[c]) / dt);
        CA_ADD(line, at, ")");
    }
    fprintf(stderr, "%s\n", line);
}

static void ca_threads(double dt, long hz) {
    const int self = (int)getpid();
    ca_thr_t ours[40], top[CA_TOP];
    int n_ours = 0, n_top = 0;
    g_ca.n_proc = 0;
    memset(g_ca.tab[g_ca.cur], 0, sizeof g_ca.tab[0]);
    DIR *d = opendir("/proc");
    if (!d) return;
    struct dirent *e;
    char path[96];
    while ((e = readdir(d)) != NULL) {
        if (e->d_name[0] < '1' || e->d_name[0] > '9') continue;
        const int pid = atoi(e->d_name);
        snprintf(path, sizeof path, "/proc/%d/task", pid);
        DIR *t = opendir(path);
        if (!t) continue;
        ca_proc_t *pr = g_ca.n_proc < CA_PROCS ? &g_ca.proc[g_ca.n_proc++] : NULL;
        if (pr) { pr->pid = pid; pr->comm[0] = 0; pr->pct = 0.0; }
        struct dirent *f;
        while ((f = readdir(t)) != NULL) {
            if (f->d_name[0] < '1' || f->d_name[0] > '9') continue;
            const int tid = atoi(f->d_name);
            ca_thr_t x = { tid, pid, -1, 0, 0, "", 0.0 };
            unsigned long long ticks;
            snprintf(path, sizeof path, "/proc/%d/task/%d/stat", pid, tid);
            if (ca_stat(path, x.comm, &ticks, &x.cpu, &x.policy, &x.rtprio) < 0) continue;
            int had;
            const unsigned long long was = ca_swap(tid, ticks, &had);
            if (pr && tid == pid) snprintf(pr->comm, sizeof pr->comm, "%s", x.comm);
            if (!had || ticks < was) continue;
            x.pct = (double)(ticks - was) * 100.0 / ((double)hz * dt);
            if (pr) pr->pct += x.pct;
            if (pid == self) {
                if (tid == self) snprintf(x.comm, sizeof x.comm, "main");
                if (n_ours < 40 && x.pct >= 0.5) ours[n_ours++] = x;
            } else if (x.pct >= 0.5 && (n_top < CA_TOP || x.pct > top[CA_TOP - 1].pct)) {
                int k = n_top < CA_TOP ? n_top++ : CA_TOP - 1;       /* in order, the most first */
                while (k > 0 && top[k - 1].pct < x.pct) { top[k] = top[k - 1]; k--; }
                top[k] = x;
            }
        }
        closedir(t);
    }
    closedir(d);
    g_ca.cur ^= 1;

    char line[900];
    size_t at = (size_t)snprintf(line, sizeof line, "join: cpu ours (%% of a core @last core):");
    double sum = 0.0;
    for (int i = 0; i < n_ours; i++) {
        sum += ours[i].pct;
        CA_ADD(line, at, " %s=%.0f%%@%d", ours[i].comm, ours[i].pct, ours[i].cpu);
    }
    CA_ADD(line, at, " all=%.0f%%", sum);
    fprintf(stderr, "%s\n", line);

    at = (size_t)snprintf(line, sizeof line, "join: cpu others' threads (pol 0 normal, 1 fifo, 2 rr: prio):");
    for (int i = 0; i < n_top; i++) {
        const char *pc = "?";
        for (int j = 0; j < g_ca.n_proc; j++) if (g_ca.proc[j].pid == top[i].pid) { pc = g_ca.proc[j].comm; break; }
        CA_ADD(line, at, " %s/%s=%.0f%%@%d pol%d:%d", pc, top[i].comm, top[i].pct, top[i].cpu, top[i].policy, top[i].rtprio);
    }
    fprintf(stderr, "%s\n", line);

    /* processes, all their threads together */
    at = (size_t)snprintf(line, sizeof line, "join: cpu others' processes:");
    double rest = 0.0;
    for (int k = 0; k < 5; k++) {
        int b = -1;
        for (int j = 0; j < g_ca.n_proc; j++)
            if (g_ca.proc[j].pid != self && g_ca.proc[j].pct >= 1.0 && (b < 0 || g_ca.proc[j].pct > g_ca.proc[b].pct)) b = j;
        if (b < 0) break;
        CA_ADD(line, at, " %s=%.0f%%", g_ca.proc[b].comm, g_ca.proc[b].pct);
        g_ca.proc[b].pct = -g_ca.proc[b].pct;
    }
    for (int j = 0; j < g_ca.n_proc; j++) if (g_ca.proc[j].pid != self && g_ca.proc[j].pct > 0.0) rest += g_ca.proc[j].pct;
    CA_ADD(line, at, " rest=%.0f%%", rest);
    fprintf(stderr, "%s\n", line);
}

static void *ca_run(void *arg) {
    (void)arg;
    const struct sched_param sp = { .sched_priority = 0 };
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &sp);
    pthread_setname_np(pthread_self(), "fpvos_cpu");
    const long hz = sysconf(_SC_CLK_TCK) > 0 ? sysconf(_SC_CLK_TCK) : 100;
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    ca_cores();                                 /* the first readings: only to have something to take away */
    ca_irqs(1.0);
    ca_threads(1.0, hz);
    for (;;) {
        sleep(CA_EVERY);
        if (!__atomic_load_n(&g_ca.wanted, __ATOMIC_ACQUIRE)) break;
        clock_gettime(CLOCK_MONOTONIC, &t1);
        const double dt = (double)(t1.tv_sec - t0.tv_sec) + (double)(t1.tv_nsec - t0.tv_nsec) * 1e-9;
        t0 = t1;
        if (dt <= 0.0) continue;
        ca_cores();
        ca_irqs(dt);
        ca_threads(dt, hz);
    }
    __atomic_store_n(&g_ca.running, 0, __ATOMIC_RELEASE);
    return NULL;
}

/* As often as liked, from one thread: starts the lines, or ends them within CA_EVERY seconds */
static inline void cpu_account_run(int wanted) {
    __atomic_store_n(&g_ca.wanted, wanted, __ATOMIC_RELEASE);
    if (!wanted || __atomic_load_n(&g_ca.running, __ATOMIC_ACQUIRE)) return;
    __atomic_store_n(&g_ca.running, 1, __ATOMIC_RELEASE);
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    pthread_attr_setinheritsched(&a, PTHREAD_EXPLICIT_SCHED);
    struct sched_param sp = { .sched_priority = 0 };
    pthread_attr_setschedpolicy(&a, SCHED_OTHER);
    pthread_attr_setschedparam(&a, &sp);
    pthread_attr_setstacksize(&a, 64 * 1024);
    if (pthread_create(&g_ca.th, &a, ca_run, NULL) != 0) {
        g_ca.running = 0;
        fprintf(stderr, "join: no cpu account\n");
    }
    pthread_attr_destroy(&a);
}

#endif /* FPVOS_CPU_ACCOUNT_H */
