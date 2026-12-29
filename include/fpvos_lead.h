/*
 * fpvos_lead.h — Refresh Sync LEAD: the screen is left alone and the air unit holds its camera to the screen's refresh,
 * so a picture is ready just before a refresh instead of anywhere before it.
 *
 * The air unit (kestrel-air, `camlock=` in its info) takes a frame's length and one capture time, both on its own clock.
 * Both are worked out from what every picture already carries: its capture stamp, and when it was ready here after the
 * screen's last refresh. For a picture captured c after a point of the camera's grid and ready x after a refresh, x - c
 * is where it would have been ready had it been captured on the grid. That gives
 *  - the grid's place: the latest a picture may be ready for a refresh falls just after the pictures;
 *  - the grid's frame: the screen's refresh on the air unit's clock. The clocks differ by some tens of ppm, and x - c
 *    drifts by just that. Read once a second, followed slowly.
 *
 * This is kestrel-gnd's display/lead_lock.hpp, lock_target.hpp and lead_runner.hpp in C, with their figures
 * (github.com/gehee/kestrel-gnd, GPL-3.0). Pure logic with no I/O or clock, for the host test.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_LEAD_H
#define FPVOS_LEAD_H

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define FPVOS_LEAD_CUTOFF_US    1300.0  /* how long before a refresh a picture has to be ready */
#define FPVOS_LEAD_WINDOW_US    10e6    /* the pictures looked at for the grid's place */
#define FPVOS_LEAD_MIN          50u
#define FPVOS_LEAD_STAY_US      150.0   /* a better place by less than this is not worth a move */
#define FPVOS_LEAD_CREEP_US     0.5     /* the grid comes earlier at least this fast, a frame */
#define FPVOS_LEAD_DROPPED_US   100000.0 /* a picture too late is dropped: weighed as this much wait */
#define FPVOS_LEAD_TIGHT_US     30000.0 /* the same for LEAD TIGHT: shorter waits, a few pictures in a hundred late */
#define FPVOS_LEAD_RATE_S       40.0    /* the air clock's rate against ours: a reading a second, so many seconds */
#define FPVOS_LEAD_RATE_MIN     10u
#define FPVOS_LEAD_MAX_PPM      300.0
#define FPVOS_LEAD_DEAD_PPM     3.0
#define FPVOS_LEAD_SLEW_PPM     2.0
#define FPVOS_LEAD_SAY_US       20.0    /* said again when the air unit's copy would be this far out */
#define FPVOS_LEAD_GAP_US       250000.0 /* at most this often */
#define FPVOS_LEAD_KEEP_US      5000000.0 /* and at least this often: it lets go after 30 s without a word */
#define FPVOS_LEAD_LOCK_US      500.0   /* the camera counts as on the grid within this, */
#define FPVOS_LEAD_UNLOCK_US    2000.0  /* and off it past this */
#define FPVOS_LEAD_HEADROOM     300e-6  /* the screen this much slower than the fastest the camera goes */
#define FPVOS_LEAD_PI           3.14159265358979323846

#define FPVOS_LEAD_PICTURES     2048u   /* 10 s at more than 200 fps */
#define FPVOS_LEAD_READINGS     48u
#define FPVOS_LEAD_SLOPES       (FPVOS_LEAD_READINGS * (FPVOS_LEAD_READINGS - 1u) / 2u)

typedef struct { uint64_t t, cap; double x; } fpvos_lead_picture;

typedef struct {
    fpvos_lead_picture raw[FPVOS_LEAD_PICTURES];
    uint32_t first, n;                     /* a ring: the oldest, and how many */
    double   P;                            /* our refresh */
    int      k;                            /* refreshes a camera frame takes */
    int      have, held, chasing, since;
    double   T0, E0, T, E;                 /* the first grid (the rate's reference), and the grid now */
    double   follow_err, wait_us, late;
    double   drop_us;                      /* what a late picture weighs, 0: FPVOS_LEAD_DROPPED_US */
    uint32_t period_q8, anchor;            /* as last said, 0: nothing yet */
    uint64_t said_t;
    double   said_E, said_T;
    struct { double t, phi; } hist[FPVOS_LEAD_READINGS]; /* the rate's readings */
    uint32_t hist_first, hist_n;
    int      bin_n, have_m;
    double   bin_c, bin_s, last_m, phi;
    uint64_t bin_t;
    /* room to work in */
    double   u[FPVOS_LEAD_PICTURES], s[FPVOS_LEAD_PICTURES], w[FPVOS_LEAD_PICTURES], slopes[FPVOS_LEAD_SLOPES];
} fpvos_lead;

static inline double fpvos_lead_mod(double x, double P) {
    x = fmod(x, P);
    return x < 0 ? x + P : x;
}

static inline double fpvos_lead_wrap(double x, double P) { /* into [-P/2, P/2) */
    x = fmod(x, P);
    if (x >= P / 2) x -= P;
    if (x < -P / 2) x += P;
    return x;
}

/* The cost of the refresh at shift g against the pictures' phases u: each shows at the first refresh at least cutoff
 * after it is ready. Also the wait alone, and the share too late. */
static inline double fpvos_lead_cost(const double *u, uint32_t n, double P, double cutoff, double drop, double g, double *wait, double *late) {
    const double C = P - cutoff;
    double w = 0;
    uint32_t n_late = 0;
    for (uint32_t i = 0; i < n; i++) {
        const double x = fpvos_lead_mod(u[i] - g, P);
        if (x <= C + 0.01) w += P - x;
        else { w += 2 * P - x; n_late++; }
    }
    if (wait) *wait = n ? w / n : 0;
    if (late) *late = n ? (double)n_late / n : 0;
    return n ? (w + n_late * drop) / n : 0;
}

/* How many of the sorted s are below v; with `equal`, those equal to it too */
static inline uint32_t fpvos_lead_count(const double *s, uint32_t n, double v, int equal) {
    uint32_t lo = 0, hi = n;
    while (lo < hi) {
        const uint32_t mid = (lo + hi) / 2;
        if (s[mid] < v || (equal && s[mid] == v)) lo = mid + 1;
        else hi = mid;
    }
    return lo;
}

/* fpvos_lead_cost() from the sorted phases and their sum, in two searches instead of a pass over all */
static inline double fpvos_lead_sorted_cost(const double *s, uint32_t n, double sum, double P, double cutoff, double drop, double g) {
    if (!n) return 0;
    const uint32_t under = fpvos_lead_count(s, n, g, 0);
    const double xsum = sum - n * g + P * under;
    const double lo = g + P - cutoff + 0.01; /* too late: s in (lo, g + P) */
    uint32_t late;
    if (lo >= P) {
        const uint32_t round = fpvos_lead_count(s, n, lo - P, 1);
        late = under - (under < round ? under : round);
    } else {
        late = n - fpvos_lead_count(s, n, lo, 1) + under;
    }
    const double w = n * P - xsum + P * late;
    return (w + late * drop) / n;
}

static inline int fpvos_lead_order(const void *a, const void *b) {
    const double x = *(const double *)a, y = *(const double *)b;
    return x < y ? -1 : x > y;
}

/* Where the refresh should be, as a shift against the phases in l->u: the least cost has the latest moment just after
 * one of the pictures, so those are tried. Of the ones within stay of the best, the nearest to G, where it is now.
 * wait_us and late: the figures at G. */
static inline double fpvos_lead_target(fpvos_lead *l, uint32_t n, double P, double cutoff, double G, double stay) {
    const double drop = l->drop_us > 0 ? l->drop_us : FPVOS_LEAD_DROPPED_US;
    const double now = fpvos_lead_cost(l->u, n, P, cutoff, drop, G, &l->wait_us, &l->late);
    if (!n) return G;
    memcpy(l->s, l->u, n * sizeof l->s[0]);
    qsort(l->s, n, sizeof l->s[0], fpvos_lead_order);
    double sum = 0, best = 1e18;
    for (uint32_t i = 0; i < n; i++) sum += l->s[i];
    for (uint32_t i = 0; i < n; i++) {
        l->w[i] = fpvos_lead_sorted_cost(l->s, n, sum, P, cutoff, drop, fpvos_lead_mod(l->u[i] + cutoff, P));
        if (l->w[i] < best) best = l->w[i];
    }
    if (now <= best + stay) return G;
    double pick = G, dist = 1e18;
    for (uint32_t i = 0; i < n; i++) {
        if (l->w[i] > best + stay) continue;
        const double g = fpvos_lead_mod(l->u[i] + cutoff, P), d = fabs(fpvos_lead_wrap(g - G, P));
        if (d < dist) { dist = d; pick = g; }
    }
    return pick;
}

static inline void fpvos_lead_reset(fpvos_lead *l) {
    l->first = l->n = 0;
    l->have = l->held = l->chasing = l->since = 0;
    l->period_q8 = l->anchor = 0;
    l->said_t = 0;
    l->hist_first = l->hist_n = 0;
    l->bin_n = l->have_m = 0;
    l->bin_c = l->bin_s = 0;
    l->bin_t = 0;
    l->follow_err = l->wait_us = l->late = 0;
}

static inline const fpvos_lead_picture *fpvos_lead_at(const fpvos_lead *l, uint32_t i) {
    return &l->raw[(l->first + i) % FPVOS_LEAD_PICTURES];
}

/* x - c against the first grid, which never moves: a second's worth averaged round the circle, unwrapped from the one
 * before */
static inline void fpvos_lead_rate_note(fpvos_lead *l, uint64_t t_us, uint64_t cap, double x) {
    const double s = fpvos_lead_mod(x - fpvos_lead_mod((double)cap - l->E0, l->T0), l->P), a = 2 * FPVOS_LEAD_PI * s / l->P;
    if (!l->bin_n) l->bin_t = t_us;
    l->bin_c += cos(a);
    l->bin_s += sin(a);
    l->bin_n++;
    if (t_us - l->bin_t < 1000000u) return;
    if (l->bin_n >= 20) {
        const double m = fpvos_lead_mod(atan2(l->bin_s, l->bin_c) * l->P / (2 * FPVOS_LEAD_PI), l->P);
        if (l->have_m) {
            const double d = fpvos_lead_wrap(m - l->last_m, l->P);
            /* a jump (the way here changed) says nothing of the clocks: the readings start over */
            if (fabs(d) > l->P / 8) l->hist_n = 0;
            else l->phi += d;
        } else {
            l->phi = m;
            l->have_m = 1;
        }
        l->last_m = m;
        if (l->hist_n == FPVOS_LEAD_READINGS) l->hist_first = (l->hist_first + 1) % FPVOS_LEAD_READINGS, l->hist_n--;
        const uint32_t at = (l->hist_first + l->hist_n++) % FPVOS_LEAD_READINGS;
        l->hist[at].t = (double)t_us / 1e6;
        l->hist[at].phi = l->phi;
        while ((double)t_us / 1e6 - l->hist[l->hist_first].t > FPVOS_LEAD_RATE_S)
            l->hist_first = (l->hist_first + 1) % FPVOS_LEAD_READINGS, l->hist_n--;
    }
    l->bin_n = 0;
    l->bin_c = l->bin_s = 0;
}

/* Our refresh on the air unit's clock: the readings fall by (T - T0) a frame. The median of the slopes between every
 * two readings, which a step in them moves little. */
static inline int fpvos_lead_rate(fpvos_lead *l, double *T) {
    if (l->hist_n < FPVOS_LEAD_RATE_MIN) return 0;
    uint32_t n = 0;
    for (uint32_t i = 0; i < l->hist_n; i++)
        for (uint32_t j = i + 1; j < l->hist_n; j++) {
            const uint32_t a = (l->hist_first + i) % FPVOS_LEAD_READINGS, b = (l->hist_first + j) % FPVOS_LEAD_READINGS;
            const double dt = l->hist[b].t - l->hist[a].t;
            if (dt >= 3) l->slopes[n++] = (l->hist[b].phi - l->hist[a].phi) / dt;
        }
    if (n < FPVOS_LEAD_RATE_MIN) return 0;
    qsort(l->slopes, n, sizeof l->slopes[0], fpvos_lead_order);
    double b = l->slopes[n / 2] * 1e-6;
    const double lim = FPVOS_LEAD_MAX_PPM * 1e-6;
    b = b > lim ? lim : b < -lim ? -lim : b;
    *T = l->T0 * (1 - b);
    return 1;
}

/* A picture: ready at t_us (our clock), x_us after the refresh before it; captured at cap_us (the air unit's clock) */
static inline void fpvos_lead_add(fpvos_lead *l, uint64_t t_us, uint64_t cap_us, double x_us) {
    if (!cap_us) return;
    if (l->n) { /* its clock started over (the air unit restarted), or a gap: from the start */
        const uint64_t last = fpvos_lead_at(l, l->n - 1)->cap;
        if (cap_us <= last || cap_us - last > 1000000u) fpvos_lead_reset(l);
    }
    if (l->n == FPVOS_LEAD_PICTURES) l->first = (l->first + 1) % FPVOS_LEAD_PICTURES, l->n--;
    fpvos_lead_picture *p = &l->raw[(l->first + l->n++) % FPVOS_LEAD_PICTURES];
    p->t = t_us, p->cap = cap_us, p->x = x_us;
    l->since++;
    while (l->n && (double)t_us - (double)fpvos_lead_at(l, 0)->t > FPVOS_LEAD_WINDOW_US)
        l->first = (l->first + 1) % FPVOS_LEAD_PICTURES, l->n--;
    if (l->have) fpvos_lead_rate_note(l, t_us, cap_us, x_us);
}

/* Every few refreshes: our refresh (us), the refreshes a camera frame takes, and how much the camera can gain on the
 * grid a frame (what its fastest rate leaves). Returns 1 if period_q8 and anchor are to be said to the air unit. */
static inline int fpvos_lead_update(fpvos_lead *l, uint64_t now_us, double refresh_us, int k, double catchup_us) {
    const int since = l->since;
    l->since = 0;
    if (refresh_us <= 0 || k < 1) return 0;
    if (fabs(refresh_us - l->P) > 0.01 || k != l->k) {
        fpvos_lead_reset(l);
        l->P = refresh_us;
        l->k = k;
    }
    if (l->n < FPVOS_LEAD_MIN) return 0;
    const double cap_last = (double)fpvos_lead_at(l, l->n - 1)->cap;
    if (!l->have) {
        l->T0 = l->T = l->k * l->P;
        l->E0 = l->E = cap_last;
        l->have = 1;
    }
    double est; /* the frame: toward the air clock's own measure of our refresh */
    if (fpvos_lead_rate(l, &est)) {
        const double dead = FPVOS_LEAD_DEAD_PPM * 1e-6 * l->T0, slew = FPVOS_LEAD_SLEW_PPM * 1e-6 * l->T0;
        if (l->chasing || fabs(est - l->T) > dead) {
            double d = est - l->T;
            d = d > slew ? slew : d < -slew ? -slew : d;
            l->chasing = fabs(est - l->T) > slew;
            l->E += round((cap_last - l->E) / l->T) * l->T; /* the grid's point nearest now stays put */
            l->T += d;
        }
    }
    /* the grid's place: the refresh is where it is, so the grid moves the other way */
    for (uint32_t i = 0; i < l->n; i++) {
        const fpvos_lead_picture *p = fpvos_lead_at(l, i);
        l->u[i] = fpvos_lead_mod(p->x - fpvos_lead_mod((double)p->cap - l->E, l->T), l->P);
    }
    double g = fpvos_lead_wrap(fpvos_lead_target(l, l->n, l->P, FPVOS_LEAD_CUTOFF_US, 0.0, FPVOS_LEAD_STAY_US), l->P);
    /* Later, the camera falls back at once. Earlier, it can only catch up by what its fastest rate leaves: with the
     * camera on the grid, the grid moves no faster than half of that. */
    if (g > 0 && l->held) {
        const double half = 0.5 * catchup_us, most = (half > FPVOS_LEAD_CREEP_US ? half : FPVOS_LEAD_CREEP_US) * since;
        if (g > most) g = most;
    }
    if (g != 0) {
        l->E -= g;
        fpvos_lead_cost(l->u, l->n, l->P, FPVOS_LEAD_CUTOFF_US, FPVOS_LEAD_DROPPED_US, fpvos_lead_mod(g, l->P), &l->wait_us, &l->late);
    }
    /* where the camera is on it: the last half second's captures */
    uint32_t n = 0;
    const uint64_t t_last = fpvos_lead_at(l, l->n - 1)->t;
    for (uint32_t i = l->n; i-- > 0;) {
        const fpvos_lead_picture *p = fpvos_lead_at(l, i);
        if ((double)t_last - (double)p->t > 500000) break;
        l->s[n++] = fpvos_lead_wrap((double)p->cap - l->E, l->T);
    }
    qsort(l->s, n, sizeof l->s[0], fpvos_lead_order);
    l->follow_err = l->s[n / 2];
    if (fabs(l->follow_err) < FPVOS_LEAD_LOCK_US) l->held = 1;
    else if (fabs(l->follow_err) > FPVOS_LEAD_UNLOCK_US) l->held = 0;
    /* what to say: the grid's point nearest the last capture */
    const double Eq = l->E + round((cap_last - l->E) / l->T) * l->T;
    const uint32_t period_q8 = (uint32_t)llround(l->T * 256), anchor = (uint32_t)(uint64_t)llround(Eq);
    int say = !l->period_q8;
    if (!say) {
        const double ago = (double)(now_us - l->said_t);
        const double off = fabs(fpvos_lead_wrap(Eq - l->said_E, l->said_T));
        const double drift = fabs(l->T - l->said_T) / l->T * FPVOS_LEAD_KEEP_US;
        say = ago >= FPVOS_LEAD_KEEP_US || (ago >= FPVOS_LEAD_GAP_US && off + drift >= FPVOS_LEAD_SAY_US);
    }
    if (say) {
        l->period_q8 = period_q8;
        l->anchor = anchor;
        l->said_t = now_us;
        l->said_E = Eq;
        l->said_T = period_q8 / 256.0;
    }
    return say;
}

/* ---- at the screen's refreshes ---- */

typedef struct {
    int      tight;                        /* LEAD TIGHT is chosen */
    fpvos_lead lead;
    double     Pm, Pc;              /* the refresh and the camera's frame (us) as taken, 0: not yet known */
    uint64_t   vb_prev;
    unsigned   frames;
    int        running;
    uint32_t   period_q8, anchor;   /* the request: period_q8 0 lets the camera go */
    uint32_t   seq;                 /* counts the requests */
    const char *why;                /* why it does not run, NULL while it does */
} fpvos_lead_run;

typedef struct { uint64_t t_us, cap_us; } fpvos_lead_arrival;

static inline const char *fpvos_lead_unusable(double Pm, double Pc, double fastest_hz) {
    if (fastest_hz <= 0) return "off, or this air unit does not hold its camera to a screen";
    if (Pm <= 0 || Pc <= 0) return "waiting for the camera's frame rate";
    const double k = floor(Pc / Pm + 0.5);
    if (k < 1 || fabs(Pc - k * Pm) > 0.01 * Pc) return "the refresh is not a whole multiple of the camera's frame rate";
    if (1e6 / (k * Pm) > fastest_hz * (1 - FPVOS_LEAD_HEADROOM)) return "the screen is faster than the camera goes";
    return NULL;
}

/* At each refresh `vb`: the pictures ready since the last, the refresh and the camera's frame (us, 0: not known just
 * now), the fastest the camera goes (0: leave it alone). Returns 1 if the request is new. */
static inline int fpvos_lead_vblank(fpvos_lead_run *r, uint64_t vb, const fpvos_lead_arrival *in, unsigned n,
                                    double Pm, double Pc, double fastest_hz) {
    /* Held as taken: a measured rate reads a little differently each time, and the lock starts over at any change. A
     * dropout leaves the camera's rate unknown for a while: the one before stands. */
    if (Pm > 0 && (r->Pm <= 0 || fabs(Pm - r->Pm) > r->Pm * 5e-4)) r->Pm = Pm;
    if (Pc > 0) r->Pc = Pc;
    r->why = fpvos_lead_unusable(r->Pm, r->Pc, fastest_hz);
    if (r->why) {
        if (!r->running) return 0;
        r->running = 0;
        r->period_q8 = r->anchor = 0;
        r->seq++;
        return 1;
    }
    if (!r->running) {
        r->running = 1;
        fpvos_lead_reset(&r->lead);
        r->lead.P = 0;
        r->frames = 0;
        r->vb_prev = 0;
    }
    if (r->vb_prev)
        for (unsigned i = 0; i < n; i++)
            fpvos_lead_add(&r->lead, in[i].t_us, in[i].cap_us, fpvos_lead_mod((double)in[i].t_us - (double)r->vb_prev, r->Pm));
    r->vb_prev = vb;
    r->lead.drop_us = r->tight ? FPVOS_LEAD_TIGHT_US : 0;
    if (++r->frames < 10) return 0;
    r->frames = 0;
    double k = floor(r->Pc / r->Pm + 0.5);
    if (k < 1) k = 1;
    const double catchup = k * r->Pm - 1e6 / fastest_hz;
    if (!fpvos_lead_update(&r->lead, vb, r->Pm, (int)k, catchup)) return 0;
    r->period_q8 = r->lead.period_q8;
    r->anchor = r->lead.anchor;
    r->seq++;
    return 1;
}

#endif /* FPVOS_LEAD_H */
