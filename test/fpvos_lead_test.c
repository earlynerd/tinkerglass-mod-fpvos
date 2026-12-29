/*
 * fpvos_lead_test.c — the camera held to the screen's refresh, against a simulated link: a screen that refreshes on its own clock, an air unit on
 * another (some ppm off, its count anywhere), a camera that follows the grid it is told as kestrel-air's does (the low 32 bits, a few us a frame to
 * catch up by, 60 to fall back), and pictures that take a few jittery ms to get here. The cases and the air unit's side are kestrel-gnd's
 * tools/test/lead_lock_test.cpp, with a 100 Hz screen as in the Goggles 3 and a 60 Hz one added.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>

#include "fpvos_lead.h"

typedef struct {
    double P;                /* our refresh, our clock */
    int    k;                /* refreshes a camera frame */
    double ppm, air0;        /* the air clock runs this much fast, and counts this at our 0 */
    double cam_period, up;   /* the camera's own frame; the most a frame is made shorter than the grid's */
    double base_ms, jitter_ms, tail_ms; /* capture -> ready here */
    int    follows;          /* the air unit takes the lock */
    double step_at, step_ms; /* the way here gets longer at this time (s) */
    double reboot_at;        /* the air unit's clock starts over at this time (s) */
    double late, wait_ms, err_us, T_err_ppm; /* over the last third */
    int    says, says_late, held;
} sim;

static sim sim_new(void) {
    const sim s = { .P = 1e6 / 120.0, .k = 1, .ppm = 40, .air0 = 4294967296.0 - 3e6 /* the low 32 bits wrap 3 s in */,
                    .cam_period = 1e6 / 120.16, .up = 5, .base_ms = 14, .jitter_ms = 3.5, .tail_ms = 4, .follows = 1,
                    .step_at = -1, .reboot_at = -1 };
    return s;
}

static uint32_t seed;
static double uni(void) {
    seed = seed * 1664525u + 1013904223u;
    return (seed >> 8) / 16777216.0;
}

static double air_phase(uint64_t pts, uint64_t anchor, double T) {
    double ph = fmod((double)(int64_t)(pts - anchor), T);
    if (ph < 0) ph += T;
    if (ph >= T / 2) ph -= T;
    return ph;
}

static fpvos_lead L;

static void run(sim *s, double secs, uint32_t from) {
    seed = from;
    fpvos_lead_reset(&L);
    L.P = 0;
    const double rate = 1 + s->ppm * 1e-6, end = secs * 1e6, third = end * 2 / 3;
    double air_off = s->air0, cap_air = air_off + 123456.0, T_air = 0, wait = 0, err = 0;
    uint64_t anchor = 0;
    int locked = 0, rebooted = 0, n = 0, n_late = 0, n_seen = 0, n_err = 0;
    for (;;) {
        const double cap_ours = (cap_air - air_off) / rate;
        if (cap_ours >= end) break;
        if (s->reboot_at >= 0 && !rebooted && cap_ours >= s->reboot_at * 1e6) {
            rebooted = 1;
            air_off -= 2.5e9, cap_air -= 2.5e9;
            locked = 0; /* and it has forgotten the grid */
            continue;
        }
        double lat = s->base_ms + s->jitter_ms * uni();
        if (uni() < 0.03) lat += s->tail_ms * uni();
        if (s->step_at >= 0 && cap_ours >= s->step_at * 1e6) lat += s->step_ms;
        const double ready = cap_ours + lat * 1000, x = fpvos_lead_mod(ready, s->P);
        const uint64_t cap = (uint64_t)llround(cap_air);
        fpvos_lead_add(&L, (uint64_t)ready, cap, x);
        if (cap_ours >= third) {
            const int l = x > s->P - FPVOS_LEAD_CUTOFF_US;
            n_seen++, n_late += l;
            wait += l ? 2 * s->P - x : s->P - x;
            if (locked) err += fabs(air_phase(cap, anchor, T_air)), n_err++;
        }
        if (++n % 10 == 0 && fpvos_lead_update(&L, (uint64_t)ready, s->P, s->k, s->up)) {
            s->says++;
            if (cap_ours >= third) s->says_late++;
            if (s->follows) {
                T_air = L.period_q8 / 256.0;
                anchor = cap + (uint64_t)(int64_t)(int32_t)(L.anchor - (uint32_t)cap);
                locked = 1;
            }
        }
        double period = s->cam_period;
        if (locked) {
            double e = air_phase(cap, anchor, T_air);
            const double most = T_air * s->up / (s->up + 60);
            if (e > (most > T_air / 8 ? most : T_air / 8)) e -= T_air;
            double d = -0.04 * e;
            d = d < -s->up ? -s->up : d > 60 ? 60 : d;
            period = T_air + d;
        }
        cap_air += period;
    }
    s->late = n_seen ? (double)n_late / n_seen : 1;
    s->wait_ms = n_seen ? wait / n_seen / 1000 : 0;
    s->err_us = n_err ? err / n_err : 1e9;
    s->T_err_ppm = (L.T / (s->k * s->P * rate) - 1) * 1e6;
    s->held = L.held;
}

static void said(const char *what, const sim *s) {
    printf("%s: late %.1f%%, wait %.2f ms, camera %.0f us from the grid, frame %+.1f ppm, %d said (%d in the last third)\n",
           what, s->late * 100, s->wait_ms, s->err_us, s->T_err_ppm, s->says, s->says_late);
}

int main(void) {
    { /* the target: the latest moment just after the pictures. Ready 1.0-3.0 ms into an 8 ms refresh, due 1 ms before */
        for (int i = 0; i <= 100; i++) L.u[i] = 1000 + 20.0 * i;
        const double g = fpvos_lead_target(&L, 101, 8000, 1000, 0, 30);
        assert(fabs(fpvos_lead_wrap(g - 4000, 8000)) < 1);
        assert(L.late == 0 && fabs(L.wait_us - 6000) < 1);
        (void)fpvos_lead_target(&L, 101, 8000, 1000, g, 30);
        assert(L.late == 0 && fabs(L.wait_us - 2000) < 1);
        assert(fpvos_lead_target(&L, 101, 8000, 1000, g + 20, 30) == g + 20); /* near enough: it stays */
        assert(fpvos_lead_target(&L, 0, 8000, 1000, 77, 30) == 77);
        /* a few pictures far behind the rest: LEAD waits for them, LEAD TIGHT lets them be late */
        for (int i = 0; i <= 100; i++) L.u[i] = i < 99 ? 1000 + 20.0 * i : 3900;
        const double all = fpvos_lead_target(&L, 101, 8000, 1000, 0, 30);
        (void)fpvos_lead_target(&L, 101, 8000, 1000, all, 30);
        const double wait = L.wait_us;
        assert(L.late == 0);
        L.drop_us = FPVOS_LEAD_TIGHT_US;
        const double tight = fpvos_lead_target(&L, 101, 8000, 1000, all, 30);
        (void)fpvos_lead_target(&L, 101, 8000, 1000, tight, 30);
        assert(L.late > 0.01 && L.late < 0.03 && L.wait_us < wait - 700);
        L.drop_us = 0;
    }
    { /* the sorted cost is the plain one, wherever g is */
        static double s[400];
        double worst = 0;
        seed = 11;
        for (int t = 0; t < 200; t++) {
            const double P = t % 2 ? 8320 : 16666.7, cut = 300 + 3000 * uni(), c0 = P * uni(), spread = P * uni();
            const uint32_t n = 1 + (uint32_t)(399 * uni());
            double sum = 0;
            for (uint32_t i = 0; i < n; i++) {
                const double a = uni(), b = uni();
                L.u[i] = s[i] = fpvos_lead_mod(c0 + spread * a * b, P);
                sum += s[i];
            }
            qsort(s, n, sizeof s[0], fpvos_lead_order);
            for (int j = 0; j < 40; j++) {
                const double g = j < 20 ? P * uni() : fpvos_lead_mod(L.u[(uint32_t)j % n] + cut, P);
                const double d = fabs(fpvos_lead_sorted_cost(s, n, sum, P, cut, FPVOS_LEAD_DROPPED_US, g) - fpvos_lead_cost(L.u, n, P, cut, FPVOS_LEAD_DROPPED_US, g, NULL, NULL));
                if (d > worst) worst = d;
            }
        }
        assert(worst < 1e-3);
    }
    { /* from a free-running 120.16 fps against 120 Hz, an air clock 40 ppm fast whose count wraps on the way */
        sim s = sim_new();
        run(&s, 90, 1);
        said("120 Hz", &s);
        assert(s.held && s.late < 0.03 && s.wait_ms < 4.2 && s.err_us < 150 && fabs(s.T_err_ppm) < 15 && s.says_late <= 60);
    }
    { /* a P1 at 60.214 fps on a 60 Hz screen */
        sim s = sim_new();
        s.P = 1e6 / 60.0, s.cam_period = 1e6 / 60.214, s.up = 1e6 / 60.0 - 1e6 / 60.214;
        run(&s, 90, 2);
        said("P1 on 60 Hz", &s);
        assert(s.held && s.late < 0.03 && s.wait_ms < 4.2 && s.err_us < 150 && fabs(s.T_err_ppm) < 15);
        sim free_running = s;
        free_running.follows = 0, free_running.says = free_running.says_late = 0;
        run(&free_running, 90, 2);
        said("P1 on 60 Hz, left alone", &free_running);
        assert(!free_running.held && free_running.late > 0.04 && free_running.wait_ms > s.wait_ms + 3);
    }
    { /* left alone, the same pictures sweep the refresh: a good share too late */
        sim s = sim_new();
        s.follows = 0;
        run(&s, 60, 1);
        assert(s.late > 0.08 && !s.held);
    }
    static const double other_ppm[] = { -120.0, 0.0, 90.0 };
    for (int i = 0; i < 3; i++) { /* other clocks, a slower screen, the least room to catch up */
        sim s = sim_new();
        s.ppm = other_ppm[i], s.P = 1e6 / 119.88, s.up = 2.5;
        run(&s, 90, 7);
        said("119.88 Hz", &s);
        assert(s.held && s.late < 0.03 && fabs(s.T_err_ppm) < 15);
    }
    { /* a 60 fps camera on a 120 Hz screen */
        sim s = sim_new();
        s.k = 2, s.cam_period = 1e6 / 60.03;
        run(&s, 90, 3);
        said("60 fps on 120 Hz", &s);
        assert(s.held && s.late < 0.03 && fabs(s.T_err_ppm) < 20);
    }
    static const double hundred[] = { 99.95, 100.0, 100.04 };
    for (int i = 0; i < 3; i++) { /* a 50 fps camera on a 100 Hz screen */
        sim s = sim_new();
        s.P = 1e6 / hundred[i], s.k = 2, s.cam_period = 1e6 / 50.1;
        run(&s, 90, 4);
        assert(s.held && s.late < 0.03 && fabs(s.T_err_ppm) < 20);
        s = sim_new();                                      /* and a 100 fps one, a refresh a picture */
        s.P = 1e6 / hundred[i], s.cam_period = 1e6 / 100.2;
        run(&s, 90, 6);
        said("100 fps on 100 Hz", &s);
        assert(s.held && s.late < 0.03 && fabs(s.T_err_ppm) < 20);
    }
    { /* the way here gets 2.5 ms longer: the grid moves with it */
        sim s = sim_new();
        s.step_at = 30, s.step_ms = 2.5;
        run(&s, 90, 5);
        said("a longer way", &s);
        assert(s.held && s.late < 0.03 && s.wait_ms < 4.2);
    }
    { /* the air unit starts again */
        sim s = sim_new();
        s.reboot_at = 30;
        run(&s, 90, 9);
        said("a restart", &s);
        assert(s.held && s.late < 0.03);
    }
    { /* nothing to say before there are pictures, or of a screen with no refresh */
        fpvos_lead_reset(&L);
        L.P = 0;
        assert(!fpvos_lead_update(&L, 1000, 8333, 1, 5) && !fpvos_lead_update(&L, 1000, 0, 1, 5));
        assert(!L.period_q8 && !L.held && !L.have);
        fpvos_lead_add(&L, 1, 0, 5); /* no capture stamp */
        assert(L.n == 0);
    }
    { /* at the refreshes: when it runs, what it says, and that it lets the camera go */
        assert(!fpvos_lead_unusable(1e6 / 60.0, 1e6 / 60.214, 60.214));
        assert(fpvos_lead_unusable(1e6 / 60.0, 1e6 / 60.0, 0));            /* it does not hold its camera */
        assert(fpvos_lead_unusable(1e6 / 60.0, 1e6 / 90.0, 90.2));         /* 90 fps does not fit 60 Hz */
        assert(fpvos_lead_unusable(1e6 / 60.0, 1e6 / 60.0, 60.01));        /* no room to catch up by */
        assert(fpvos_lead_unusable(0, 1e6 / 60.0, 60.214));
        static fpvos_lead_run r;
        const double P = 1e6 / 60.0;
        uint64_t cap = 5000000u;
        int i = 0;
        for (; i < 200; i++) {
            const uint64_t vb = (uint64_t)(1000000.0 + i * P);
            const fpvos_lead_arrival a = { vb - 3000u, cap += 16667u };
            if (fpvos_lead_vblank(&r, vb, &a, 1u, P, P, 60.214)) break;
        }
        assert(i < 200 && r.seq == 1u && r.period_q8 > 16600u * 256u && r.period_q8 < 16730u * 256u && !r.why);
        const uint32_t period = r.period_q8;
        /* a dropout: the camera's rate unknown, the lock stands */
        assert(!fpvos_lead_vblank(&r, 9000000u, NULL, 0, P, 0, 60.214) && r.running && r.period_q8 == period);
        assert(fpvos_lead_vblank(&r, 9100000u, NULL, 0, P, 0, 0) && r.seq == 2u && !r.period_q8 && !r.running);
        assert(!fpvos_lead_vblank(&r, 9200000u, NULL, 0, P, 0, 0) && r.seq == 2u); /* let go once */
    }
    printf("fpvos_lead_test: ok\n");
    return 0;
}
