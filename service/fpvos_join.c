/*
 * fpvos_join.c — fpvos_view join: link to an air unit, one reply per TDD cycle over Sparrow2 TX.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _DEFAULT_SOURCE
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_tx_sched.h"
#include "ar8030_tx.h"
#include "fpvos_link.h"
#include "fpvos_reply_loop.h"
#include "fpvos_rate.h"
#include "fpvos_reply.h"
#include "fpvos_osd_link.h"
#include "fpvos_rx.h"
#include "fpvos_rx_gain.h"
#include "fpvos_rxdfe.h"
#include "fpvos_session.h"
#include "fpvos_view_internal.h"
#include "open8030_dev.h"
#include "open8030_mac.h"
#include "s2_loader.h"
#include "tg_fpvos_contract.h"
#include "video_out.h"

/* ===================================================================================== *
 * join — continuous uplink: one reply per TDD cycle, fired
 * autonomously by the L1C scheduler (include/fpvos_tx_sched.h); the host only refills the
 * two TX slots over CMD_STREAM_DUPLEX while FIQ1 RX streams into fpvos_rx -> video_out.
 * ===================================================================================== */

#define JOIN_TICKS_PER_US   122.88
#define JOIN_CARRIER_HZ     (-493312.5) /* as the receiver recorded with our air unit */
#define JOIN_WRAP           ((int64_t)AR8030_BB28_PERIOD_TICKS)
#define JOIN_ORDERS         4u
#define JOIN_RXQ_SLOTS      256u /* while locking: holds a whole lock block */
#define JOIN_RXQ_LIVE       64u  /* while replying: bounds the decoder's lag, rides out short load peaks */
#define JOIN_RXQ_RESUME     8u   /* ... after an overflow, refill from here: long unbroken runs, whole bursts */
#define JOIN_AUQ            6u   /* pictures waiting for the hardware decoder (0.1 s) */
#define JOIN_RX_WORKERS     3    /* one core is not enough: MCS 6 takes about 2.2 ms per 1 ms slot */
#define JOIN_RX_NICE        (-15) /* before the stock services, after the USB thread (-10) */
#define JOIN_KEY_EVERY_US   500000u  /* ... at most this often. A keyframe takes only ~2 KB */
#define JOIN_KEY_WAIT_US    1500000u /* pictures held back for one at most this long */
#define JOIN_KEY_MIN_BYTES  1000u    /* video in that time that says the rate is one we can decode */
#define JOIN_LOST_US        5000000u /* live TX stops after this long without an on-rhythm burst */
#define JOIN_LOCK_FRAMES    200u
#define JOIN_SEEK_FRAMES    100u    /* the modem needs some 20 */
#define JOIN_SEEK_TRIES     10
#define JOIN_SEEK_AGAIN     3
#define JOIN_LOCK_TRIES     25      /* 5 s */
#define JOIN_LOCK_TRIES_SESSION 150 /* 30 s, then the radio is loaded anew: some starts hear nothing */
#define JOIN_LEVEL_US       5000000u /* the status is on flash: new signal bars at most this often */
#define JOIN_EPOCH_FRAMES   S2_DUPLEX_MAX_FRAMES
#define JOIN_ANCHOR_LEAD_US 30000.0
#define JOIN_SAY_US         10000u  /* an order that is not taken by then is sent again */
#define JOIN_LOGIN_US       2000000u /* a login that takes longer: all orders anew */
#define JOIN_HB_US          40000u

/* What the modem is told next: stop, the bursts, what a number's bits do, the message, go; then only news */
enum { SAY_STOP, SAY_BURST, SAY_BIT, SAY_ALWAYS, SAY_GO, SAY_NEWS, SAY_ALWAYS_GOES_ON };

typedef struct {
    /* RX decode */
    fpvos_rx        *rx;
    fpvos_rx        *rx_bind;       /* lock phase only: 2.5 MHz bind-mode probe on the same slots */
    fpvos_video_out *vout;
    fpvos_osd_link   osd;
    /* Pictures go to the hardware decoder from their own thread: it blocks for as long as the decoder is
     * busy, about 50 ms for each damaged picture. A dropped picture damages those after it, so one drop can
     * go on for many seconds: when the queue is full it is emptied, and pictures go on with a new keyframe. */
    struct { uint8_t *data; size_t len, cap; uint64_t pts; } auq[JOIN_AUQ];
    uint32_t         auq_head, auq_tail, au_drops, au_errs;
    int              au_done;
    uint64_t         au_wait_key;   /* waiting for that keyframe since (0: not waiting) */
    int              gain_req;   /* under a_mu: send gain_down */
    fpvos_rx_order   orders[JOIN_ORDERS], order_out; /* under a_mu: what the DSP is to be told */
    unsigned         order_head, order_tail;
    int              use_bins;
    uint32_t         gain_ant, gain_down, gain_ctl, gain_tlm[4], comb_tlm, comb_tlm2, comb_excl;
    int              comb_ants;  /* 1, 2 (--both, default), or 4 (--quad / --four / --ants=4) */
    uint8_t          fem_lna_bypass; /* bench opt-in: Bank 2 pins 18/20 (subset of 0x14) */
    int              amt_trim_en;    /* --amt-trim / FPVOS_AMT_TRIM=1 */
    fpvos_amt_b4_trims amt_trims;
    pthread_mutex_t  au_mu;
    pthread_cond_t   au_cv;
    pthread_mutex_t  rx_mu;         /* guards rx (push_slot vs rhythm/stat reads) */
    uint8_t         *rxq;
    uint32_t         rxq_head, rxq_tail, rxq_ovf;
    pthread_mutex_t  q_mu;
    pthread_cond_t   q_cv;
    int              rx_done;
    uint64_t         last_video_us; /* __atomic */
    uint32_t         video_aus, beacons, mac_pkts;
    volatile uint32_t ap_peer;       /* first allowed peer id in the last idle beacon (0 = none seen) */

    /* what to say and how; the modem makes the replies */
    fpvos_link       link;               /* s_mu */
    int              refused;            /* said that the air unit serves another ground */
    char             pair_path[512];
    double           carrier_hz;         /* the uplink's centre from the radio's */
    float            tx_rms;
    uint32_t         key_runs;           /* keyframe requests made */
    fpvos_rate       rate;               /* automatic, or --mcs=; stepped by the control thread, max and on never change */
    pthread_mutex_t  s_mu;

    /* duplex refill state (USB thread only, except anchor_req) */
    s2_sched_tlm     tlm;
    int              tlm_valid;
    int              seek;            /* the modem finds the bursts */
    uint32_t         track;           /* S2_FIQ_TRACK_*: bursts the bridge has followed, and whether it times the replies */
    uint32_t         next_seq;
    uint32_t         slot_addr[2];
    int              slot_for;      /* the air unit whose burst is in the slots, -1: none */
    uint8_t         *burst;         /* FPVOS_SLOT_MSG_AT bytes: the samples and the carrier's turns */
    /* orders to the modem's reply loop, one at a time; what comes next: SAY_* */
    uint32_t         say_step, say_at, say_no, say_done, say_again, say_kind, say_count;
    uint32_t         say_msg[FPVOS_LOOP_WORDS + 1u], say_one[FPVOS_LOOP_WORDS]; /* one: what an odd number turns over */
    uint64_t         say_us, say_t0;
    int              say_login, say_mcs; /* what the modem goes on saying */
    int              fall_want, say_fall; /* the rate it is to leave by itself (fpvos_rate_watch()), the one it watches; s_mu */
    uint32_t         fall_limit;    /* what FPVOS_FALL_AT=N (bench) says; 0: the rate's own */
    uint8_t          falls;         /* times it did, as it reports them; __atomic */
    uint8_t          packet;        /* the next reply's number, as the modem reports it */
    uint64_t         last_pkt_us;
    pthread_mutex_t  a_mu;
    int              anchor_req;
    uint32_t         anchor_tx, anchor_frac;

    double           ul_us;         /* DL burst onset -> on-air reply burst start */
    int64_t          rxq_ns[JOIN_RXQ_SLOTS]; /* arrival time of each queued slot */
    int              rxq_live, rxq_skip;
    double           ul_meas_us;    /* ... as scheduled at the last rhythm check (0: not checked yet) */
    int              live_tx;       /* RF on: stop when the air unit is no longer decoded */
    const char      *dump_path;     /* FPVOS_JOIN_DUMP: raw FIQ slots of undecodable bursts */
    FILE            *dump_f;
    uint32_t         dump_left, dump_cnt;
    const char      *ring_path;     /* FPVOS_JOIN_RING: keep the last ring_n raw FIQ slots in RAM */
    uint8_t         *iqring;
    uint32_t         ring_n, ring_head, ring_on;
    int              ring_bad;      /* FPVOS_JOIN_RING_BAD=N: record only once N % of a second's blocks fail */
    int              ring_waits, ring_runs; /* for that; since they did (the first ring_n slots are kept) */
    int              probe_mcs;     /* FPVOS_JOIN_PROBE=MCS (bench): ask for a rate we cannot read, record samples, go back */
    int              probe;         /* PROBE_* */
    uint64_t         probe_t0, probe_ask, probe_all, probe_bad; /* start, last request; blocks at the highest rate so far, failed */
    uint64_t         heard_n;       /* on-rhythm burst count at the last change, and when that was */
    uint64_t         heard_us;
    int              free_run;      /* DRYRUN only: no air unit, synthetic nominal-cycle anchor */
    uint32_t         secs;          /* --seconds: stop the run (via g_stop) after this long */
    int              session;       /* --session: run by fpvos_session.c, which wants to know why it ended */
    int              end;           /* FPVOS_END_* */
    uint8_t          channel;
    int              level;         /* signal bars in the status, and since when */
    uint64_t         level_us;
} join_ctx;

static uint64_t join_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)(ts.tv_nsec / 1000);
}

/* ---- optional stream profiling (FPVOS_JOIN_PROF=1) ---- */
static int      g_jp_on;
static uint64_t g_jp_last_frame;
static uint32_t g_jp_ap[8];
static uint32_t g_jp_last_seq, g_jp_frames, g_jp_skipped;
static uint32_t g_jp_gap_hist[8]; /* host gaps between FIQ callbacks: <1.5,<3,<5,<10,<20,<50,<100,>=100 ms */

static void jp_frame(const uint8_t *slot) {
    if (!g_jp_on) return;
    uint32_t seq;
    memcpy(&seq, slot, 4);
    if (g_jp_frames && (int32_t)(seq - g_jp_last_seq) > 1) g_jp_skipped += seq - g_jp_last_seq - 1u;
    g_jp_last_seq = seq;
    g_jp_frames++;
    memcpy(g_jp_ap, slot + S2_FIQ_DXPROF_OFF, sizeof g_jp_ap);
}

static void jp_gap(void) {
    if (!g_jp_on) return;
    uint64_t now = join_now_us();
    if (g_jp_last_frame) {
        uint64_t g = now - g_jp_last_frame;
        int b = g < 1500 ? 0 : g < 3000 ? 1 : g < 5000 ? 2 : g < 10000 ? 3 : g < 20000 ? 4 : g < 50000 ? 5 : g < 100000 ? 6 : 7;
        g_jp_gap_hist[b]++;
    }
    g_jp_last_frame = now;
}

static void jp_report(void) {
    if (!g_jp_on) return;
    printf("prof frames=%u skipped(L1C seq gaps)=%u | AP: empty-hdr %u/%ums max%u empty-pay %u/%ums max%u idle %ums frames %u\n",
           g_jp_frames, g_jp_skipped, g_jp_ap[0], g_jp_ap[1], g_jp_ap[2], g_jp_ap[3], g_jp_ap[4], g_jp_ap[5], g_jp_ap[6], g_jp_ap[7]);
    printf("prof fiq cb gaps <1.5/<3/<5/<10/<20/<50/<100/>=100ms: %u %u %u %u %u %u %u %u\n",
           g_jp_gap_hist[0], g_jp_gap_hist[1], g_jp_gap_hist[2], g_jp_gap_hist[3], g_jp_gap_hist[4], g_jp_gap_hist[5],
           g_jp_gap_hist[6], g_jp_gap_hist[7]);
}

static void join_on_osd(const ar8030_osd_screen *s, void *ctx) { fpvos_osd_link_screen(&((join_ctx *)ctx)->osd, s); }

/* ---- RX: USB thread enqueues FIQ1 slots, decode thread feeds fpvos_rx ---- */
static void join_on_au(const uint8_t *annexb, size_t len, int is_keyframe, void *ctx) {
    join_ctx *c = (join_ctx *)ctx;
    uint64_t now = join_now_us();
    __atomic_fetch_add(&c->video_aus, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&c->last_video_us, now, __ATOMIC_RELAXED);
    if (!c->vout) return;
    pthread_mutex_lock(&c->au_mu);
    if (c->auq_head - c->auq_tail >= JOIN_AUQ) {
        c->au_drops += c->auq_head - c->auq_tail - 1u;
        c->auq_head = c->auq_tail + 1u; /* the decoder has that one */
        c->au_wait_key = now;
    }
    if (is_keyframe || now - c->au_wait_key > JOIN_KEY_WAIT_US) c->au_wait_key = 0u;
    if (c->au_wait_key || c->auq_head - c->auq_tail >= JOIN_AUQ) {
        c->au_drops++;
    } else {
        uint32_t i = c->auq_head % JOIN_AUQ;
        if (len > c->auq[i].cap) {
            uint8_t *p = realloc(c->auq[i].data, len);
            if (p) {
                c->auq[i].data = p;
                c->auq[i].cap = len;
            }
        }
        if (len <= c->auq[i].cap) {
            memcpy(c->auq[i].data, annexb, len);
            c->auq[i].len = len;
            c->auq[i].pts = now;
            c->auq_head++;
            pthread_cond_signal(&c->au_cv);
        }
    }
    pthread_mutex_unlock(&c->au_mu);
}

static void *join_au_worker(void *arg) {
    join_ctx *c = (join_ctx *)arg;
    pthread_mutex_lock(&c->au_mu);
    for (;;) {
        while (c->auq_head == c->auq_tail && !c->au_done) pthread_cond_wait(&c->au_cv, &c->au_mu);
        if (c->au_done) break;
        uint32_t i = c->auq_tail % JOIN_AUQ; /* stays ours until auq_tail moves */
        pthread_mutex_unlock(&c->au_mu);
        int r = fpvos_video_submit_au(c->vout, c->auq[i].data, c->auq[i].len, c->auq[i].pts);
        pthread_mutex_lock(&c->au_mu);
        if (r != 0) c->au_errs++;
        c->auq_tail++;
    }
    pthread_mutex_unlock(&c->au_mu);
    return NULL;
}

static void join_on_beacon(int half, const uint8_t *payload, size_t len, void *ctx) {
    (void)half;
    join_ctx *c = (join_ctx *)ctx;
    open8030_ap_ext ext;
    if (!open8030_is_beacon_tail(payload, len)) return; /* also called for base-rate video/MAC blocks */
    c->beacons++;
    if (open8030_parse_ap_ext(payload + 16, len - 16u, 0u, &ext) == 0 && ext.allowed_count) {
        const uint8_t *q = ext.allowed_peers[0]; /* ground station the air unit is paired to */
        c->ap_peer = ((uint32_t)q[0] << 24) | ((uint32_t)q[1] << 16) | ((uint32_t)q[2] << 8) | q[3];
    }
}

static void join_pair_save(const join_ctx *c, const fpvos_link *l) {
    char tmp[520];
    snprintf(tmp, sizeof tmp, "%s.new", c->pair_path);
    FILE *f = fopen(tmp, "w");
    if (!f) return;
    int ok = fprintf(f, "ground %02x%02x%02x%02x\n", l->ground[0], l->ground[1], l->ground[2], l->ground[3]) > 0;
    if (l->have_air) ok = fprintf(f, "air %02x%02x%02x%02x\n", l->air[0], l->air[1], l->air[2], l->air[3]) > 0 && ok;
    ok = fclose(f) == 0 && ok;
    if (!ok || rename(tmp, c->pair_path) != 0) (void)remove(tmp);
}

/* Our address stays: the air unit has to know it. A new one means pairing again. */
static void join_pair_load(join_ctx *c, uint8_t ground[4], uint8_t air[4], int *have_ground, int *have_air) {
    char line[64], name[8];
    unsigned v[4];
    *have_ground = *have_air = 0;
    FILE *f = fopen(c->pair_path, "r");
    while (f && fgets(line, sizeof line, f)) {
        if (sscanf(line, "%7s %2x%2x%2x%2x", name, &v[0], &v[1], &v[2], &v[3]) != 5) continue;
        uint8_t *to = !strcmp(name, "ground") ? ground : !strcmp(name, "air") ? air : NULL;
        if (!to) continue;
        for (int i = 0; i < 4; i++) to[i] = (uint8_t)v[i];
        *(to == ground ? have_ground : have_air) = 1;
    }
    if (f) fclose(f);
    if (*have_ground) return;
    f = fopen("/dev/urandom", "rb");
    *have_ground = f && fread(ground, 1u, 4u, f) == 4u;
    if (f) fclose(f);
    *have_air = 0;
}

static void join_on_mac(const open8030_mac_packet *pkt, void *ctx) {
    join_ctx *c = (join_ctx *)ctx;
    c->mac_pkts++;
    pthread_mutex_lock(&c->s_mu);
    const int what = fpvos_link_heard(&c->link, pkt);
    const fpvos_link l = c->link;
    pthread_mutex_unlock(&c->s_mu);
    if (what) {
        printf("join: air unit %02x%02x%02x%02x %s\n", l.air[0], l.air[1], l.air[2], l.air[3],
               what == 1 ? "has no link: logging in" : "took us");
    }
    if (what == 2) join_pair_save(c, &l);
    if (l.foreign && !c->refused) {
        c->refused = 1;
        printf("join: the air unit is paired to another ground than %02x%02x%02x%02x\n",
               l.ground[0], l.ground[1], l.ground[2], l.ground[3]);
    }
}

static void *join_rx_worker(void *arg) {
    join_ctx *c = (join_ctx *)arg;
    (void)setpriority(PRIO_PROCESS, 0, JOIN_RX_NICE);
    for (;;) {
        pthread_mutex_lock(&c->q_mu);
        while (c->rxq_head == c->rxq_tail && !c->rx_done) pthread_cond_wait(&c->q_cv, &c->q_mu);
        if (c->rxq_head == c->rxq_tail && c->rx_done) {
            pthread_mutex_unlock(&c->q_mu);
            break;
        }
        const uint8_t *slot = c->rxq + (size_t)(c->rxq_tail % JOIN_RXQ_SLOTS) * S2_FIQ_SLOT_BYTES;
        int64_t arrival = c->rxq_ns[c->rxq_tail % JOIN_RXQ_SLOTS];
        pthread_mutex_unlock(&c->q_mu);
        pthread_mutex_lock(&c->rx_mu);
        (void)fpvos_rx_push_slot_at(c->rx, slot, arrival);
        static fpvos_rx_order o;
        while (c->order_head - __atomic_load_n(&c->order_tail, __ATOMIC_ACQUIRE) < JOIN_ORDERS && fpvos_rx_next_order(c->rx, &o)) {
            pthread_mutex_lock(&c->a_mu);
            c->orders[c->order_head++ % JOIN_ORDERS] = o;
            pthread_mutex_unlock(&c->a_mu);
        }
        if (c->rx_bind) (void)fpvos_rx_push_slot_at(c->rx_bind, slot, arrival);
        pthread_mutex_unlock(&c->rx_mu);
        pthread_mutex_lock(&c->q_mu);
        c->rxq_tail++;
        pthread_mutex_unlock(&c->q_mu);
    }
    return NULL;
}

static void join_enqueue(join_ctx *c, const uint8_t *slot) {
    pthread_mutex_lock(&c->q_mu);
    uint32_t fill = (uint32_t)(c->rxq_head - c->rxq_tail);
    if (fill >= (c->rxq_live ? JOIN_RXQ_LIVE : JOIN_RXQ_SLOTS)) c->rxq_skip = 1;
    else if (!c->rxq_live || fill <= JOIN_RXQ_RESUME) c->rxq_skip = 0;
    if (c->rxq_skip) {
        c->rxq_ovf++;
    } else {
        s2_fiq_slot_copy(c->rxq + (size_t)(c->rxq_head % JOIN_RXQ_SLOTS) * S2_FIQ_SLOT_BYTES, slot);
        c->rxq_ns[c->rxq_head % JOIN_RXQ_SLOTS] = fpvos_rx_host_ns();
        c->rxq_head++;
        pthread_cond_signal(&c->q_cv);
    }
    pthread_mutex_unlock(&c->q_mu);
}

/* FPVOS_JOIN_RING=FILE: stop the ring once FILE.stop exists (or at exit) and write it, oldest slot first. */
static void join_ring_flush(join_ctx *c, const char *why) {
    if (!c->iqring || !__atomic_exchange_n(&c->ring_on, 0u, __ATOMIC_ACQ_REL)) return;
    usleep(5000); /* let an in-flight slot copy finish */
    uint32_t head = __atomic_load_n(&c->ring_head, __ATOMIC_ACQUIRE);
    uint32_t n = head < c->ring_n ? head : c->ring_n;
    FILE *f = fopen(c->ring_path, "wb");
    if (f) {
        for (uint32_t i = 0; i < n; i++)
            (void)fwrite(c->iqring + (size_t)((head - n + i) % c->ring_n) * S2_FIQ_SLOT_BYTES, 1,
                         S2_FIQ_SLOT_BYTES, f);
        fclose(f);
    }
    printf("join: ring (%s): wrote %u of %u slots to %s\n", why, n, head, c->ring_path);
    fflush(stdout);
}

/* Have the DSP send samples again, and keep the first ring_n slots of them. */
static void join_ring_begin(join_ctx *c) {
    c->ring_waits = 0;
    c->ring_runs = 1;
    pthread_mutex_lock(&c->rx_mu);
    fpvos_rx_use_bins(c->rx, FPVOS_RX_SAMPLES);
    pthread_mutex_unlock(&c->rx_mu);
    __atomic_store_n(&c->ring_on, 1u, __ATOMIC_RELEASE);
}

/* The ring is full: the DSP goes on as before. */
static void join_ring_end(join_ctx *c) {
    if (c->ring_runs != 1 || __atomic_load_n(&c->ring_head, __ATOMIC_ACQUIRE) < c->ring_n) return;
    c->ring_runs = 2;
    printf("join: recorded %u slots, to be written at the end\n", c->ring_n);
    pthread_mutex_lock(&c->rx_mu);
    fpvos_rx_use_bins(c->rx, c->use_bins);
    pthread_mutex_unlock(&c->rx_mu);
}

enum { PROBE_OFF = 0, PROBE_WAIT, PROBE_UP, PROBE_BACK, PROBE_DONE };
#define PROBE_HOLD_US 2000000u /* at the highest rate we can read before it starts */
#define PROBE_UP_US   700000u  /* how long the other rate is asked for */

/* Every 50 ms once linked. Returns nonzero while the rates' own policy has to keep out of it. */
static int join_probe(join_ctx *c, uint64_t now, const fpvos_rx_stats *st) {
    const int top = fpvos_rate_index(6), stat = k_fpvos_rate[top].stat;
    if (c->probe == PROBE_WAIT && c->rate.target == top && c->rate.received == top && now - c->rate.since >= PROBE_HOLD_US) {
        c->probe = PROBE_UP;
        c->probe_t0 = now;
        c->probe_ask = 0u;
        printf("join: probe: recording, asking for MCS %d\n", c->probe_mcs);
        join_ring_begin(c);
    }
    if (c->probe != PROBE_UP && c->probe != PROBE_BACK) return 0;
    join_ring_end(c);
    if (c->probe == PROBE_UP && now - c->probe_t0 >= PROBE_UP_US) {
        c->probe = PROBE_BACK;
        c->probe_ask = 0u;
        printf("join: probe: asking for MCS %d again\n", k_fpvos_rate[top].mcs);
    }
    (void)fpvos_rate_step(&c->rate, now, st->coded_blocks, st->coded_bad, 1); /* only to keep its counters */
    if (c->probe == PROBE_BACK && c->ring_runs == 2 && c->rate.received == top && st->coded_bad[stat] == c->probe_bad &&
        st->coded_blocks[stat] > c->probe_all) {
        c->probe = PROBE_DONE;
        printf("join: probe: MCS %d again %u ms after the first request\n", k_fpvos_rate[top].mcs, (unsigned)((now - c->probe_t0) / 1000u));
        fpvos_rate_go(&c->rate, top, now);
        return 1;
    }
    c->probe_all = st->coded_blocks[stat];
    c->probe_bad = st->coded_bad[stat];
    if (!c->probe_ask || now - c->probe_ask >= FPVOS_RATE_ASK_US) {
        c->probe_ask = now;
        pthread_mutex_lock(&c->s_mu);
        fpvos_link_ask_rate(&c->link, c->probe == PROBE_UP ? c->probe_mcs : k_fpvos_rate[top].mcs, FPVOS_RATE_RUN);
        pthread_mutex_unlock(&c->s_mu);
    }
    return 1;
}

/* Once a second. Too many of its blocks failed: have the DSP send samples again and record them, once a run. They are
 * written at exit: that takes seconds, and without this thread the replies stop and the air unit drops the link. */
static void join_ring_when_bad(join_ctx *c, const fpvos_rx_stats *st, uint64_t last[2]) {
    uint64_t all = 0u, bad = 0u;
    for (int i = 0; i < FPVOS_RATE_STATS; i++) {
        all += st->coded_blocks[i];
        bad += st->coded_bad[i];
    }
    const uint64_t n = all - last[0], b = bad - last[1];
    last[0] = all;
    last[1] = bad;
    if (c->ring_waits && n >= 100u && b * 100u >= n * (uint64_t)c->ring_bad) {
        printf("join: %llu of %llu blocks failed in the last second: recording\n", (unsigned long long)b, (unsigned long long)n);
        join_ring_begin(c);
    } else {
        join_ring_end(c);
    }
}

static int join_fiq_cb(const uint8_t *slot, void *ctx) {
    join_ctx *c = (join_ctx *)ctx;
    join_enqueue(c, slot);
    s2_sched_tlm_from_slot(slot, &c->tlm);
    c->tlm_valid = 1;
    memcpy(c->gain_tlm, slot + S2_FIQ_RXGAIN_OFF, 8u);
    memcpy(c->gain_tlm + 2, slot + S2_FIQ_RXGAIN2_OFF, 8u);
    memcpy(&c->comb_tlm, slot + S2_FIQ_COMB_OFF, sizeof c->comb_tlm);
    memcpy(&c->comb_tlm2, slot + S2_FIQ_COMB2_OFF, sizeof c->comb_tlm2);
    memcpy(&c->comb_excl, slot + S2_FIQ_COMB_EXCL_OFF, sizeof c->comb_excl);
    jp_frame(slot);
    jp_gap();
    uint32_t len;
    memcpy(&len, slot + 28u, 4u);
    uint32_t say;
    memcpy(&say, slot + S2_FIQ_SAY_OFF, sizeof say);
    c->say_done = say & 0xffffu;
    __atomic_store_n(&c->falls, (uint8_t)(say >> 24), __ATOMIC_RELAXED);
    if (c->say_step == SAY_NEWS && c->say_done) c->packet = (uint8_t)(say >> 16);
    if (len == S2_FIQ_WORDS_BYTES) memcpy(&c->track, slot + S2_FIQ_WORDS_OFF + 12u, 4u);
    if (__atomic_load_n(&c->ring_on, __ATOMIC_ACQUIRE) && len != S2_FIQ_BINS_BYTES && len != S2_FIQ_WORDS_BYTES &&
        len != S2_FIQ_SEEK_BYTES &&
        !(c->ring_runs && c->ring_head >= c->ring_n)) {
        uint32_t h = c->ring_head;
        memcpy(c->iqring + (size_t)(h % c->ring_n) * S2_FIQ_SLOT_BYTES, slot, S2_FIQ_SLOT_BYTES);
        __atomic_store_n(&c->ring_head, h + 1u, __ATOMIC_RELEASE);
    }
    if (__atomic_load_n(&c->dump_left, __ATOMIC_ACQUIRE) != 0u) { /* tmpfs append: ~64 KB memcpy */
        if (!c->dump_f) c->dump_f = fopen(c->dump_path, "ab");
        if (c->dump_f) (void)fwrite(slot, 1, S2_FIQ_SLOT_BYTES, c->dump_f);
        if (__atomic_sub_fetch(&c->dump_left, 1u, __ATOMIC_RELEASE) == 0u && c->dump_f) {
            fclose(c->dump_f);
            c->dump_f = NULL;
        }
    }
    return 0;
}

static int join_lock_cb(const uint8_t *slot, void *ctx) {
    join_enqueue((join_ctx *)ctx, slot);
    return 0;
}

/* ---- what the modem's replies say (include/fpvos_reply_loop.h) ---- */

/* All of a burst, made here: the slots need its preamble and training symbol, which are the air unit's own */
static void join_burst(join_ctx *c, int identity, const uint8_t *bits) {
    ar8030_ci16 *iq = (ar8030_ci16 *)(void *)c->burst;
    if (identity < 0 || !fpvos_reply_wave((uint8_t)identity, bits, c->carrier_hz, c->tx_rms, iq, FPVOS_REPLY_OUT_SAMPLES))
        memset(iq, 0, FPVOS_REPLY_OUT_SAMPLES * sizeof *iq); /* whose air unit is not known yet: silence */
    fpvos_reply_turns(c->carrier_hz, (uint32_t *)(void *)(c->burst + FPVOS_SLOT_TURNS_AT));
}

/* A reply for a slot before the stream begins */
static void join_first(join_ctx *c) {
    uint8_t packet[FPVOS_REPLY_PACKET_MAX], ctl[7], bits[FPVOS_REPLY_SYMBOLS * FPVOS_REPLY_TONES], seq = 0u;
    pthread_mutex_lock(&c->s_mu);
    c->link.seq = c->packet;
    const size_t len = fpvos_link_next(&c->link, &seq, packet, ctl);
    c->packet = c->link.seq;
    c->slot_for = len && fpvos_reply_bits(seq, ctl, packet, len, bits) == 0 ? fpvos_reply_identity(c->link.air) : -1;
    pthread_mutex_unlock(&c->s_mu);
    join_burst(c, c->slot_for, bits);
}

static void join_say_order(join_ctx *c, uint32_t kind, uint32_t count) {
    c->say_kind = kind;
    c->say_count = count;
    c->say_no++;
    c->say_us = 0u;
}

/* Decides on the next order. Returns 0 if there is nothing new. s_mu is held. */
static int join_say_next(join_ctx *c, uint64_t now) {
    fpvos_link *l = &c->link, a = fpvos_link_always(l);
    if (!l->have_air) return 0;
    if (c->say_step == SAY_NEWS && l->login && (!c->say_login || now - c->say_t0 >= JOIN_LOGIN_US)) {
        c->slot_for = -1;
        c->say_step = SAY_STOP;
    }
    if (c->say_step == SAY_NEWS) {
        if (c->say_login && !l->login) {
            c->say_step = SAY_ALWAYS_GOES_ON;
        } else if (l->start_left || l->key_left || l->mcs_left) {
            uint32_t next[FPVOS_LOOP_WORDS], count = 0u;
            const uint32_t kind = l->start_left || l->key_left ? FPVOS_SAY_COMMAND : FPVOS_SAY_TIMES;
            for (;;) { /* the same message in a row is one order */
                fpvos_link was = *l;
                const int ok = (l->start_left || l->key_left || l->mcs_left) &&
                               fpvos_link_message(l, 0u, c->carrier_hz, c->tx_rms, next) == 0;
                if (!ok || (count && memcmp(next, c->say_msg, sizeof next) != 0) || count == 255u) {
                    if (count) *l = was;
                    break;
                }
                memcpy(c->say_msg, next, sizeof next);
                count++;
            }
            if (!count) return 0;
            join_say_order(c, kind, count);
            return 1;
        } else if (l->mcs != c->say_mcs) {
            if (fpvos_link_message(&a, 1u, c->carrier_hz, c->tx_rms, c->say_msg) != 0) return 0;
            for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) if (i % FPVOS_SLOT_MSG_WORDS >= 2u) c->say_msg[i] ^= c->say_one[i];
            c->say_mcs = l->mcs;
            join_say_order(c, FPVOS_SAY_ODD, 0u);
            return 1;
        } else if (c->fall_want != c->say_fall) {
            const int w = c->fall_want;
            if (w > 0) fpvos_link_ask_rate(&a, k_fpvos_rate[w - 1].mcs, 1u);
            if (fpvos_link_message(&a, 0u, c->carrier_hz, c->tx_rms, c->say_msg) != 0) return 0;
            c->say_fall = w;
            const uint32_t limit = c->fall_limit ? c->fall_limit : w > 0 && k_fpvos_rate[w].mcs == 10 ? FPVOS_FALL_LIMIT6 : FPVOS_FALL_LIMIT;
            join_say_order(c, FPVOS_SAY_FALL, w > 0 ? FPVOS_FALL_AT((uint32_t)k_fpvos_rate[w].stat + 1u, limit) : 0u); /* (the DSP counts them alike) */
            return 1;
        } else {
            return 0;
        }
    }
    switch (c->say_step) {
    case SAY_STOP:
        c->say_t0 = now;
        c->say_step = c->slot_for == fpvos_reply_identity(l->air) ? SAY_BIT : SAY_BURST;
        c->say_at = 0u;
        c->say_fall = -1;
        join_say_order(c, FPVOS_SAY_STOP, 0u);
        return 1;
    case SAY_BIT: {
        uint32_t zero[FPVOS_LOOP_WORDS];
        a.mcs = FPVOS_LINK_NO_MCS;
        if (c->say_at >= 8u) { /* any command will do */
            a.login = 0;
            a.key_left = 1u;
        }
        fpvos_link b = a;
        if (fpvos_link_message(&a, 0u, c->carrier_hz, c->tx_rms, zero) != 0 ||
            fpvos_link_message(&b, (uint8_t)(1u << c->say_at % 8u), c->carrier_hz, c->tx_rms, c->say_msg) != 0) return 0;
        for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) c->say_msg[i] ^= zero[i];
        if (c->say_at == 0u) memcpy(c->say_one, c->say_msg, sizeof c->say_one);
        join_say_order(c, c->say_at, 0u);
        if (++c->say_at == FPVOS_SAY_BITS) c->say_step = SAY_ALWAYS;
        return 1;
    }
    case SAY_ALWAYS:
    case SAY_ALWAYS_GOES_ON:
        a.mcs = FPVOS_LINK_NO_MCS;
        if (fpvos_link_message(&a, 0u, c->carrier_hz, c->tx_rms, c->say_msg) != 0) return 0;
        c->say_login = l->login;
        c->say_mcs = FPVOS_LINK_NO_MCS;
        c->say_step = c->say_step == SAY_ALWAYS ? SAY_GO : SAY_NEWS;
        join_say_order(c, FPVOS_SAY_ALWAYS, 0u);
        return 1;
    case SAY_GO:
        c->say_step = SAY_NEWS;
        join_say_order(c, FPVOS_SAY_GO, c->packet);
        return 1;
    default:
        return 0;
    }
}

static int join_say(join_ctx *c, s2_duplex_pkt *pk) {
    const uint64_t now = join_now_us();
    if (c->say_done == (c->say_no & 0xffffu)) { /* the last one was taken */
        if (c->say_step == SAY_BURST) { /* both slots, in pieces. The loop stands still. */
            if (c->say_at == 0u) {
                static const uint8_t k_none[FPVOS_REPLY_SYMBOLS * FPVOS_REPLY_TONES];
                pthread_mutex_lock(&c->s_mu);
                c->slot_for = fpvos_reply_identity(c->link.air);
                pthread_mutex_unlock(&c->s_mu);
                join_burst(c, c->slot_for, k_none);
            }
            const uint32_t k = c->say_at / FPVOS_SLOT_MSG_AT, off = c->say_at % FPVOS_SLOT_MSG_AT, left = FPVOS_SLOT_MSG_AT - off;
            pk->op = S2_DUPLEX_OP_WRITE;
            pk->a0 = c->slot_addr[k] + off;
            pk->a1 = pk->len = left < S2_DUPLEX_MAX_CHUNK ? left : S2_DUPLEX_MAX_CHUNK;
            pk->data = c->burst + off;
            c->say_at += pk->len;
            if (c->say_at == 2u * FPVOS_SLOT_MSG_AT) {
                c->say_at = 0u;
                c->say_step = SAY_BIT;
            }
            return 1;
        }
        pthread_mutex_lock(&c->s_mu);
        const int some = join_say_next(c, now);
        pthread_mutex_unlock(&c->s_mu);
        if (!some) return 0;
    } else if (now - c->say_us < JOIN_SAY_US) {
        return 0;
    }
    if (c->say_us) c->say_again++;
    c->say_us = now;
    pk->op = S2_DUPLEX_OP_SAY;
    pk->a0 = FPVOS_SAY_HEAD(c->say_kind, c->say_count, c->say_no);
    pk->a1 = pk->len = c->say_kind >= FPVOS_SAY_STOP ? 0u : (uint32_t)sizeof c->say_msg;
    c->say_msg[FPVOS_LOOP_WORDS] = fpvos_loop_check(pk->a0, c->say_msg);
    pk->data = (const uint8_t *)c->say_msg;
    return 1;
}

/* The receiver's orders to the modem, or a heartbeat */
static int join_order_cb(void *ctx, s2_duplex_pkt *pk) {
    join_ctx *c = (join_ctx *)ctx;
    const uint64_t now = join_now_us();
    pthread_mutex_lock(&c->a_mu);
    const int some = c->order_tail != c->order_head;
    if (some) {
        c->order_out = c->orders[c->order_tail++ % JOIN_ORDERS]; /* outlives this call */
        pk->op = c->order_out.op;
        pk->a0 = c->order_out.a0;
        pk->a1 = c->order_out.a1;
        pk->data = (const uint8_t *)c->order_out.data;
        pk->len = c->order_out.len;
    }
    pthread_mutex_unlock(&c->a_mu);
    if (!some && now - c->last_pkt_us < JOIN_HB_US) return 0;
    if (!some) pk->op = S2_DUPLEX_OP_HB;
    c->last_pkt_us = now;
    return 1;
}

/* ---- duplex OUT: one packet per call (order, ANCHOR or heartbeat) ---- */
static int join_pull_cb(void *ctx, s2_duplex_pkt *pk) {
    join_ctx *c = (join_ctx *)ctx;
    uint64_t now = join_now_us();
    if (c->tlm_valid && join_say(c, pk)) {
        c->last_pkt_us = now;
        return 1;
    }
    pthread_mutex_lock(&c->a_mu);
    if (c->gain_req) {
        c->gain_req = 0;
        pk->op = S2_DUPLEX_OP_RXGAIN;
        pk->a0 = c->gain_ctl;
        pk->a1 = c->gain_down;
        pthread_mutex_unlock(&c->a_mu);
        c->last_pkt_us = now;
        return 1;
    }
    if (c->anchor_req) {
        c->anchor_req = 0;
        pk->op = S2_DUPLEX_OP_ANCHOR;
        pk->a0 = c->anchor_tx;
        pk->a1 = c->anchor_frac;
        pthread_mutex_unlock(&c->a_mu);
        c->last_pkt_us = now;
        return 1;
    }
    pthread_mutex_unlock(&c->a_mu);
    return join_order_cb(c, pk);
}

/* Predicted on-air reply start (linear ticks, Q8 frac) for the TDD cycle nearest `near_lin`
 * (dir = 0) or the first one at/after it (dir = 1). Caller holds rx_mu. */
static int join_predict(const join_ctx *c, uint32_t near_lin, int dir, uint32_t *tx, uint32_t *frac) {
    const ar8030_rhythm_tracker *rt = fpvos_rx_rhythm(c->rx);
    if (c->free_run && (!rt || !rt->locked)) { /* synthetic anchor: fire wherever asked, never re-anchor */
        *tx = near_lin % JOIN_WRAP;
        *frac = 0u;
        return 0;
    }
    if (!rt || !rt->locked || rt->cycle_ticks <= 0.0) return -1;
    int64_t near64;
    if (fpvos_rx_unwrap_now(c->rx, near_lin % (uint32_t)JOIN_WRAP, &near64) != 0) return -1;
    double x = (double)near64;
    double ul_off = c->ul_us * JOIN_TICKS_PER_US;
    double kf = (x - ul_off - (double)rt->t_anchor - rt->intercept) / rt->cycle_ticks;
    double k = dir ? ceil(kf) : floor(kf + 0.5);
    double p = (double)rt->t_anchor + rt->intercept + rt->cycle_ticks * k + ul_off;
    double pi = floor(p);
    int64_t lin = ((int64_t)pi % JOIN_WRAP + JOIN_WRAP) % JOIN_WRAP;
    *tx = (uint32_t)lin;
    *frac = (uint32_t)((p - pi) * 256.0) & 0xffu;
    return 0;
}

/* 5G TX chain mask for the RFC program (1 = ch0, the only lane the bridge feeds via TXDFE/AFE_TX). */
static uint8_t g_join_chain_mask = 1u;
static uint8_t g_join_spi_port = AR8030_S2_TX_5G_SPI_PORT; /* --spi-port: RFC SPI master of the RFIC that gets the TX-on/off bursts */
/* TXDFE digital level overrides (-1 = builder default): w[1][27:24] shift (stock raw-IQ path: 10..12)
 * and w[16][8:0] digital gain (stock raw-IQ path: 0xc0). */
static int g_join_dfe_shift = -1;
static int g_join_dfe_gain = -1;
static int g_join_rxdfe_report = 0; /* --rxdfe-report */
static uint8_t g_join_fem_lna_bypass = 0u; /* --fem-lna-bypass[=0x04|0x10|0x14] */
static int g_join_amt_trim = 0; /* --amt-trim or FPVOS_AMT_TRIM=1 */
/* --dfe-word=IDX:HEX (bench, repeatable): replace a payload descriptor filter/output word (w[16..28] only,
 * never the DMA address/length words). */
static uint32_t g_join_dfe_word[13];
static uint32_t g_join_dfe_word_set = 0u;

static void join_dfe_level(uint32_t *d) {
    for (uint32_t i = 0u; i < 13u; i++)
        if (g_join_dfe_word_set & (1u << i)) d[16u + i] = g_join_dfe_word[i];
    if (g_join_dfe_shift >= 0) d[1] = (d[1] & ~(0xfu << 24)) | ((uint32_t)g_join_dfe_shift << 24);
    if (g_join_dfe_gain >= 0) d[16] = (d[16] & ~0x1ffu) | (uint32_t)g_join_dfe_gain;
}

static void join_fill_args(int argc, char **argv, int *ok, const char **assets, int *bind, uint8_t *ch,
                           uint8_t *gain, int *live, uint32_t *ant, double *carrier_hz,
                           int32_t *lat, double *ul_us, uint32_t *slots, uint32_t *secs,
                           ar8030_s2_rfc_tx_fe_opts *fe, fpvos_rate *rate) {
    for (int i = 2; i < argc; i++) {
        const char *a = argv[i];
        if (!strncmp(a, "--assets=", 9)) *assets = a + 9;
        else if (!strcmp(a, "--bind")) *bind = 1;
        else if (!strncmp(a, "--channel=", 10)) {
            int v = atoi(a + 10);
            if (v >= 0 && v < (int)OPEN8030_CHANNEL_COUNT) *ch = (uint8_t)v;
            else *ok = 0;
        } else if (!strncmp(a, "--tx-gain=", 10)) {
            unsigned long g = strtoul(a + 10, NULL, 0);
            if (g > 0xffu || !ar8030_s2_tx_gain_is_safe((uint8_t)g)) {
                fprintf(stderr, "join: unsafe --tx-gain=0x%lx rejected (allowed 0x%02x..0x%02x)\n",
                        g, AR8030_S2_TX_GAIN_SAFE_MIN, AR8030_S2_TX_GAIN_SAFE_MAX);
                *ok = 0;
            } else {
                *gain = (uint8_t)g;
            }
        } else if (!strcmp(a, "--live-tx")) *live = 1;
        else if (!strncmp(a, "--ant=", 6)) {
            if (!strcmp(a + 6, "auto")) *ant = 0xffu;
            else if (atoi(a + 6) >= 0 && atoi(a + 6) < 4) *ant = (uint32_t)atoi(a + 6);
            else *ok = 0;
        } else if (!strncmp(a, "--carrier-hz=", 13)) *carrier_hz = atof(a + 13);
        else if (!strncmp(a, "--latency=", 10)) *lat = (int32_t)strtol(a + 10, NULL, 0);
        else if (!strncmp(a, "--ul-us=", 8)) *ul_us = atof(a + 8);
        else if (!strncmp(a, "--slots=", 8)) {
            char *e = NULL;
            slots[0] = (uint32_t)strtoul(a + 8, &e, 0);
            if (e && *e == ',') slots[1] = (uint32_t)strtoul(e + 1, NULL, 0);
            else *ok = 0;
        } else if (!strncmp(a, "--seconds=", 10)) *secs = (uint32_t)strtoul(a + 10, NULL, 0);
        else if (!strncmp(a, "--mcs=", 6)) {
            if (fpvos_rate_parse(rate, a + 6) != 0) {
                fprintf(stderr, "join: --mcs=-1|0|3|5|6|8|10|auto[:MAX]\n");
                *ok = 0;
            }
        }
        else if (!strncmp(a, "--rffe=", 7)) {
            unsigned port = 0, usid = 0, txm = 0, rxm = 0;
            if (sscanf(a + 7, "%u:%u:%x:%x", &port, &usid, &txm, &rxm) == 4 &&
                port <= 3u && usid <= 15u && txm <= 0xffu && rxm <= 0xffu) {
                fe->rffe_en = 1u; fe->rffe_port = (uint8_t)port; fe->rffe_usid = (uint8_t)usid;
                fe->rffe_tx_mode = (uint8_t)txm; fe->rffe_rx_mode = (uint8_t)rxm;
            } else {
                fprintf(stderr, "join: bad --rffe=PORT:USID:TXHEX:RXHEX\n");
                *ok = 0;
            }
        } else if (!strncmp(a, "--ant-sw=", 9)) { /* chain 0 antenna switch: RFFE port 2, USID 0x0b, reg 0x00 */
            unsigned v = (unsigned)strtoul(a + 9, NULL, 0);
            if (v == 1u || v == 2u || v == 4u) {
                fe->rffe_en = 1u; fe->rffe_port = 2u; fe->rffe_usid = 0x0bu; fe->rffe_ant_sw = 1u;
                fe->rffe_tx_mode = (uint8_t)v; fe->rffe_rx_mode = (uint8_t)v;
            } else { fprintf(stderr, "join: --ant-sw=1|2|4\n"); *ok = 0; }
        } else if (!strncmp(a, "--tx-strobe=", 12)) {
            unsigned r0 = 0, r1 = 0;
            int n = sscanf(a + 12, "%x,%x", &r0, &r1);
            if (n >= 1 && r0 <= 0xffu && r1 <= 0xffu) {
                fe->tx_strobe_reg[0] = (uint8_t)r0;
                fe->tx_strobe_reg[1] = (uint8_t)((n >= 2) ? r1 : 0u);
            } else {
                fprintf(stderr, "join: bad --tx-strobe=R0HEX[,R1HEX]\n");
                *ok = 0;
            }
        } else if (!strcmp(a, "--no-gpio")) fe->no_gpio = 1u;
        else if (!strcmp(a, "--afe-gpio")) fe->afe_gpio_en = 1u;
        else if (!strcmp(a, "--no-fem")) fe->fem_bank1_en = 0u;
        else if (!strncmp(a, "--fem2=", 7)) {
            unsigned t2 = 0, r2 = 0;
            if (sscanf(a + 7, "%x:%x", &t2, &r2) == 2 && t2 <= 0xffu && r2 <= 0xffu) {
                fe->fem_bank2_en = 1u; fe->fem_bank2_tx = (uint8_t)t2; fe->fem_bank2_rx = (uint8_t)r2;
            }
        }
        else if (!strncmp(a, "--spi-port=", 11)) {
            if (!strcmp(a + 11, "0") || !strcmp(a + 11, "1")) g_join_spi_port = (uint8_t)(a[11] - '0');
            else { fprintf(stderr, "join: --spi-port=0|1\n"); *ok = 0; }
        }
        else if (!strncmp(a, "--chain-mask=", 13)) {
            unsigned long cmv = strtoul(a + 13, NULL, 0);
            if (cmv >= 1u && cmv <= 3u) g_join_chain_mask = (uint8_t)cmv;
            else { fprintf(stderr, "join: --chain-mask=1..3\n"); *ok = 0; }
        }
        else if (!strncmp(a, "--dfe-word=", 11)) {
            unsigned wi = 0u, wv = 0u;
            if (sscanf(a + 11, "%u:%x", &wi, &wv) == 2 && wi >= 16u && wi <= 28u) {
                g_join_dfe_word[wi - 16u] = wv;
                g_join_dfe_word_set |= 1u << (wi - 16u);
            } else { fprintf(stderr, "join: --dfe-word=16..28:HEX\n"); *ok = 0; }
        }
        else if (!strncmp(a, "--dfe-shift=", 12) || !strncmp(a, "--dfe-gain=", 11)) {
            int is_shift = a[6] == 's';
            unsigned long dv = strtoul(a + (is_shift ? 12 : 11), NULL, 0);
            if (dv > (is_shift ? 12u : 0xc0u)) { fprintf(stderr, "join: --dfe-shift=0..12 --dfe-gain=0..0xc0\n"); *ok = 0; }
            else if (is_shift) g_join_dfe_shift = (int)dv;
            else g_join_dfe_gain = (int)dv;
        }
        else if (!strcmp(a, "--tx-tank")) fe->tx_bank_init = 1u;
        else if (!strcmp(a, "--tx-bank-init")) fe->tx_bank_init = 2u;
        else if (!strcmp(a, "--tx-wake")) fe->tx_wake = 1u;
        else if (!strcmp(a, "--tx-wake=full")) fe->tx_wake = 2u;
        else if (!strcmp(a, "--tx-aux")) fe->tx_aux = 1u;
        else if (!strcmp(a, "--rx-off")) fe->rx_off = 1u;   /* ant 2/3 */
        else if (!strcmp(a, "--no-rx-mute")) fe->rx_mute = 0u; /* ant 0/1 */
        else if (!strncmp(a, "--tx-route=", 11)) fe->tx_route = (uint8_t)strtoul(a + 11, NULL, 16);
        else if (!strncmp(a, "--fem-tx=", 9)) {
            fe->fem_bank1_en = 1u;
            fe->fem_bank1_tx = (uint8_t)strtoul(a + 9, NULL, 16);
            fe->fem_bank1_rx = 0x4bu;
        }
        else if (i == 2 && !strcmp(a, "--session")) { /* handled by cmd_join */ }
        else if (!strcmp(a, "--free-run") || !strcmp(a, "--no-seek") || !strcmp(a, "--no-both") ||
                 !strcmp(a, "--both") || !strcmp(a, "--four") || !strcmp(a, "--quad") ||
                 !strncmp(a, "--ants=", 7) || !strcmp(a, "--l1c-lite")) { /* handled by cmd_join */ }
        else if (!strcmp(a, "--rxdfe-report")) g_join_rxdfe_report = 1;
        else if (!strcmp(a, "--amt-trim")) g_join_amt_trim = 1;
        else if (!strcmp(a, "--fem-lna-bypass")) g_join_fem_lna_bypass = (uint8_t)TG_S2DSP_RF_FEM_LNA_BYPASS_MASK;
        else if (!strncmp(a, "--fem-lna-bypass=", 17)) {
            unsigned long m = strtoul(a + 17, NULL, 0);
            if (m != 0u && (m & ~(unsigned long)TG_S2DSP_RF_FEM_LNA_BYPASS_MASK) == 0u) {
                g_join_fem_lna_bypass = (uint8_t)m;
            } else {
                fprintf(stderr, "join: --fem-lna-bypass mask must be a nonzero subset of 0x%02x (0x04, 0x10, 0x14)\n",
                        (unsigned)TG_S2DSP_RF_FEM_LNA_BYPASS_MASK);
                *ok = 0;
            }
        }
        else {
            fprintf(stderr, "join: unknown option %s\n", a);
            *ok = 0;
        }
    }
}

typedef struct {
    join_ctx          *c;
    volatile int       stop;
    uint64_t           t0;      /* run start */
    uint32_t           idle_s, last_dec;
    int                clip_told;
    int                sweep;
    uint32_t           ramp_ms, ramp_from; /* FPVOS_GAIN_RAMP; where it began, 0: not yet */
    uint64_t           ramp_t0, halves, passes;
    uint8_t            falls;         /* c->falls at the last look */
    int                fell_from;     /* the modem left it at fell_at, and it still comes; 0: none */
    uint64_t           fell_at;
    uint32_t           good, seen;    /* pictures at the last look: without an error, shown */
    uint64_t           peak_n, peak_sum, halves_n, passes_sum;
    uint64_t           last_vbytes, last_key, last_ask;
    uint64_t           last_coded[2]; /* blocks, failed blocks */
    uint64_t           last_lk;
    uint64_t           last_osd, osd_bytes, osd_blocks, osd_bad; /* at the last values for DJI's OSD */
} join_ctl;

static void join_status(join_ctx *c, const char *tone, const char *detail, const char *shortv, int level) {
    char name[48];
    snprintf(name, sizeof name, "CH %u  \xc2\xb7  %u MHz", c->channel, open8030_channel_freq_khz(c->channel) / 1000u);
    if (c->session) fpvos_session_status(tone, name, detail, shortv, level);
}

/* Control thread (runs while the USB thread is inside stream_duplex): keep the L1C anchor
 * on the RX rhythm, repeat the handshake if it did not take, and print a 1 s status line. */
static void *join_ctl_worker(void *arg) {
    join_ctl *k = (join_ctl *)arg;
    k->sweep = getenv("FPVOS_GAIN_SWEEP") != NULL;
    k->ramp_ms = getenv("FPVOS_GAIN_RAMP") ? (uint32_t)strtoul(getenv("FPVOS_GAIN_RAMP"), NULL, 0) : 0u;
    k->ramp_t0 = join_now_us();
    const char *fade = getenv("FPVOS_FADE");
    const uint64_t fade_us = fade ? strtoull(fade, NULL, 0) * 1000u : 0u, fade_t0 = join_now_us();
    int faded = 0;
    join_ctx *c = k->c;
    uint64_t t_status = join_now_us(), t_anchor = t_status;
    k->last_osd = t_status;
    k->falls = __atomic_load_n(&c->falls, __ATOMIC_RELAXED);
    {
        fpvos_rx_stats st; /* this thread starts anew every epoch, the counters go on */
        pthread_mutex_lock(&c->rx_mu);
        fpvos_rx_get_stats(c->rx, &st);
        pthread_mutex_unlock(&c->rx_mu);
        k->osd_bytes = st.video_bytes;
        for (int i = 0; i < FPVOS_RATE_STATS; i++) { k->osd_blocks += st.coded_blocks[i]; k->osd_bad += st.coded_bad[i]; }
    }
    while (!k->stop && !g_stop) {
        usleep(50000);
        uint64_t now = join_now_us();
        if (c->ring_path && c->ring_on) {
            char stop[512];
            snprintf(stop, sizeof stop, "%s.stop", c->ring_path);
            if (access(stop, F_OK) == 0) join_ring_flush(c, "stop file");
        }
        if (c->secs && now - k->t0 >= (uint64_t)c->secs * 1000000u) {
            g_stop = 1; /* --seconds elapsed: end the duplex stream now, not at the epoch boundary */
            break;
        }
        s2_sched_tlm t = c->tlm;
        if (c->tlm_valid && t.enabled && now - t_anchor >= 1000000u) {
            t_anchor = now;
            uint32_t tx = 0u, fr = 0u;
            pthread_mutex_lock(&c->rx_mu);
            const ar8030_rhythm_tracker *rt = fpvos_rx_rhythm(c->rx);
            double cyc = rt ? rt->cycle_ticks : 0.0;
            int64_t near64 = 0;
            int ok = join_predict(c, t.next_tx, 0, &tx, &fr) == 0;
            /* only from a fresh rhythm: then any error is real, however large, and is corrected */
            ok = ok && rt && fpvos_rx_unwrap_now(c->rx, t.next_tx, &near64) == 0 &&
                 near64 - rt->last_tick64 < (int64_t)(200000.0 * JOIN_TICKS_PER_US);
            pthread_mutex_unlock(&c->rx_mu);
            int64_t d = ((int64_t)tx - (int64_t)t.next_tx + JOIN_WRAP) % JOIN_WRAP;
            if (d >= JOIN_WRAP / 2) d -= JOIN_WRAP;
            double dd = (double)d + ((double)fr - (double)t.next_frac) / 256.0;
            if (ok && cyc > 0.0) c->ul_meas_us = c->ul_us - dd / JOIN_TICKS_PER_US;
            /* Once the bridge follows the bursts it needs one more to know when the replies are due, and times them itself */
            const int hand_over = !(c->track & S2_FIQ_TRACK_REPLIES) && c->track >= 40u;
            if (ok && (fabs(dd) > 0.5 * JOIN_TICKS_PER_US || hand_over)) {
                if (fabs(dd) > 50.0 * JOIN_TICKS_PER_US)
                    printf("join: reply timing was %+.0f us off, corrected\n", -dd / JOIN_TICKS_PER_US);
                pthread_mutex_lock(&c->a_mu);
                c->anchor_tx = tx;
                c->anchor_frac = fpvos_sched_anchor_word(fr, (uint32_t)llround(cyc * 256.0));
                c->anchor_req = 1;
                pthread_mutex_unlock(&c->a_mu);
            }
        }

        uint32_t aus = __atomic_load_n(&c->video_aus, __ATOMIC_RELAXED);
        pthread_mutex_lock(&c->s_mu);
        const int login = c->link.login || !c->link.have_air;
        const uint32_t logins = c->link.logins;
        pthread_mutex_unlock(&c->s_mu);

        if (c->rate.on) {
            fpvos_rx_stats rs;
            pthread_mutex_lock(&c->rx_mu);
            fpvos_rx_get_stats(c->rx, &rs);
            pthread_mutex_unlock(&c->rx_mu);
            const int was = c->rate.target;
            const uint8_t falls = __atomic_load_n(&c->falls, __ATOMIC_RELAXED);
            if (falls != k->falls) {
                pthread_mutex_lock(&c->s_mu);
                const int from = c->say_fall, fell = fpvos_rate_fell(&c->rate, from, now);
                if (fell) fpvos_link_ask_rate(&c->link, k_fpvos_rate[from - 1].mcs, 0u); /* what it says from now on */
                pthread_mutex_unlock(&c->s_mu);
                if (fell) {
                    printf("join: rate: the modem has left MCS %d\n", k_fpvos_rate[from].mcs);
                    k->fell_from = from;
                    k->fell_at = now;
                }
                k->falls = falls;
            }
            const int ask = c->probe && !login && join_probe(c, now, &rs) ? -1 : fpvos_rate_step(&c->rate, now, rs.coded_blocks, rs.coded_bad,
                                            !login);
            if (ask >= 0) {
                pthread_mutex_lock(&c->s_mu);
                fpvos_link_ask_rate(&c->link, k_fpvos_rate[ask].mcs, FPVOS_RATE_RUN);
                pthread_mutex_unlock(&c->s_mu);
            }
            if (k->fell_from && c->rate.received != k->fell_from) {
                printf("join: rate: receiving MCS %d %u ms later\n", c->rate.received >= 0 ? k_fpvos_rate[c->rate.received].mcs : -99,
                       (unsigned)((now - k->fell_at) / 1000u));
                k->fell_from = 0;
            }
            pthread_mutex_lock(&c->s_mu);
            c->fall_want = fpvos_rate_watch(&c->rate, !login);
            pthread_mutex_unlock(&c->s_mu);
            if (c->rate.target != was && c->rate.target >= 0)
                printf("join: rate: MCS %d wanted, receiving MCS %d\n", k_fpvos_rate[c->rate.target].mcs,
                       c->rate.received >= 0 ? k_fpvos_rate[c->rate.received].mcs : -99);
        }

        /* FPVOS_FADE=MS (bench): every 3 s nothing is received for that long, the gain being as low as it goes */
        const int fade_now = fade_us && now - fade_t0 >= 3000000u && (now - fade_t0) % 3000000u < fade_us;
        if (fade_now != faded && c->gain_ant < 2u) {
            fpvos_rx_stats fs;
            pthread_mutex_lock(&c->rx_mu);
            fpvos_rx_get_stats(c->rx, &fs);
            pthread_mutex_unlock(&c->rx_mu);
            faded = fade_now;
            pthread_mutex_lock(&c->a_mu);
            c->gain_down = faded ? 43u : S2_RXGAIN_AUTO;
            c->gain_req = 1;
            pthread_mutex_unlock(&c->a_mu);
            printf("join: fade %s: bursts=%llu searching=%llu fires=%u replies %s\n", faded ? "begins" : "ends", (unsigned long long)fs.bursts_locked,
                   (unsigned long long)fs.slots_seek, t.fires, t.enabled ? "on" : "muted");
        }
        /* FPVOS_GAIN_SWEEP (bench): 4 dB further down every 28 ms, over and over; the slots say which gain they had */
        if (k->sweep && c->gain_ant < 2u) {
            uint32_t down = 2u * (uint32_t)((now / 28000u) % 15u);
            if (down != c->gain_down) {
                pthread_mutex_lock(&c->a_mu);
                c->gain_down = down;
                c->gain_req = 1;
                pthread_mutex_unlock(&c->a_mu);
            }
        }

        /* FPVOS_GAIN_RAMP=MS (bench): from 9 s on, 2 dB further down every MS, to the lowest gain; 1 s there, then as usual */
        if (k->ramp_ms && c->gain_ant < 2u && now - k->ramp_t0 >= 9000000u) {
            if (!k->ramp_from) k->ramp_from = 1u + (c->gain_tlm[0] >> 24 & 0x7fu);
            const uint32_t want = k->ramp_from - 1u + (uint32_t)((now - k->ramp_t0 - 9000000u) / 1000u) / k->ramp_ms;
            const uint32_t down = want <= 43u ? want : want <= 43u + 1000u / k->ramp_ms ? 43u : S2_RXGAIN_AUTO;
            if (down != c->gain_down) {
                fpvos_rx_stats rs;
                pthread_mutex_lock(&c->rx_mu);
                fpvos_rx_get_stats(c->rx, &rs);
                pthread_mutex_unlock(&c->rx_mu);
                printf("join: ramp: %d steps, before: %.1f passes, receiving MCS %d\n", down == S2_RXGAIN_AUTO ? -1 : (int)down,
                       rs.halves > k->halves ? (double)(rs.passes - k->passes) / (double)(rs.halves - k->halves) : -1.0,
                       c->rate.received >= 0 ? k_fpvos_rate[c->rate.received].mcs : -99);
                k->halves = rs.halves;
                k->passes = rs.passes;
                pthread_mutex_lock(&c->a_mu);
                c->gain_down = down;
                c->gain_req = 1;
                pthread_mutex_unlock(&c->a_mu);
            }
        }

        /* The keyframe asked for at the login can get lost, and with intra refresh no other follows: ask while video
         * arrives without a picture. Also ask for the one that join_on_au() waits for. */
        pthread_mutex_lock(&c->au_mu);
        const int wait_key = c->au_wait_key != 0u;
        pthread_mutex_unlock(&c->au_mu);
        if (wait_key && !login && now - k->last_ask >= JOIN_KEY_EVERY_US) {
            k->last_ask = now;
            pthread_mutex_lock(&c->s_mu);
            c->key_runs++;
            fpvos_link_ask_keyframe(&c->link);
            pthread_mutex_unlock(&c->s_mu);
            printf("join: the decoder fell behind: asking for a keyframe (%u)\n", c->key_runs);
        }
        if (!login && now - k->last_key >= JOIN_KEY_EVERY_US) {
            fpvos_rx_stats ks;
            pthread_mutex_lock(&c->rx_mu);
            fpvos_rx_get_stats(c->rx, &ks);
            pthread_mutex_unlock(&c->rx_mu);
            uint64_t vb = ks.video_bytes - k->last_vbytes;
            /* After one with an error the decoder shows the others too, but each refers to it */
            uint32_t good = 0u, seen = 0u, given = 0u, err = 0u;
            if (c->vout) fpvos_video_stats(c->vout, &good, &seen, &given, &err);
            const int spoilt = seen - k->seen >= 5u && good == k->good;
            k->good = good;
            k->seen = seen;
            k->last_vbytes = ks.video_bytes;
            k->last_key = now;
            /* a picture may have come since `now` was read */
            if (spoilt || (vb >= JOIN_KEY_MIN_BYTES &&
                (int64_t)(now - __atomic_load_n(&c->last_video_us, __ATOMIC_RELAXED)) >= (int64_t)JOIN_KEY_EVERY_US)) {
                k->last_ask = now;
                pthread_mutex_lock(&c->s_mu);
                c->key_runs++;
                fpvos_link_ask_keyframe(&c->link);
                pthread_mutex_unlock(&c->s_mu);
                printf("join: %s: asking for a keyframe (%u)\n", spoilt ? "pictures with errors" : "video but no picture", c->key_runs);
            }
        }

        if (now - t_status >= 1000000u) {
            t_status = now;
            fpvos_rx_stats st;
            pthread_mutex_lock(&c->rx_mu);
            fpvos_rx_get_stats(c->rx, &st);
            pthread_mutex_unlock(&c->rx_mu);
            join_ring_when_bad(c, &st, k->last_coded);
            /* Never keep transmitting blind: stop once no bursts arrive on the air unit's rhythm.
             * Decoded blocks are not required (the air unit may send something we cannot read). Our
             * own leakage can look like bursts, but not on rhythm, so demand a tight lock. */
            if (c->heard_us == 0u || (st.bursts_locked != c->heard_n && st.rhythm_locked && st.rms_us < 5.0)) {
                c->heard_n = st.bursts_locked;
                c->heard_us = now;
            } else if (c->live_tx && !c->free_run && now - c->heard_us > JOIN_LOST_US) {
                printf("join: air unit lost for %u s, stopping TX\n", (unsigned)(JOIN_LOST_US / 1000000u));
                fflush(stdout);
                c->end = FPVOS_END_LOST;
                g_stop = 1;
                break;
            }
            /* FPVOS_JOIN_DUMP=FILE: bursts on rhythm but nothing decoded for ~2 s -> record 80 ms, up to 3 times.
             * With --free-run or FPVOS_JOIN_DUMP_NOW: record once, to compare our own TX leakage with the
             * intended replies (and, with an air unit, with its burst). */
            uint32_t dec = c->beacons + c->mac_pkts + aus;
            k->idle_s = (dec == k->last_dec && st.bursts_locked != k->last_lk) ? k->idle_s + 1u : 0u;
            k->last_dec = dec;
            k->last_lk = st.bursts_locked;
            int own = c->free_run || getenv("FPVOS_JOIN_DUMP_NOW") != NULL;
            if (own && t.fires > 50u && c->dump_cnt == 0u) k->idle_s = 2u;
            if (k->idle_s >= 2u && c->dump_path && c->dump_left == 0u && c->dump_cnt < 3u) {
                c->dump_cnt++;
                k->idle_s = 0u;
                printf("join: %s: recording to %s\n", own ? "own TX" : "bursts on rhythm but nothing decoded",
                       c->dump_path);
                __atomic_store_n(&c->dump_left, 80u, __ATOMIC_RELEASE);
            }
            uint64_t blocks = 0u, bad = 0u;
            for (int i = 0; i < FPVOS_RATE_STATS; i++) { blocks += st.coded_blocks[i]; bad += st.coded_bad[i]; }
            const double secs = (double)(now - k->last_osd) / 1e6;
            const int kbps = (int)((double)(st.video_bytes - k->osd_bytes) * 8e-3 / secs + 0.5);
            const int quality = fpvos_rate_quality(blocks - k->osd_blocks, bad - k->osd_bad);
            k->last_osd = now;
            k->osd_bytes = st.video_bytes;
            k->osd_blocks = blocks;
            k->osd_bad = bad;
            /* a session shows DJI's UI all the time, without its O4 parts (preload/stock_osd.c): its menus work */
            const int osd = fpvos_osd_link_tick(&c->osd, kbps, quality);
            fpvos_video_show_ui(c->vout, osd || c->session);
            if (c->session) {
                const int level = (quality + 24) / 25;
                if (level != c->level && now - c->level_us >= JOIN_LEVEL_US) {
                    c->level = level;
                    c->level_us = now;
                }
                if (aus) join_status(c, "green", "Video", "Video", c->level);
                else join_status(c, "amber", "Linking", "Linking", -1);
                fpvos_session_log_cap();
            }
            uint32_t shown = 0u, verr = 0u;
            if (c->vout) fpvos_video_stats(c->vout, NULL, &shown, NULL, &verr);
            char gstr[40], sstr[40];
            if (c->comb_ants == 4) {
                snprintf(gstr, sizeof gstr, "-%u/-%u/-%u/-%u",
                         2u * (c->gain_tlm[0] >> 24 & 0x7fu), 2u * (c->gain_tlm[1] >> 24 & 0x7fu),
                         2u * (c->gain_tlm[2] >> 24 & 0x7fu), 2u * (c->gain_tlm[3] >> 24 & 0x7fu));
                snprintf(sstr, sizeof sstr, "%u/%u/%u/%u%s%x",
                         (c->comb_tlm & 0xffffu) * 100u >> 15, (c->comb_tlm >> 16) * 100u >> 15,
                         (c->comb_tlm2 & 0xffffu) * 100u >> 15, (c->comb_tlm2 >> 16) * 100u >> 15,
                         c->comb_excl ? " excl=" : "", c->comb_excl);
                if (!c->comb_excl) sstr[strlen(sstr) - 1] = '\0';
            } else {
                snprintf(gstr, sizeof gstr, "-%u/-%u",
                         2u * (c->gain_tlm[0] >> 24 & 0x7fu), 2u * (c->gain_tlm[1] >> 24 & 0x7fu));
                snprintf(sstr, sizeof sstr, "%u/%u",
                         (c->comb_tlm & 0xffffu) * 100u >> 15, (c->comb_tlm >> 16) * 100u >> 15);
            }
            printf("join: t=%3llus %s seq=%u | fire=%u miss=%u late=%u wd=%u wait=%u slots=%u/%u | "
                   "ul=%.1f au=%u bcn=%u peer=%08x mac=%u %s T=%.2fus rms=%.2fus ovf=%u logins=%u bursts=%llu/%llu miss=%llu vbytes=%llu shown=%u vdrop=%u verr=%u peak=%.0f gain=%s sum=%s bad=%llu/%llu,%llu/%llu,%llu/%llu,%llu/%llu,%llu/%llu passes=%.1f base=%llu/%llu,%llu/%llu gaps=%llu late=%llu again=%llu bins=%llu words=%llu/%llu track=%u%s link=%dkbps/%d%% ask=%u falls=%u\n",
                   (unsigned long long)((now - k->t0) / 1000000u), login ? "LOGIN" : "LINK",
                   t.consume_seq, t.fires, t.misses, t.late, t.wd_trips, t.last_wait,
                   t.slot_state[0], t.slot_state[1], c->ul_meas_us, aus, c->beacons, c->ap_peer, c->mac_pkts,
                   st.rhythm_locked ? "LOCK" : "unlk", st.cycle_us, st.rms_us, c->rxq_ovf, logins,
                   (unsigned long long)st.bursts_locked, (unsigned long long)st.bursts_detected,
                   (unsigned long long)st.bursts_missing, (unsigned long long)st.video_bytes, shown, c->au_drops, verr,
                   st.bursts_locked > k->peak_n ? (double)(st.peak_sum - k->peak_sum) / (double)(st.bursts_locked - k->peak_n) : 0.0,
                   gstr, sstr,
                   (unsigned long long)st.coded_bad[0], (unsigned long long)st.coded_blocks[0],
                   (unsigned long long)st.coded_bad[1], (unsigned long long)st.coded_blocks[1],
                   (unsigned long long)st.coded_bad[2], (unsigned long long)st.coded_blocks[2],
                   (unsigned long long)st.coded_bad[3], (unsigned long long)st.coded_blocks[3],
                   (unsigned long long)st.coded_bad[4], (unsigned long long)st.coded_blocks[4],
                   st.halves > k->halves_n ? (double)(st.passes - k->passes_sum) / (double)(st.halves - k->halves_n) : 0.0,
                   (unsigned long long)st.coded_bad[5], (unsigned long long)st.coded_blocks[5],
                   (unsigned long long)st.coded_bad[6], (unsigned long long)st.coded_blocks[6],
                   (unsigned long long)st.mac_missing, (unsigned long long)st.mac_late, (unsigned long long)st.mac_resent,
                   (unsigned long long)st.slots_bins, (unsigned long long)st.slots_words, (unsigned long long)st.slots_ok,
                   c->track & ~S2_FIQ_TRACK_REPLIES, c->track & S2_FIQ_TRACK_REPLIES ? "+replies" : "",
                   kbps, quality, c->rate.requests, k->falls);
            k->peak_n = st.bursts_locked;
            k->peak_sum = st.peak_sum;
            k->halves_n = st.halves;
            k->passes_sum = st.passes;
            if (!k->clip_told && st.bursts_locked > 100u && st.bursts_clipped * 2u > st.bursts_locked) {
                k->clip_told = 1;
                const uint32_t d0 = c->gain_tlm[0] >> 24 & 0x7fu, d1 = c->gain_tlm[1] >> 24 & 0x7fu;
                const int at_floor = (d0 >= FPVOS_GAIN_MAX_DOWN || d1 >= FPVOS_GAIN_MAX_DOWN);
                const char *hint = c->gain_ant >= 2u ? "try --ant=1"
                                 : (at_floor && !c->fem_lna_bypass) ? "RFIC at max attenuation: try --fem-lna-bypass or increase antenna separation"
                                 : c->fem_lna_bypass ? "FEM LNA bypass active; increase antenna separation"
                                 : "the gain control should have prevented it";
                printf("join: warning: the receiver is overdriven (%llu of %llu bursts clipped, gain=-%u/-%u dB, fem_byp=0x%02x): %s\n",
                       (unsigned long long)st.bursts_clipped, (unsigned long long)st.bursts_locked,
                       2u * d0, 2u * d1, (unsigned)c->fem_lna_bypass, hint);
            }
            fflush(stdout);
        }
    }
    return NULL;
}

/* Read-only parser for factory Goggles 3 Band 4 per-antenna gain flatness trims from
 * /cali/sdr/nvram/amt.bin (overridable via FPVOS_AMT_BIN for host/bench testing). Never writes. */
static int join_load_amt_b4(uint32_t freq_mhz, fpvos_amt_b4_trims *out) {
    const char *path = getenv("FPVOS_AMT_BIN");
    if (!path || !path[0]) path = TG_S2DSP_AMT_NVRAM_PATH;
    FILE *f = fopen(path, "rb");
    if (!f) {
        (void)fpvos_amt_parse_b4_payload(NULL, 0u, (int)freq_mhz, out);
        return 0;
    }
    uint8_t buf[FPVOS_AMT_B4_MIN_BYTES];
    size_t got = fread(buf, 1u, sizeof buf, f);
    fclose(f);
    return fpvos_amt_parse_b4_file_buf(buf, got, (int)freq_mhz, out);
}

/* --rxdfe-report: the receiver's DC removal, IQ correction, factory Band 4 trims, live RFIC gain indices,
 * and external FEM GPIO state. Strictly read-only. Stops at the first failed read: the radio waits for us. */
static void join_rxdfe_report(uint32_t freq_mhz, const fpvos_amt_b4_trims *host_amt) {
    uint32_t idx[2], st[7], dcw, cal[FPVOS_RXDFE_CAL_WORDS], snap[8];
    if (s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_CTRL_BASE + 0xc0u, snap, sizeof snap, 1000) == 0 &&
        (snap[0] | snap[1] | snap[2] | snap[3])) {
        printf("join: rxdfe live snap: w39=[%08x %08x %08x %08x] ring=[%08x %08x %08x %08x]\n",
               snap[0], snap[1], snap[2], snap[3], snap[4], snap[5], snap[6], snap[7]);
    }
    if (s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_RXDFE_IDX_AXI, idx, sizeof idx, 1000) != 0) goto fail;
    for (uint32_t p = 0u; p < 4u; p++) {
        uint32_t d[FPVOS_RXDFE_DESC_WORDS];
        fpvos_rxdfe_info r;
        const uint32_t next = (idx[p / 2u] >> ((p & 1u) * 16u)) & 0xffffu;
        if (s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_RXDFE_DESC_AXI + fpvos_rxdfe_last_off(p, next), d, sizeof d, 1000) != 0)
            goto fail;
        fpvos_rxdfe_decode(d, &r);
        printf("join: rxdfe path %u: DC removal %s (start %d %d), IQ correction %s (g0=%u g1=%d mode=%u c=%x %x %x %x coeff=%x) out=%u sh=%u/%u/%u/%u\n", p,
               r.dc_bypass ? "bypassed" : "on", r.dc_i, r.dc_q,
               r.iq_bypass == 3u ? "bypassed" : r.iq_bypass ? "half on" : "on",
               r.g0, r.g1, r.iq_mode, r.c00, r.c01, r.c10, r.c11, r.coeff,
               r.out_mode, r.sh0, r.sh1, r.sh2, r.sh3);
        printf("join: rxdfe path %u: w5=%08x w6=%08x w7=%08x w8=%08x w9=%08x w10=%08x w11=%08x w12=%08x w13=%08x w32=%08x w39=%08x\n",
               p, d[5], d[6], d[7], d[8], d[9], d[10], d[11], d[12], d[13], d[32], d[39]);
    }
    if (s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_CARRIER_STATE_AXI, st, sizeof st, 1000) != 0 ||
        s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_CARRIER_DC_AXI, &dcw, sizeof dcw, 1000) != 0) goto fail;
    printf("join: rxdfe carrier 0: state [0]=%u [2]=%u [14]=%u, DC flag %u\n",
           st[0] & 0xffu, (st[0] >> 16) & 0xffu, (st[3] >> 16) & 0xffu, dcw & 0xffu);
    {
        uint32_t l1c_ctl[2] = { 0u, 0u };
        if (s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_CTRL_BASE + 0x94u, l1c_ctl, sizeof l1c_ctl, 1000) == 0) {
            printf("join: rxdfe l1c guard: ctl=0x%x last_w6=0x%08x\n", l1c_ctl[0], l1c_ctl[1]);
        }
    }
    if (s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_IQ_CAL_SHM, cal, sizeof cal, 1000) != 0) goto fail;
    for (uint32_t b = 0u; b < FPVOS_RXDFE_CAL_BANDS; b++) {
        printf("join: rxdfe boot calibration band %u:", b);
        for (uint32_t a = 0u; a < 4u; a++) {
            fpvos_rxdfe_cal k;
            fpvos_rxdfe_cal_entry(cal, b, a, &k);
            printf(" ant%u %s g0=%u g1=%d mode=%u%s", a, k.valid ? "valid" : "not valid", k.g0, k.g1, k.mode, a < 3u ? "," : "\n");
        }
    }
    {
        uint32_t nv_off_w = 0u, gwords[4] = { 0u }, gtbl_ptr = 0u, gtbl[FPVOS_GAIN_TABLE_STEPS] = { 0u }, fem[2] = { 0u, 0u };
        if (s2_bridge_read_shm((uint32_t)TG_S2DSP_RF_NVRAM_BASE + (uint32_t)TG_S2DSP_RF_NVRAM_B4_RX_OFF,
                               &nv_off_w, sizeof nv_off_w, 1000) == 0) {
            int8_t off[4];
            fpvos_rfnvram_b4_rx_off(nv_off_w, off);
            printf("join: rf_nvram Band 4 rx_off: [%+d,%+d,%+d,%+d]\n", off[0], off[1], off[2], off[3]);
        }
        if (s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_RX_GAIN_WORD, gwords, sizeof gwords, 1000) == 0 &&
            s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_RX_GAIN_TABLE_PTR, &gtbl_ptr, sizeof gtbl_ptr, 1000) == 0 &&
            gtbl_ptr >= 0x73002b54u && gtbl_ptr <= 0x73003000u && (gtbl_ptr & 3u) == 0u &&
            s2_bridge_read_shm(gtbl_ptr, gtbl, sizeof gtbl, 1000) == 0) {
            printf("join: rfic stock rx gain (tbl=0x%08x):", gtbl_ptr);
            for (uint32_t a = 0u; a < 4u; a++) {
                uint32_t byte = (gwords[a] >> 17) & 0xffu, k = 0u;
                while (k < FPVOS_GAIN_TABLE_STEPS && (gtbl[k] & 0xffu) != byte) k++;
                printf(" ant%u=0x%02x(idx=%d)%s", a, byte, k < FPVOS_GAIN_TABLE_STEPS ? (int)k : -1, a < 3u ? "," : "\n");
            }
        }
        if (s2_bridge_read_shm((uint32_t)TG_S2DSP_RF_GPIO_BANK1_MMIO, fem, sizeof fem, 1000) == 0) {
            uint8_t byp = fpvos_fem_lna_bypass_bits(fem[1]);
            printf("join: fem gpio: bank1=0x%02x bank2=0x%02x lna_bypass=0x%02x (%s)\n",
                   fem[0] & 0xffu, fem[1] & 0xffu, (unsigned)byp, byp ? "BYPASS" : "high-gain");
        }
        fpvos_amt_b4_trims amt;
        if (host_amt && host_amt->valid) {
            amt = *host_amt;
        } else {
            uint8_t pay[FPVOS_AMT_B4_PAY_MIN];
            if (s2_bridge_read_shm((uint32_t)TG_S2DSP_AMT_SHM_BASE, pay, sizeof pay, 1000) == 0) {
                (void)fpvos_amt_parse_b4_payload(pay, sizeof pay, (int)freq_mhz, &amt);
            } else {
                amt.valid = 0u;
            }
        }
        if (amt.valid) {
            printf("join: amt.bin Band 4 (%u MHz): lna_on=[%+d,%+d,%+d,%+d] lna_byp=[%+d,%+d,%+d,%+d] step=[%u,%u,%u,%u] bin=[%u,%u,%u,%u]\n",
                   freq_mhz, amt.lna_on[0], amt.lna_on[1], amt.lna_on[2], amt.lna_on[3],
                   amt.lna_bypass[0], amt.lna_bypass[1], amt.lna_bypass[2], amt.lna_bypass[3],
                   amt.step_mhz[0], amt.step_mhz[1], amt.step_mhz[2], amt.step_mhz[3],
                   amt.bin_idx[0], amt.bin_idx[1], amt.bin_idx[2], amt.bin_idx[3]);
        } else {
            printf("join: amt.bin Band 4 (%u MHz): unavailable\n", freq_mhz);
        }
    }
    return;
fail:
    printf("join: rxdfe report: read failed\n");
}

/* A few rounds in which the modem looks for the air unit by itself, if its symbols 0 are known. 1: it follows the bursts, and
 * will find them again after a loss. Else the receiver is back at samples; -1: they are not known. */
static int join_seek(join_ctx *c, uint32_t sel, int tries, int *err, uint32_t *slots) {
    const uint64_t t0 = join_now_us();
    fpvos_rx_stats was, st;
    int found = 0;
    pthread_mutex_lock(&c->rx_mu);
    const int known = fpvos_rx_takes_resampled(c->rx) && fpvos_rx_use_search(c->rx, 1);
    if (known) fpvos_rx_use_bins(c->rx, FPVOS_RX_WORDS);
    fpvos_rx_get_stats(c->rx, &was);
    pthread_mutex_unlock(&c->rx_mu);
    if (!known) {
        printf("join: this air unit is not known yet, starting from samples\n");
        return -1;
    }
    for (int i = 0; !found && !g_stop && i < tries; i++) {
        uint32_t got = 0u;
        *err = s2_bridge_stream_duplex(sel | S2_STREAM_F_DDC, JOIN_SEEK_FRAMES, join_lock_cb, c, join_order_cb, c, &g_stop, &got, 3000);
        *slots += got;
        if (*err != 0) break;
        usleep(5000);
        pthread_mutex_lock(&c->rx_mu);
        fpvos_rx_get_stats(c->rx, &st);
        found = fpvos_rx_rhythm(c->rx)->locked && st.bursts_locked > was.bursts_locked;
        fpvos_rx_use_bins(c->rx, FPVOS_RX_WORDS); /* every stream needs its order */
        pthread_mutex_unlock(&c->rx_mu);
    }
    pthread_mutex_lock(&c->rx_mu);
    fpvos_rx_get_stats(c->rx, &st);
    if (!found) (void)fpvos_rx_use_search(c->rx, 0), fpvos_rx_use_bins(c->rx, FPVOS_RX_SAMPLES);
    pthread_mutex_unlock(&c->rx_mu);
    printf("join: the modem %s after %.0f ms: %llu blocks of searching, %llu with data, %llu bursts\n", found ? "has the air unit" : "found nothing",
           (double)(join_now_us() - t0) / 1000.0, (unsigned long long)(st.slots_seek - was.slots_seek),
           (unsigned long long)(st.slots_words - was.slots_words), (unsigned long long)(st.bursts_locked - was.bursts_locked));
    return found;
}

/* join --assets=DIR [--bind] [--channel=N] [--tx-gain=0x80] [--live-tx] [--ant=auto|N]
 *      [--dl-hz=HZ] [--ul-rel=HZ] [--chan-off=HZ] [--conj] [--latency=TICKS] [--ul-us=US]
 *      [--slots=A,B] [--seconds=N] [--mcs=N|auto[:MAX]] [--no-seek] [--no-both]
 * Without --live-tx (DRYRUN) the scheduler splices a benign no-op RFC program and never enables
 * TXDFE or the RFIC TX chain; slots are still refilled so the whole timing/refill path runs. */
int cmd_join(int argc, char **argv) {
    const char *assets = NULL;
    int bind = 0, live = 0, ok = 1;
    uint8_t ch = (uint8_t)TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
    uint8_t gain = AR8030_S2_TX_GAIN_SAFE_MIN;
    uint32_t ant = 0xffu, secs = 0u;
    int32_t lat = AR8030_S2_RFC_START_LATENCY_TICKS;
    uint32_t slots[2] = { S2_TX_SLOT0, S2_TX_SLOT1 };
    ar8030_s2_rfc_tx_fe_opts fe;
    memset(&fe, 0, sizeof fe);
    /* Goggles 3 5.8 GHz Band-4 Bank-1 external FEM: Ch0 PA TX = 0x57, RX restore = 0x4b */
    fe.fem_bank1_en = 1u;
    fe.fem_bank1_tx = 0x57u;
    fe.fem_bank1_rx = 0x4bu;
    fe.rx_mute = 1u; /* the video after our reply comes out cleaner (s2-docs 07) */
    join_ctx *c = calloc(1, sizeof *c);
    if (!c) return 1;
    c->carrier_hz = JOIN_CARRIER_HZ;
    c->fall_want = c->say_fall = -1;
    c->fall_limit = getenv("FPVOS_FALL_AT") ? (uint32_t)strtoul(getenv("FPVOS_FALL_AT"), NULL, 0) & 31u : 0u;
    c->tx_rms = 500.0f;
    c->ul_us = 3298.0 - FPVOS_REPLY_LEAD_US;
    (void)fpvos_rate_parse(&c->rate, "auto"); /* --mcs= is for the bench */
    join_fill_args(argc, argv, &ok, &assets, &bind, &ch, &gain, &live, &ant, &c->carrier_hz, &lat, &c->ul_us, slots, &secs, &fe, &c->rate);
    /* Receive from the radio's IQ dump ring with the stock search held, so without its 8 ms pauses. */
    const char *re = getenv("FPVOS_RING");
    const char *dc_env = getenv("FPVOS_HW_DCOC");
    const char *iq_env = getenv("FPVOS_HW_IQMC");
    uint32_t stream_f = (ant < 4u && !(re && re[0] == '0')) ? S2_STREAM_F_RING | S2_STREAM_F_HOLD : 0u;
    if (dc_env && dc_env[0] == '0') stream_f |= S2_STREAM_F_DCOC_OFF;
    if (iq_env && iq_env[0] == '0') stream_f |= S2_STREAM_F_IQMC_OFF;
    if (getenv("FPVOS_AMT_TRIM") && atoi(getenv("FPVOS_AMT_TRIM")) != 0) g_join_amt_trim = 1;
    c->fem_lna_bypass = g_join_fem_lna_bypass;
    c->amt_trim_en = g_join_amt_trim;
    if (c->fem_lna_bypass) {
        if (!fe.fem_bank2_en) {
            fe.fem_bank2_en = 1u;
            fe.fem_bank2_tx = 0x01u;
            fe.fem_bank2_rx = (uint8_t)(0x02u | c->fem_lna_bypass);
        } else {
            fe.fem_bank2_rx = (uint8_t)(fe.fem_bank2_rx | c->fem_lna_bypass);
        }
    }
    int comb_ants = 2;
    const char *lite_env = getenv("FPVOS_L1C_LITE");
    int l1c_lite = (lite_env && atoi(lite_env) != 0);
    int lat_explicit = 0;
    c->seek = !bind; /* what is known is the air unit from before */
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--free-run")) c->free_run = 1;
        else if (!strcmp(argv[i], "--no-seek")) c->seek = 0;
        else if (!strcmp(argv[i], "--no-both")) comb_ants = 1;
        else if (!strcmp(argv[i], "--both")) comb_ants = 2;
        else if (!strcmp(argv[i], "--four") || !strcmp(argv[i], "--quad")) comb_ants = 4;
        else if (!strncmp(argv[i], "--ants=", 7)) {
            int na = atoi(argv[i] + 7);
            if (na == 1 || na == 2 || na == 4) comb_ants = na;
            else { fprintf(stderr, "join: --ants=1|2|4\n"); ok = 0; }
        }
        else if (!strcmp(argv[i], "--l1c-lite")) l1c_lite = 1;
        else if (!strncmp(argv[i], "--latency=", 10)) lat_explicit = 1;
    }
    if (l1c_lite && !lat_explicit) lat = (int32_t)TG_S2DSP_L1C_LITE_RFC_LATENCY_TICKS;
    c->comb_ants = comb_ants;
    c->secs = secs;
    c->live_tx = live;
    c->session = argc > 2 && !strcmp(argv[2], "--session");
    c->channel = ch;
    c->end = FPVOS_END_STOPPED;
    c->dump_path = getenv("FPVOS_JOIN_DUMP");
    c->ring_path = getenv("FPVOS_JOIN_RING");
    if (c->ring_path) {
        const char *rn = getenv("FPVOS_JOIN_RING_N");
        c->ring_n = rn ? (uint32_t)atoi(rn) : 600u; /* 64 KB each: the goggles have ~120 MB free */
        if (c->ring_n < 16u) c->ring_n = 16u;
        if (c->ring_n > 1000u) c->ring_n = 1000u;
        c->iqring = malloc((size_t)c->ring_n * S2_FIQ_SLOT_BYTES);
        const char *rb = getenv("FPVOS_JOIN_RING_BAD"), *pr = getenv("FPVOS_JOIN_PROBE");
        const int up = pr ? atoi(pr) : 0;
        if (pr && c->iqring && up > 6 && up <= 11) {
            c->probe = PROBE_WAIT;
            c->probe_mcs = up;
            c->seek = 0; /* while the modem searches by itself, the DSP cannot be told to go back to samples */
            printf("join: ring: %u slots for %s with a probe of MCS %d\n", c->ring_n, c->ring_path, up);
        } else if (rb && c->iqring) {
            c->ring_bad = atoi(rb);
            c->ring_waits = 1;
            printf("join: ring: %u slots for %s once %d %% of the blocks fail\n", c->ring_n, c->ring_path, c->ring_bad);
        } else if (c->iqring) {
            c->ring_on = 1u;
            printf("join: ring: keeping the last %u FIQ slots (%u MB) for %s\n", c->ring_n,
                   (unsigned)(((size_t)c->ring_n * S2_FIQ_SLOT_BYTES) >> 20), c->ring_path);
        } else {
            c->ring_path = NULL;
        }
    }
    g_jp_on = getenv("FPVOS_JOIN_PROF") != NULL;

    if (c->free_run && live && (secs == 0u || secs > 3u)) {
        fprintf(stderr, "join: --free-run with --live-tx requires --seconds=1..3 (bench scheduler test)\n");
        ok = 0;
    }
    if (ant == 2u || ant == 3u || g_join_spi_port == AR8030_S2_RX_5G_SPI_PORT) fe.rx_mute = 0u; /* it is for ant 0 and 1 */
    if (comb_ants == 4 && l1c_lite) fe.rx_off = 1u; /* RFIC1 hosts ANT2/3 RX + 5.8 GHz TX: mute ANT2/3 during TX */
    if (comb_ants == 4 && stream_f && fe.rx_mute) stream_f |= S2_STREAM_F_QUAD;
    else if (comb_ants == 2 && stream_f && ant < 2u && fe.rx_mute) stream_f |= S2_STREAM_F_BOTH;
    if (!ok || !assets || lat < -100000 || lat > 4 * 122880 || c->ul_us < 0.0 || c->ul_us > 20000.0) {
        fprintf(stderr, "usage: fpvos_view join --assets=DIR [--bind] [--channel=N] [--tx-gain=0x80] [--live-tx]\n"
                        "         [--ant=auto|N] [--dl-hz=HZ] [--ul-rel=HZ] [--chan-off=HZ] [--conj] [--latency=TICKS]\n"
                        "         [--ul-us=US] [--slots=A,B] [--seconds=N] [--mcs=-1|0|3|5|6|8|10|auto[:MAX]] [--no-rx-mute] [--no-seek] [--no-both|--both|--quad|--ants=1|2|4] [--rxdfe-report] [--amt-trim] [--fem-lna-bypass[=MASK]]\n");
        free(c);
        return 2;
    }
    c->slot_addr[0] = slots[0];
    c->slot_addr[1] = slots[1];
    c->slot_for = -1;

    uint8_t ground[4] = { 0 }, air[4] = { 0 };
    int have_ground = 0, have_air = 0;
    snprintf(c->pair_path, sizeof c->pair_path, "%s/pair", assets);
    join_pair_load(c, ground, air, &have_ground, &have_air);
    if (!have_ground) {
        fprintf(stderr, "join: no address\n");
        free(c);
        return 1;
    }
    fpvos_link_init(&c->link, ground, ch, bind, (uint8_t)(join_now_us() >> 16));
    if (have_air && !bind) {
        memcpy(c->link.air, air, 4u);
        c->link.have_air = 1;
    }

    int rc = 1;
    (void)fpvos_osd_link_open(&c->osd, fpvos_run_root());
    pthread_mutex_init(&c->rx_mu, NULL);
    pthread_mutex_init(&c->q_mu, NULL);
    pthread_cond_init(&c->q_cv, NULL);
    pthread_mutex_init(&c->s_mu, NULL);
    pthread_mutex_init(&c->a_mu, NULL);
    pthread_mutex_init(&c->au_mu, NULL);
    pthread_cond_init(&c->au_cv, NULL);
    c->burst = calloc(1u, FPVOS_SLOT_MSG_AT);
    c->rxq = malloc((size_t)JOIN_RXQ_SLOTS * S2_FIQ_SLOT_BYTES);
    int mem_ok = c->burst && c->rxq;

    size_t ap_len = 0, l1c_len = 0;
    int ap_standalone = 1;
    uint8_t *ap_hook = mem_ok ? fpvos_load_ap_image(&ap_len, &ap_standalone) : NULL;
    uint8_t *l1c_hook = mem_ok ? load_asset_file(l1c_lite ? "fpvos_l1c_standalone.bin" : "fpvos_l1c_hook.bin",
                                                 l1c_lite ? 65536u : 4096u, &l1c_len) : NULL;
    int loaded = 0;
    pthread_t rx_thr, au_thr;
    int rx_thr_ok = 0, au_thr_ok = 0;

    if (ap_hook && l1c_hook) {
        s2_load_plan plan;
        memset(&plan, 0, sizeof plan);
        plan.ap_hook = ap_hook;
        plan.ap_hook_len = ap_len;
        plan.ap_standalone = ap_standalone;
        if (l1c_lite) {
            plan.l1c_standalone = l1c_hook;
            plan.l1c_standalone_len = l1c_len;
        } else {
            plan.l1c_hook = l1c_hook;
            plan.l1c_hook_len = l1c_len;
            plan.widen_5g_band = 1;
        }
        loaded = (fpvos_radio_load(&plan, &g_stop) == 0);
    }
    int tuned = 0;
    uint32_t freq_mhz = open8030_channel_freq_khz(ch) / 1000u;
    if (join_load_amt_b4(freq_mhz, &c->amt_trims)) {
        printf("join: amt.bin Band 4 (%u MHz): lna_on=[%+d,%+d,%+d,%+d] lna_byp=[%+d,%+d,%+d,%+d] step=[%u,%u,%u,%u] bin=[%u,%u,%u,%u]\n",
               freq_mhz, c->amt_trims.lna_on[0], c->amt_trims.lna_on[1], c->amt_trims.lna_on[2], c->amt_trims.lna_on[3],
               c->amt_trims.lna_bypass[0], c->amt_trims.lna_bypass[1], c->amt_trims.lna_bypass[2], c->amt_trims.lna_bypass[3],
               c->amt_trims.step_mhz[0], c->amt_trims.step_mhz[1], c->amt_trims.step_mhz[2], c->amt_trims.step_mhz[3],
               c->amt_trims.bin_idx[0], c->amt_trims.bin_idx[1], c->amt_trims.bin_idx[2], c->amt_trims.bin_idx[3]);
    }
    {
        int8_t trim01[2] = { 0, 0 };
        fpvos_amt_residual_trim(&c->amt_trims, c->fem_lna_bypass != 0u, c->amt_trim_en, trim01);
        if (trim01[0] || trim01[1] || c->fem_lna_bypass) {
            c->gain_ctl = fpvos_rxgain_ctl_pack(trim01[0], trim01[1], c->fem_lna_bypass);
            printf("join: rxgain ctl: trim=[%+d,%+d] fem_lna_bypass=0x%02x\n",
                   trim01[0], trim01[1], (unsigned)c->fem_lna_bypass);
        }
    }
    s2_rx_stats rst;
    memset(&rst, 0, sizeof rst);
    if ((tuned = loaded && s2_bridge_tune_5g(freq_mhz, 0x104u, &rst, 5000) == 0)) {
        fpvos_rx_config rcfg;
        memset(&rcfg, 0, sizeof rcfg);
        const int own_dsp = fpvos_dsp_image_load() == 0;
        rcfg.assets_dir = assets;
        rcfg.workers = JOIN_RX_WORKERS;
        rcfg.worker_nice = JOIN_RX_NICE;
        rcfg.on_au = join_on_au;
        if (getenv("FPVOS_VIDEO_SAVE")) rcfg.video_save = fopen(getenv("FPVOS_VIDEO_SAVE"), "wb");
        rcfg.on_beacon = join_on_beacon;
        rcfg.on_mac = join_on_mac;
        rcfg.on_osd = join_on_osd;
        rcfg.cb_ctx = c;
        c->vout = fpvos_video_open(FPVOS_CODEC_HEVC, 1920, 1080, c->session ? FPVOS_GUI_HIDE_BACK : FPVOS_GUI_HIDE);
        if (!c->vout) fprintf(stderr, "join: warning: VC8000D video_out unavailable\n");
        else au_thr_ok = pthread_create(&au_thr, NULL, join_au_worker, c) == 0;
        if (c->session && !c->vout) c->end = FPVOS_END_SCREEN;
        c->rx = c->end == FPVOS_END_STOPPED ? fpvos_rx_create(&rcfg) : NULL;
        static uint32_t maps[FPVOS_MAPS_WORDS];
        if (c->rx && own_dsp) {
            fpvos_rx_maps(c->rx, maps);
            fpvos_rx_use_maps(c->rx, s2_bridge_dsp_maps(maps, FPVOS_MAPS_WORDS));
        }
        /* An air unit in bind mode sends 2.5 MHz half-clock bursts (11,267.8 us cycle,
         * docs/architecture.md), which the 5 MHz receiver never locks to. Probe for them
         * on the same slots so a missing lock is reported as bind mode instead of "no air unit". */
        fpvos_rx_config bcfg;
        memset(&bcfg, 0, sizeof bcfg);
        bcfg.mode_2m5 = 1;
        c->rx_bind = c->rx ? fpvos_rx_create(&bcfg) : NULL;
        rx_thr_ok = c->rx && pthread_create(&rx_thr, NULL, join_rx_worker, c) == 0;
    }

    /* 1. Lock the TDD rhythm on the VTX downlink. */
    int locked = 0, bind_mode = 0;
    fpvos_rx_stats bst;
    memset(&bst, 0, sizeof bst);
    uint32_t lock_slots = 0u;
    const int lock_tries = c->session ? JOIN_LOCK_TRIES_SESSION : JOIN_LOCK_TRIES;
    if (c->session && tuned) {
        fpvos_video_show_ui(c->vout, 1);
        join_status(c, "amber", "Waiting for the air unit", "Waiting", -1);
    }
    int lock_err = 0;
    /* The modem finds the bursts itself, if this air unit is known. Else, or if it finds none: samples, as below. */
    const int seek = c->seek && rx_thr_ok && stream_f;
    int asked = seek ? join_seek(c, ant | stream_f, JOIN_SEEK_TRIES, &lock_err, &lock_slots) : -1;
    locked = asked > 0;
    for (int tries = 0; rx_thr_ok && !locked && !bind_mode && !g_stop && tries < lock_tries; tries++) {
        uint32_t got = 0u;
        lock_err = s2_bridge_stream_fiq_cb(ant | stream_f, JOIN_LOCK_FRAMES, join_lock_cb, c, &g_stop, &got, 5000);
        lock_slots += got;
        if (lock_err != 0) break;
        while (!g_stop) { /* let the decoder drain */
            pthread_mutex_lock(&c->q_mu);
            int empty = (c->rxq_head == c->rxq_tail);
            pthread_mutex_unlock(&c->q_mu);
            if (empty) break;
            usleep(1000);
        }
        pthread_mutex_lock(&c->rx_mu);
        const ar8030_rhythm_tracker *rt = fpvos_rx_rhythm(c->rx);
        locked = rt && rt->locked;
        if (!locked && c->rx_bind) {
            fpvos_rx_get_stats(c->rx_bind, &bst);
            bind_mode = bst.rhythm_locked;
        }
        pthread_mutex_unlock(&c->rx_mu);
        /* Switched on after us? Then the modem can take over now. If not, once more from samples: the rhythm has aged. */
        if (locked && asked == 0) {
            asked = 1;
            locked = join_seek(c, ant | stream_f, JOIN_SEEK_AGAIN, &lock_err, &lock_slots) > 0;
            if (lock_err != 0) break;
            if (!locked) tries = 0;
        }
    }
    pthread_mutex_lock(&c->rx_mu); /* the probe is for the lock phase only */
    if (c->rx_bind) fpvos_rx_destroy(c->rx_bind);
    c->rx_bind = NULL;
    pthread_mutex_unlock(&c->rx_mu);
    if (bind_mode) {
        printf("join: air unit is in 2.5 MHz BIND MODE (half-clock bursts, T=%.1f us rms=%.2f us, %llu bursts)\n"
               "join: our replies are for the 5 MHz rhythm: not transmitting.\n"
               "join: take the air unit out of bind mode (or power-cycle it) and rerun.\n",
               bst.cycle_us, bst.rms_us, (unsigned long long)bst.bursts_locked);
        fflush(stdout);
    }
    printf("join: CH %u (%u MHz) %s gain=0x%02x, ground %02x%02x%02x%02x%s, rhythm %s\n",
           ch, freq_mhz, live ? "LIVE-TX Band-4" : "DRYRUN (RF OFF)", gain,
           ground[0], ground[1], ground[2], ground[3], bind ? ", pairing" : "",
           locked ? "LOCKED" : "NOT locked");
    if (!locked && !bind_mode && !g_stop) {
        fpvos_rx_stats ls;
        memset(&ls, 0, sizeof ls);
        if (c->rx) fpvos_rx_get_stats(c->rx, &ls);
        printf("join: no air unit heard: radio %s, receiver %s, stream %s, %u ms received, %llu bursts, strongest %d of 2047\n",
               loaded ? "loaded" : "NOT loaded", rx_thr_ok ? "running" : "NOT running", lock_err ? "BROKEN" : "ok", lock_slots,
               (unsigned long long)ls.bursts_detected, ls.peak_iq);
        if (loaded) s2_dsp_image_report();
    }
    fflush(stdout);

    /* 2. Configure the L1C scheduler. */
    int cfg_ok = 0;
    if (c->free_run && !locked) printf("join: --free-run: synthetic %.1f us cycle (DRYRUN scheduler test)\n", AR8030_TDD_CYCLE_5M_US);
    if (!bind_mode && (locked || c->free_run)) {
        double cyc = AR8030_TDD_CYCLE_5M_US * JOIN_TICKS_PER_US;
        pthread_mutex_lock(&c->rx_mu);
        if (locked) cyc = fpvos_rx_rhythm(c->rx)->cycle_ticks;
        pthread_mutex_unlock(&c->rx_mu);
        s2_sched_cfg sc;
        memset(&sc, 0, sizeof sc);
        sc.period_q8 = (uint32_t)llround(cyc * 256.0);
        sc.lat_total = (uint32_t)(lat + (int32_t)AR8030_S2_PRE_SLOT_ADVANCE);
        sc.burst_ticks = ar8030_s2_txdfe_burst_ticks_at(FPVOS_REPLY_OUT_SAMPLES, FPVOS_REPLY_TX_HZ);
        sc.slot_addr[0] = c->slot_addr[0];
        sc.slot_addr[1] = c->slot_addr[1];
        sc.slot_nsamp[0] = sc.slot_nsamp[1] = FPVOS_REPLY_OUT_SAMPLES;
        static const uint32_t k_noop_spi[2] = { 0x0780u, 0x7c00u };
        static const uint32_t k_noop_desc[7] = {
            0x383c0028u, 0x00000027u, 0x90000000u, 0x0000000au, 0x10000000u, 0x00000001u, 0x00000001u
        };
        ar8030_s2_rfc_tx_prog prog;
        uint32_t td[2][AR8030_S2_TXDFE_DESC_WORDS];
        if (live) {
            cfg_ok = ar8030_s2_build_rfc_tx_prog_ex(g_join_spi_port, g_join_chain_mask, gain, 0x20u, sc.burst_ticks, &fe, &prog) == 0 &&
                     ar8030_s2_build_txdfe_desc(c->slot_addr[0], FPVOS_REPLY_OUT_SAMPLES, 0x50u, td[0]) == 0 &&
                     ar8030_s2_build_txdfe_desc(c->slot_addr[1], FPVOS_REPLY_OUT_SAMPLES, 0x51u, td[1]) == 0 &&
                     ar8030_s2_txdfe_rate(td[0], FPVOS_REPLY_TX_HZ) == 0 && ar8030_s2_txdfe_rate(td[1], FPVOS_REPLY_TX_HZ) == 0;
            if (cfg_ok) { join_dfe_level(td[0]); join_dfe_level(td[1]); }
            sc.flags = S2_SCHED_F_LIVE | S2_SCHED_F_WAIT;
            sc.spi_words = prog.spi_words;
            sc.spi_cnt = prog.spi_count;
            sc.desc_words = prog.desc_words;
            sc.desc_cnt = prog.desc_count;
            sc.txdfe[0] = td[0];
            sc.txdfe[1] = td[1];
        } else {
            cfg_ok = 1;
            sc.flags = 0u; /* no TXDFE, no WAIT patch: the no-op program has no WAIT words */
            sc.spi_words = k_noop_spi;
            sc.spi_cnt = 2u;
            sc.desc_words = k_noop_desc;
            sc.desc_cnt = 7u;
        }
        s2_sched_tlm t;
        cfg_ok = cfg_ok && s2_bridge_sched_config(&sc, &t, 3000) == 0;
        printf("join: scheduler %s: T=%.3f us (q8=%u) lat_total=%u burst=%u slots=0x%08x/0x%08x ul=+%.1f us\n",
               cfg_ok ? "configured" : "CONFIG FAILED", cyc / JOIN_TICKS_PER_US, sc.period_q8,
               sc.lat_total, sc.burst_ticks, c->slot_addr[0], c->slot_addr[1], c->ul_us);
        fflush(stdout);
    }

    /* 3. Epoch loop: a reply in both slots, anchor, then duplex-stream; the modem makes the others. */
    uint64_t t_start = join_now_us();
    c->gain_ant = ant;
    c->gain_down = fe.rx_mute ? S2_RXGAIN_AUTO : 0u; /* the bridge would take our replies for the air unit */
    c->gain_req = !c->free_run;
    int stream_ok = cfg_ok;
    uint32_t epoch_frames = ap_standalone ? S2_DUPLEX_CONTINUOUS : JOIN_EPOCH_FRAMES;
    const char *ef = getenv("FPVOS_JOIN_EPOCH"); /* bench: short epochs to exercise the restart */
    if (ef && strtoul(ef, NULL, 0) >= 500u && strtoul(ef, NULL, 0) <= JOIN_EPOCH_FRAMES)
        epoch_frames = (uint32_t)strtoul(ef, NULL, 0);
    uint32_t epochs = 0u;
    while (cfg_ok && stream_ok && !g_stop) {
        for (int k = 0; k < 2 && stream_ok; k++) {
            uint32_t s = c->next_seq;
            join_first(c);
            stream_ok = s2_bridge_tx_stage_at(c->slot_addr[s & 1u], c->burst, FPVOS_SLOT_MSG_AT, 3000) == 0 &&
                        s2_bridge_sched_ready(s & 1u, s, NULL, 2000) == 0;
            c->next_seq++;
        }
        s2_tx_info txi;
        uint32_t atx = 0u, afr = 0u;
        int have_anchor = 0;
        if (stream_ok && s2_bridge_tx_info(&txi, 2000) == 0) {
            uint32_t now_lin = ar8030_bb28_to_ticks(txi.bb_now);
            uint32_t want = (uint32_t)(((int64_t)now_lin + (int64_t)(JOIN_ANCHOR_LEAD_US * JOIN_TICKS_PER_US)) % JOIN_WRAP);
            pthread_mutex_lock(&c->rx_mu);
            have_anchor = join_predict(c, want, 1, &atx, &afr) == 0;
            const ar8030_rhythm_tracker *rt = fpvos_rx_rhythm(c->rx);
            if (have_anchor && rt && rt->locked)
                afr = fpvos_sched_anchor_word(afr, (uint32_t)llround(rt->cycle_ticks * 256.0));
            pthread_mutex_unlock(&c->rx_mu);
        }
        s2_sched_tlm t;
        if (!have_anchor || s2_bridge_sched_start(atx, afr, c->next_seq - 2u, &t, 2000) != 0) {
            fprintf(stderr, "join: scheduler start failed (anchor=%d)\n", have_anchor);
            break;
        }
        c->tlm_valid = 0;
        c->say_no = c->say_done = 0u; /* the bridge begins anew, but keeps the messages */
        c->say_step = c->say_step == SAY_NEWS ? SAY_GO : SAY_STOP;
        c->say_fall = -1;
        c->track = 0u;
        pthread_mutex_lock(&c->q_mu);
        c->rxq_live = 1;
        pthread_mutex_unlock(&c->q_mu);
        c->last_pkt_us = join_now_us();

        join_ctl ctl = { .c = c, .t0 = t_start };
        pthread_t ctl_thr;
        int ctl_ok = pthread_create(&ctl_thr, NULL, join_ctl_worker, &ctl) == 0;
        /* Whatever this thread does not fetch in time is lost: ahead of all ordinary threads. It sleeps in
         * poll() between slots. */
        struct sched_param rt = { .sched_priority = 2 };
        if (sched_setscheduler(0, SCHED_FIFO, &rt) != 0) (void)setpriority(PRIO_PROCESS, 0, -10);
        uint32_t got = 0u;
        /* Locked: let the DSP resample. The lock phase needs raw samples, it also looks for bind mode. */
        pthread_mutex_lock(&c->rx_mu);
        const uint32_t ddc_f = stream_f && fpvos_rx_takes_resampled(c->rx) ? S2_STREAM_F_DDC : 0u;
        c->use_bins = ddc_f ? FPVOS_RX_WORDS : FPVOS_RX_SAMPLES;
        fpvos_rx_use_bins(c->rx, c->use_bins);
        pthread_mutex_unlock(&c->rx_mu);
        const int stream_timeout_ms = (epoch_frames == S2_DUPLEX_CONTINUOUS)
                                    ? 5000
                                    : (int)(epoch_frames * 2u + 5000u);
        int sr = s2_bridge_stream_duplex(ant | stream_f | ddc_f, epoch_frames, join_fiq_cb, c, join_pull_cb, c,
                                         &g_stop, &got, stream_timeout_ms);
        rt.sched_priority = 0;
        (void)sched_setscheduler(0, SCHED_OTHER, &rt);
        epochs++;
        ctl.stop = 1;
        if (ctl_ok) pthread_join(ctl_thr, NULL);
        if (sr != 0 && !g_stop) {
            fprintf(stderr, "join: duplex stream ended early (%u frames)\n", got);
            stream_ok = 0;
        }
        if (secs && join_now_us() - t_start >= (uint64_t)secs * 1000000u) break;
    }

    s2_sched_tlm fin;
    memset(&fin, 0, sizeof fin);
    if (cfg_ok) {
        (void)s2_bridge_sched_stop(&fin, 2000);
        jp_report();
        printf("join: done epochs=%u fires=%u done=%u misses=%u late=%u wd=%u orders=%u (%u again) video_au=%u rxq_ovf=%u (last_wait=%u hold=%u slots=%u/%u rej=%u)\n",
               epochs, fin.fires, fin.done, fin.misses, fin.late, fin.wd_trips, c->say_no, c->say_again,
               c->video_aus, c->rxq_ovf, fin.last_wait, fin.txdfe_hold, fin.slot_state[0], fin.slot_state[1],
               fin.duplex_rejects);
        s2_dsp_image_report();
        uint32_t flag_w = 0u, info[2] = { 0u, 0u }, irq_sts = 0u, txd[14] = { 0u }, rcmd_tail[3] = { 0u }, rsv[3] = { 0u };
        int ok_f = (s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_ASSERT_FLAG_SHM, &flag_w, 4u, 1000) == 0);
        int ok_i = (s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_ASSERT_INFO_SHM, info, sizeof info, 1000) == 0);
        int ok_q = (s2_bridge_read_shm((uint32_t)TG_S2DSP_TXDFE_IRQ_STS_MMIO, &irq_sts, 4u, 1000) == 0);
        int ok_d = (s2_bridge_read_shm((uint32_t)TG_S2DSP_TXDFE_5G_MMIO + 0x3cu, txd, sizeof txd, 1000) == 0);
        int ok_r = (s2_bridge_read_shm(0x733f83a0u, rcmd_tail, sizeof rcmd_tail, 1000) == 0);
        int ok_v = (s2_bridge_read_shm(0x733f8524u, rsv, sizeof rsv, 1000) == 0);
        uint32_t why[3] = { 0u };
        if (s2_bridge_read_shm(FPVOS_SCHED_BASE + (uint32_t)offsetof(struct fpvos_sched, miss_slot), why, sizeof why, 1000) == 0)
            printf("join: missed cycles: slot not ready=%u (still sending=%u) wrong reply=%u too late for the request=%u (last had %u ticks)\n",
                   why[0] & 0xffffu, why[0] >> 16, why[1], why[2] >> 16, (why[2] & 0xffffu) << 4);
        s2_l1c_stat ls;
        int ok_l = (s2_bridge_l1c_stat(&ls, 1000) == 0);
        if (1) {
            printf("join: diag assert(flag=%u file=0x%x line=0x%x) irq_sts=0x%08x",
                   ok_f ? (flag_w & 0xffu) : 99u, ok_i ? info[0] : 0u, ok_i ? info[1] : 0u,
                   ok_q ? irq_sts : 0u);
            if (ok_d) printf(" txdfe(fsm=0x%x pend=0x%08x db=%u r68=0x%x sts=%u tag=0x%02x)",
                             txd[0], txd[2], txd[10], txd[11], txd[12], txd[13] & 0xffu);
            if (ok_r) printf(" rfc(stock_mid=%u req=0x%08x end=%u last_bb=0x%08x)",
                             rcmd_tail[0], rcmd_tail[1], rcmd_tail[2], fin.last_bb28);
            if (ok_v) printf(" stall(en=0x%08x c44b=%u->%u)", rsv[0], rsv[1], rsv[2]);
            if (ok_l) printf(" l1c(rfc=%u idle=%u iq=%u ipc=%u c44b=%u msg=0x%x bad=%u cfg=0x%x d1c=0x%x b3=0x%x dcnt=%u samp=[%x %x %x %x] ap_ok=%u ap_err=0x%x)",
                             ls.rfc_calls, ls.rfc_idle_slots, ls.iq_frames, ls.ipc_calls, ls.c44b_calls,
                             ls.last_msg_id, ls.bad_banks, ls.rxdfe_cfg0, ls.rxdfe_desc1c, ls.last_banks[3],
                             ls.rfc_last_dcnt, ls.rfc_sample[0], ls.rfc_sample[1], ls.rfc_sample[2],
                             ls.rfc_sample[3], ls.ap_tx_ok, ls.ap_tx_err);
            printf("\n");
        }
        rc = stream_ok || g_stop ? 0 : 1;
    }
    if (c->end == FPVOS_END_STOPPED && !g_stop)
        c->end = !tuned ? FPVOS_END_RADIO : bind_mode ? FPVOS_END_PAIRING : lock_err || !rx_thr_ok ? FPVOS_END_STREAM
               : !locked ? FPVOS_END_NO_AIR_UNIT : FPVOS_END_STREAM;

    if (rx_thr_ok) {
        pthread_mutex_lock(&c->q_mu);
        c->rx_done = 1;
        pthread_cond_signal(&c->q_cv);
        pthread_mutex_unlock(&c->q_mu);
        pthread_join(rx_thr, NULL);
    }
    if (g_join_rxdfe_report && tuned) join_rxdfe_report(freq_mhz, &c->amt_trims);
    /* First of all the stock radio: nothing that can go wrong below may leave ours running. */
    fprintf(stderr, "fpvos_view: restoring stock O4 radio...\n");
    fprintf(stderr, "fpvos_view: stock O4 radio %s\n", fpvos_radio_stock() == 0 ? "is back" : "RESTORE FAILED: reboot the goggles");
    if (c->rx) fpvos_rx_destroy(c->rx);
    if (au_thr_ok) {
        pthread_mutex_lock(&c->au_mu);
        c->au_done = 1;
        pthread_cond_signal(&c->au_cv);
        pthread_mutex_unlock(&c->au_mu);
        pthread_join(au_thr, NULL);
    }
    if (c->vout) {
        uint32_t dec = 0u, push = 0u, back = 0u, err = 0u;
        fpvos_video_stats(c->vout, &dec, &push, &back, &err);
        printf("join: pictures received=%u dropped=%u refused=%u decoded=%u shown=%u errors=%u\n",
               c->video_aus, c->au_drops, c->au_errs, dec, push, err);
        fpvos_video_close(c->vout);
    }
    fpvos_osd_link_close(&c->osd);
    for (uint32_t i = 0; i < JOIN_AUQ; i++) free(c->auq[i].data);
    pthread_mutex_destroy(&c->au_mu);
    pthread_cond_destroy(&c->au_cv);
    if (c->dump_f) fclose(c->dump_f);
    if (c->iqring) {
        join_ring_flush(c, "exit");
        free(c->iqring);
    }
    free(ap_hook);
    free(l1c_hook);

    free(c->burst);
    free(c->rxq);
    pthread_mutex_destroy(&c->rx_mu);
    pthread_mutex_destroy(&c->q_mu);
    pthread_cond_destroy(&c->q_cv);
    pthread_mutex_destroy(&c->s_mu);
    pthread_mutex_destroy(&c->a_mu);
    if (c->session) rc = c->end;
    free(c);
    return rc;
}
