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
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_cp_mrc.h"
#include "fpvos_tx_cal.h"
#include "fpvos_tx_pwr.h"
#include "fpvos_tx_sched.h"
#include "ar8030_burst.h"
#include "ar8030_tx.h"
#include "fpvos_ground.h"
#include "fpvos_latency.h"
#include "fpvos_link.h"
#include "fpvos_air.h"
#include "fpvos_air_set.h"
#include "fpvos_apply.h"
#include "fpvos_bind.h"
#include "fpvos_channels.h"
#include "fpvos_hop.h"
#include "fpvos_l1c_lite.h"
#include "fpvos_rec.h"
#include "fpvos_reply_loop.h"
#include "fpvos_rate.h"
#include "fpvos_reply.h"
#include "fpvos_osd_link.h"
#include "fpvos_fall.h"
#include "fpvos_peek.h"
#include "fpvos_rx.h"
#include "fpvos_join_defaults.h"
#include "fpvos_video.h"
#include "fpvos_rx_gain.h"
#include "fpvos_session.h"
#include "fpvos_strips_gate.h"
#include "fpvos_ui.h"
#include "fpvos_view_internal.h"
#include "fpvos_wide.h"
#include "fpvos_width.h"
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
#define JOIN_STRIPS_EVERY_US 2000000u /* the air unit is told its number of strips at most this often */
#define JOIN_STRIPS_PROVEN  300u /* pictures put together, then the try went well */
#define JOIN_RX_WORKERS     3    /* one core is not enough: MCS 6 takes about 2.2 ms per 1 ms slot */
#define JOIN_RX_NICE        (-15) /* before the stock services, after the USB thread (-10) */
#define JOIN_KEY_EVERY_US   500000u  /* ... at most this often. A keyframe takes only ~2 KB */
#define JOIN_NO_VIDEO_US    2000000u /* linked, and no new picture for so long: the status says so */
#define JOIN_KEY_WAIT_US    1500000u /* pictures held back for one at most this long */
#define JOIN_VIDEO_EVERY_US 1000000u /* linked for so long without video: tell the air unit again to send it */
#define JOIN_KEY_MIN_BYTES  1000u    /* video in that time that says the rate is one we can decode */
#define JOIN_LOST_US        5000000u /* live TX stops after this long without an on-rhythm burst */
#define JOIN_LOCK_FRAMES    200u
#define JOIN_SEEK_FRAMES    100u    /* the modem needs some 20 */
#define JOIN_SEEK_TRIES     10
#define JOIN_SEEK_AGAIN     3
#define JOIN_SEEK_ELSEWHERE 2       /* on each of the other channels, */
#define JOIN_SEEK_EVERY     15      /* and once more after so many tries on the first one */
#define JOIN_LOCK_TRIES     25      /* 5 s */
#define JOIN_LOCK_TRIES_SESSION 150 /* 30 s, then the radio is loaded anew: some starts hear nothing */
#define JOIN_LEVEL_US       5000000u /* the status is on flash: new signal bars at most this often */
#define JOIN_EPOCH_FRAMES   S2_DUPLEX_MAX_FRAMES
#define JOIN_ANCHOR_LEAD_US 30000.0
#define JOIN_SAY_US         10000u  /* an order that is not taken by then is sent again */
#define JOIN_PRESS          "Press the air unit's pairing button"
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
    fpvos_ui        *ui;
    fpvos_ui_action  ui_pending;    /* FPVOS_UI_ACT_SEND waiting for link.set_left == 0 */
    uint32_t         damaged;       /* __atomic: damaged pictures for Stats page */
    /* Pictures go to the hardware decoder from their own thread: it blocks for as long as the decoder is
     * busy, about 50 ms for each damaged picture. A dropped picture damages those after it, so one drop can
     * go on for many seconds: when the queue is full it is emptied, and pictures go on with a new keyframe. */
    struct { uint8_t *data; size_t len, cap; uint64_t pts; uint8_t strip, overlap; } auq[JOIN_AUQ * FPVOS_STRIPS_MAX]; /* strip: 1 on, 0: a whole picture */
    uint32_t         auq_head, auq_tail, au_drops, au_errs;
    int              au_done;
    int              au_anew;       /* au_mu: new link or video restart: wait for keyframe */
    int              au_idle;       /* au_mu: decode thread finished feeding, waiting to exit after video_close */
    int              au_run;        /* decode thread is running */
    int              picture;       /* __atomic: Picture Size 60..100 */
    int              decoder_dead;  /* __atomic: decoder failed to start */
    int              again;         /* __atomic, set under au_mu: 1=draining, 2=decode thread's turn */
    int              again_end;     /* FPVOS_END_* fallback if video cannot restart in-process */
    uint64_t         again_us;      /* __atomic: when video restart was requested */
    uint32_t         again_from;    /* __atomic: decoded frames before restart */
    fpvos_apply_faults video_faults;
    int              mode_anew;     /* control thread: reset mode_asks for new c->mode */
    int              no_mode;       /* air unit does not support mode_set */
    volatile int     halt;          /* ends streams: g_stop, or in-session relink */
    int              relink;        /* RELINK_* */
    fpvos_bind       bind;          /* under s_mu: in-HUD Bind window */
    int              ch_mode;       /* FPVOS_CH_FIXED / AUTO / HOP */
    int              then_ch, then_wait; /* return channel after pairing completes */
    uint64_t         au_wait_key;   /* waiting for that keyframe since (0: not waiting) */
    fpvos_latency    lat;           /* under au_mu */
    uint32_t         auq_most;      /* under au_mu: pictures waiting for the decoder at most, since the last status line */
    uint32_t         rxq_most;      /* under q_mu: the same of slots (1 ms each) waiting for the receiver */
    int free_panel;                 /* --free-panel: with --video, do not lock the panel to the camera */
    ar8030_picture_mode mode;       /* --video: the one to ask for; width 0: take what comes, as 1920x1080 */
    ar8030_picture_mode mode_seen;  /* under au_mu: of the last picture */
    int              gain_req;   /* under a_mu: send gain_down */
    fpvos_rx_order   orders[JOIN_ORDERS], order_out; /* under a_mu: what the DSP is to be told */
    unsigned         order_head, order_tail;
    int              use_bins;
    uint32_t         gain_ant, gain_down, gain_bench, gain_tlm[4], comb_tlm, comb_tlm2, comb_excl;
    int              comb_ants;  /* 1 (--no-both), 2, or 4 (--quad) */
    pthread_mutex_t  au_mu;
    pthread_cond_t   au_cv;
    pthread_mutex_t  rx_mu;         /* guards rx (push_slot vs rhythm/stat reads) */
    uint8_t         *rxq;
    uint32_t         rxq_cap, rxq_head, rxq_tail, rxq_ovf;
    pthread_mutex_t  q_mu;
    pthread_cond_t   q_cv;
    int              rx_done;
    uint64_t         last_video_us; /* __atomic */
    uint32_t         video_aus, beacons, mac_pkts;
    volatile uint32_t ap_peer;       /* first allowed peer id in the last idle beacon (0 = none seen) */

    /* what to say and how; the modem makes the replies */
    fpvos_link       link;               /* s_mu */
    int              refused;            /* said that the air unit serves another ground */
    int              pairing;            /* --bind */
    char             pair_path[512];
    double           carrier_hz;         /* the uplink's centre from the radio's */
    float            tx_rms;
    uint32_t         key_runs;           /* keyframe requests made */
    fpvos_key        key;                /* a picture was damaged or lost, and no keyframe has come since; s_mu */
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
    int              air_id;        /* 1 + the air unit's fpvos_reply_identity(), 0: not known. __atomic */
    int              burst_for;     /* the one whose symbol 0 is in the image for wide links, as above; atomic */
    uint32_t         burst_row[AR8030_BURST_TONES];
    uint8_t         *burst;         /* FPVOS_SLOT_MSG_AT bytes: the samples and the carrier's turns */
    /* orders to the modem's reply loop, one at a time; what comes next: SAY_* */
    uint32_t         say_step, say_at, say_no, say_done, say_again, say_kind, say_count;
    uint32_t         say_msg[FPVOS_LOOP_WORDS + 1u], say_one[FPVOS_LOOP_WORDS]; /* one: what an odd number turns over */
    uint64_t         say_us, say_t0;
    int              say_login;     /* what the modem goes on saying */
    /* The modem chooses the rate (fpvos_reply_loop.h). `rate` has who decides, and what the modem last said of it */
    uint32_t         say_rates;     /* so many of its patterns for a rate have been sent */
    uint32_t         say_pwrs;      /* and for the air unit's power */
    int              policy_want, say_policy; /* FPVOS_POLICY() without `linked`, s_mu; the whole one it has, -1: none */
    uint32_t         rate_report;   /* FPVOS_RATE_REPORT, atomic */
    /* ... and the width. `widths` has how wide it may get */
    uint32_t         say_asks;      /* so many of the packets that ask for a width have been sent */
    int              widths_want, say_widths; /* FPVOS_WIDTHS(), s_mu; the one it has, -1: none */
    /* ... and how strong the air unit sends */
    int              air_most, say_most;   /* the highest level it may be asked for, dBm, s_mu; the one the modem has, -1: none */
    int              air_fixed, say_fixed; /* --air-power=DBM (bench): that level and no other; 0: as it suits; the one the modem has */
    uint32_t         air_said, say_said;   /* a report's count << 8 | the level in it, 1/4 dBm, s_mu; the one the modem has */
    uint32_t         pwr_report, pwr_was;  /* FPVOS_PWR_REPORT, atomic; at the last look */
    uint64_t         pwr_halves, pwr_passes; /* the receiver's counters then */
    uint32_t         width_report, width_was; /* FPVOS_WIDTH_REPORT, atomic; at the last look */
    uint32_t         keys_report, keys_was; /* FPVOS_KEYS_REPORT, atomic; at the last look */
    uint32_t         correct[2];    /* S2_FIQ_CORRECT_OFF, for the log */
    uint32_t         hurt[2];       /* S2_FIQ_HURT_OFF */
    int              say_key;       /* the modem's count of keyframes for which it has a packet to ask with, -1: none; s_mu */
    uint64_t         width_since, width_halves, width_passes; /* when it last wanted another one, and the receiver's counters then */
    int              width_narrow;  /* it is at 5 MHz and wants no other: the image can be written to; atomic */
    uint32_t         shifts;        /* so many widths' reply times it has: FPVOS_BURST_ORDER_SHIFT; atomic */
    fpvos_rate       probe_rate;    /* bench: the rate that comes while the probe asks by itself */
    uint64_t         probe_top;     /* ... since when the highest rate we can read is wanted and comes */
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
    int              wide_req;      /* under a_mu: 2 = tell the bridge to take 22.4 MS/s, 3 = 44.8, 1 = back */
    int              width;         /* the DSP's other program is there: for links of up to so many MHz; 0: 5 MHz as ever */
    fpvos_width      widths;        /* --width=auto:MHZ, or --width=5, 10, 20 or 40 for that one and no other */
    fpvos_air        air;           /* its power, as the settings want it, and what the goggles say of it */
    uint32_t         aus_seen;      /* pictures at the last change, and when that was */
    uint64_t         aus_us;
    int              width_seek;    /* the modem finds the air unit by itself: 1 from the start, 2 since we asked */
    uint32_t         burst_head[16]; /* of the last slot from a wide link, and when it came; __atomic */
    uint32_t         burst_bend;     /* FPVOS_BURST_BEND of it */
    uint64_t         burst_us;
    struct {                    /* a session's samples (fpvos_peek.h) on their way to a file; head, tail, full: __atomic */
        uint8_t *slots;
        uint32_t head, tail, full, n[2]; /* the air unit is at full power; how many are written: low, full */
        uint32_t jumps;                  /* bursts that got louder within */
        FILE    *f, *jf;
    } peek;
    struct {                    /* bursts of a wide link that stay away: USB thread; `over`, `told`: __atomic */
        uint32_t n, at, mhz, finds, low, high, gain[2], over, told;
        int32_t  step;          /* the carrier before it */
        uint64_t since, us;
        uint32_t after[16], gain_after[2];
    } gap;
    fpvos_falls      falls_kept;    /* half bursts around some that failed (fpvos_fall.h): USB thread, the main one while `falls_due` is set */
    int              falls_due;     /* __atomic */
    double           probe_late;    /* by how much the replies are moved for that, us */
    int              probe_width;   /* FPVOS_JOIN_PROBE_WIDTH=10, 20 or 40 (bench): the same at so many MHz; 0: 5 MHz as ever */
    uint64_t         probe_t0, probe_back, probe_ask, probe_all, probe_bad; /* start, last request; blocks at the highest rate so far, failed */
    uint64_t         heard_n;       /* on-rhythm burst count at the last change, and when that was */
    uint64_t         heard_us;
    int              free_run;      /* DRYRUN only: no air unit, synthetic nominal-cycle anchor */
    uint32_t         secs;          /* --seconds: stop the run (via g_stop) after this long */
    int              session;       /* --session: run by fpvos_session.c, which wants to know why it ended */
    int              end;           /* FPVOS_END_* */
    /* the settings of a session, the control thread's */
    ar8030_picture_mode mode_set;   /* the video mode it was started with */
    int              mode_rate;     /* that one was chosen: its rate counts too */
    ar8030_picture_mode mode_next;  /* another was chosen: seconds since then, 0: none */
    int              mode_step;
    int              max_mcs, profile; /* max_mcs -1: no limit */
    int              unit_ok;       /* the settings are the linked air unit's (fpvos_unit.h), */
    uint8_t          unit_air[4];   /* this one's */
    pid_t            unit_writer;   /* the settings page is being changed to that, 0: it is not */
    int              mode_other;    /* its video mode is another than the one it was started with */
    fpvos_air_set    set;
    /* pictures in strips, and the camera held to the screen */
    int              strips;        /* chosen for this run, 1: whole pictures */
    int              strips_use;    /* what the decoders are set up for: that, or 1 if it did not end well before */
    int              strips_blocked;/* 1: strips failed twice before, whole pictures instead */
    int              strips_next, strips_step; /* another number is chosen: seconds since then, 0: none */
    int              strips_try;    /* 1: the note that a try is on is there, 2: it went well. The decoder thread's, then the end's */
    int              strips_bad;    /* the note has to stay */
    fpvos_strips_gate gate;         /* the decode thread's; kind also read __atomic */
    int              gate_anew;     /* __atomic: the strips stopped coming */
    int              strips_most;   /* __atomic: what the air unit can, 0: it says it has none, -1: it has said nothing yet */
    int              strips_seen;   /* __atomic: how its pictures come now, 0: none yet */
    uint64_t         strips_asked_us, strip_pts;
    uint16_t         strip_picture;
    uint32_t         lead_sent;     /* the last request to its camera */
    int              lead_holds;    /* it was asked to hold it */
    int              turn;          /* the picture is to be turned: the video mode has to be sent again */
    int              armed;         /* 1: the flight controller is, as far as the air unit's power tells */
    char             vtx[96];       /* what run/fpvos/vtx says */
    const char      *data;          /* where fpvos.conf is */
    char             channel_path[320]; /* run/fpvos/channel */
    fpvos_place      place;         /* getting it to the channel that is chosen */
    fpvos_ch_levels  levels;        /* AUTO: how loud they were */
    uint8_t          channel, on_air; /* the one the link is on; the one the modem says it is on */
    uint32_t         hops;          /* changes, as the modem counts them */
    int              level;         /* signal bars in the status, and since when */
    uint64_t         level_us;
} join_ctx;

static uint64_t join_now_us(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)(ts.tv_nsec / 1000);
}

/* ---- in-session relink: restart only the link without closing screen/HUD/menu/recorder ---- */
enum { RELINK_NONE, RELINK_BIND, RELINK_BACK, RELINK_LOST, RELINK_UNHEARD, RELINK_WIDTH, RELINK_MODE };

static void join_relink(join_ctx *c, int why) {
    if (!c->relink) c->relink = why;
    c->halt = 1;
}

static void join_bind_push(join_ctx *c, uint64_t now) {
    if (!c->ui) return;
    pthread_mutex_lock(&c->s_mu);
    const int st = c->bind.state;
    const int left = fpvos_bind_left(&c->bind, now);
    const uint8_t ch = c->channel;
    pthread_mutex_unlock(&c->s_mu);
    fpvos_ui_set_bind(c->ui, st, left, ch, c->ch_mode, c->strips_blocked ? c->strips : 0);
}

static void join_bind_tick(join_ctx *c) {
    const uint64_t now = join_now_us();
    pthread_mutex_lock(&c->s_mu);
    const int over = fpvos_bind_step(&c->bind, now);
    const int st = c->bind.state;
    const int left = fpvos_bind_left(&c->bind, now);
    const uint8_t ch = c->channel;
    pthread_mutex_unlock(&c->s_mu);
    if (c->ui) fpvos_ui_set_bind(c->ui, st, left, ch, c->ch_mode, c->strips_blocked ? c->strips : 0);
    if (!over) return;
    printf("join: bind: no air unit found\n");
    join_relink(c, RELINK_BACK);
}

/* ---- optional stream profiling (FPVOS_JOIN_PROF=1) ---- */
static int      g_jp_on;
static uint64_t g_jp_last_frame;
static uint32_t g_jp_last_seq, g_jp_frames, g_jp_skipped;
static uint32_t g_jp_gap_hist[8]; /* host gaps between FIQ callbacks: <1.5,<3,<5,<10,<20,<50,<100,>=100 ms */

static void jp_frame(const uint8_t *slot) {
    if (!g_jp_on) return;
    uint32_t seq;
    memcpy(&seq, slot, 4);
    if (g_jp_frames && (int32_t)(seq - g_jp_last_seq) > 1) g_jp_skipped += seq - g_jp_last_seq - 1u;
    g_jp_last_seq = seq;
    g_jp_frames++;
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
    printf("prof frames=%u skipped(L1C seq gaps)=%u\n", g_jp_frames, g_jp_skipped);
    printf("prof fiq cb gaps <1.5/<3/<5/<10/<20/<50/<100/>=100ms: %u %u %u %u %u %u %u %u\n",
           g_jp_gap_hist[0], g_jp_gap_hist[1], g_jp_gap_hist[2], g_jp_gap_hist[3], g_jp_gap_hist[4], g_jp_gap_hist[5],
           g_jp_gap_hist[6], g_jp_gap_hist[7]);
}

/* A keyframe if one is due, at once: every picture until it comes is spoilt */
static void join_key(join_ctx *c, uint64_t now) {
    pthread_mutex_lock(&c->s_mu);
    const int ask = !c->link.login && c->link.have_air && fpvos_key_due(&c->key, now);
    if (ask) {
        c->key_runs++;
        fpvos_link_ask_keyframe(&c->link);
    }
    pthread_mutex_unlock(&c->s_mu);
}

/* The receiver has a damaged picture, or one is missing. After join_on_au() for that picture. */
static void join_on_damage(void *ctx) {
    join_ctx *c = (join_ctx *)ctx;
    const uint64_t now = join_now_us();
    __atomic_add_fetch(&c->damaged, 1u, __ATOMIC_RELAXED);
    pthread_mutex_lock(&c->s_mu);
    fpvos_key_broken(&c->key, now);
    pthread_mutex_unlock(&c->s_mu);
    join_key(c, now);
}

static void join_on_osd(const ar8030_osd_screen *s, void *ctx) {
    join_ctx *c = (join_ctx *)ctx;
    if (c->ui) fpvos_ui_on_osd(c->ui, s);
    else fpvos_osd_link_screen(&c->osd, s);
}

static void join_on_msp(uint16_t cmd, const uint8_t *payload, size_t len, void *ctx) {
    join_ctx *c = (join_ctx *)ctx;
    if (c->ui) fpvos_ui_on_msp(c->ui, cmd, payload, len);
}

/* au_mu held. `strip`: 1 on, 0 for a whole picture; `parts`: how many make a picture. 1: queued, 0: not, -1: the queue was full: all but the one
 * being decoded are gone, until a keyframe */
static int join_queue(join_ctx *c, const uint8_t *data, size_t len, uint64_t pts, uint64_t now, int keyframe, unsigned strip, unsigned overlap, unsigned parts) {
    const uint32_t most = JOIN_AUQ * parts;
    int full = 0;
    if (c->auq_head - c->auq_tail >= most) {
        c->au_drops += c->auq_head - c->auq_tail - 1u;
        c->auq_head = c->auq_tail + 1u; /* the decoder has that one */
        c->au_wait_key = now;
        full = 1;
    }
    if (c->au_anew) c->au_anew = 0, c->au_wait_key = now;
    if ((keyframe && strip <= 1u) || now - c->au_wait_key > JOIN_KEY_WAIT_US) c->au_wait_key = 0u; /* (from its first strip on) */
    if (c->au_wait_key || c->auq_head - c->auq_tail >= most) {
        c->au_drops++;
        return full ? -1 : 0;
    }
    const uint32_t i = c->auq_head % (sizeof c->auq / sizeof c->auq[0]);
    if (len > c->auq[i].cap) {
        uint8_t *p = realloc(c->auq[i].data, len);
        if (!p) return 0;
        c->auq[i].data = p;
        c->auq[i].cap = len;
    }
    memcpy(c->auq[i].data, data, len);
    c->auq[i].len = len;
    c->auq[i].pts = pts;
    c->auq[i].strip = (uint8_t)strip;
    c->auq[i].overlap = (uint8_t)overlap;
    c->auq_head++;
    const uint32_t pics = (c->auq_head - c->auq_tail + parts - 1u) / parts;
    if (pics > c->auq_most) c->auq_most = pics;
    pthread_cond_signal(&c->au_cv);
    return 1;
}

static void join_whole_again(join_ctx *c, uint64_t now) {
    pthread_mutex_lock(&c->s_mu);
    const uint32_t asks = c->key.asks;
    const uint64_t us = fpvos_key_whole(&c->key, now);
    pthread_mutex_unlock(&c->s_mu);
    if (us) printf("join: pictures whole again %u ms after a loss, asked %u times\n", (unsigned)(us / 1000u), asks);
}

/* ---- RX: USB thread enqueues FIQ1 slots, decode thread feeds fpvos_rx ---- */
static void join_on_au(const uint8_t *annexb, size_t len, int is_keyframe, void *ctx) {
    join_ctx *c = (join_ctx *)ctx;
    uint64_t now = join_now_us();
    __atomic_fetch_add(&c->video_aus, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&c->last_video_us, now, __ATOMIC_RELAXED);
    __atomic_store_n(&c->strips_seen, 1, __ATOMIC_RELAXED);
    if (is_keyframe) join_whole_again(c, now);
    if (c->ui) fpvos_ui_on_au(c->ui, annexb, len, now);
    if (!c->vout || __atomic_load_n(&c->again, __ATOMIC_ACQUIRE)) return;
    const ar8030_picture_mode mode = fpvos_rx_picture_mode(c->rx);
    pthread_mutex_lock(&c->au_mu);
    if (mode.width) c->mode_seen = mode;
    pthread_mutex_unlock(&c->au_mu);
    if (c->mode.width && (mode.width != c->mode.width || mode.height != c->mode.height)) return; /* the decoder is set up for the other */
    /* With strips chosen the decoder for whole pictures waits for them (fpvos_strips_gate.h) */
    const int before = c->gate.kind, most = __atomic_load_n(&c->strips_most, __ATOMIC_RELAXED);
    const int wanted = c->strips_use > 1 && (most < 0 || most >= c->strips_use);
    const int gate = fpvos_gate_whole(&c->gate, wanted, now);
    if (gate == FPVOS_GATE_ANEW) __atomic_store_n(&c->gate_anew, 1, __ATOMIC_RELAXED);
    if (gate != FPVOS_GATE_FEED) return;
    if (before == FPVOS_GATE_NONE && c->strips_use > 1) {
        printf("join: strips: %s: whole pictures until the next start\n", wanted ? "none came" : "the air unit does not have them");
        if (!is_keyframe) join_on_damage(c); /* a keyframe, please */
    }
    pthread_mutex_lock(&c->au_mu);
    if (join_queue(c, annexb, len, now, now, is_keyframe, 0u, 0u, 1u) == 1) {
        const ar8030_air_times *t = fpvos_rx_air_times(c->rx);
        if (t) {
            fpvos_lat_arrived(&c->lat, now, t->capture_us, t->sent_us, now);
            fpvos_lat_note(&c->lat, t->capture_us, is_keyframe);
            fpvos_video_captured(c->vout, now, t->capture_us);
        }
    }
    pthread_mutex_unlock(&c->au_mu);
}

/* A strip of a picture, for its own decoder. Taken only while the air unit sends as many as are set up for: else join_strips() is about to tell it */
static void join_on_strip(const ar8030_strip *s, const uint8_t *annexb, size_t len, void *ctx) {
    join_ctx *c = (join_ctx *)ctx;
    const uint64_t now = join_now_us();
    const int was = __atomic_load_n(&c->strips_seen, __ATOMIC_RELAXED);
    if (s->last) {
        __atomic_store_n(&c->strips_seen, s->index + 1, __ATOMIC_RELAXED);
        __atomic_fetch_add(&c->video_aus, 1u, __ATOMIC_RELAXED);
        __atomic_store_n(&c->last_video_us, now, __ATOMIC_RELAXED);
        if (c->ui) fpvos_ui_on_au(c->ui, annexb, len, now);
    }
    const ar8030_picture_mode mode = fpvos_rx_picture_mode(c->rx);
    pthread_mutex_lock(&c->au_mu);
    if (mode.width) c->mode_seen = mode;
    pthread_mutex_unlock(&c->au_mu);
    if (!c->vout || __atomic_load_n(&c->again, __ATOMIC_ACQUIRE) || c->strips_use < 2 || s->index >= c->strips_use || mode.width != c->mode.width || mode.height != c->mode.height) return;
    if (was != c->strips_use) {
        if (s->last && s->index + 1 == c->strips_use) join_on_damage(c); /* a keyframe, please: the decoders start with the next pictures */
        return;
    }
    if (fpvos_gate_strip(&c->gate) != FPVOS_GATE_FEED) return;
    pthread_mutex_lock(&c->au_mu);
    if (!c->strip_pts || s->picture != c->strip_picture) {
        c->strip_picture = s->picture;
        c->strip_pts = now > c->strip_pts ? now : c->strip_pts + 1u;
    }
    const int queued = join_queue(c, annexb, len, c->strip_pts, now, s->key, s->index + 1u, s->overlap, (unsigned)c->strips_use);
    const ar8030_air_times *t = queued == 1 && s->last ? fpvos_rx_air_times(c->rx) : NULL;
    if (t) {
        fpvos_lat_arrived(&c->lat, c->strip_pts, t->capture_us, t->sent_us, now);
        fpvos_lat_note(&c->lat, t->capture_us, s->key);
        fpvos_lat_whole(&c->lat, now - c->strip_pts);
        fpvos_video_captured(c->vout, c->strip_pts, t->capture_us);
    }
    pthread_mutex_unlock(&c->au_mu);
    if (queued == 1 && s->last && s->key) join_whole_again(c, now);
    if (queued < 0 || (s->last && !fpvos_video_strips_joined(c->vout))) join_on_damage(c); /* the decoders start at one, and need one after a drop */
}

/* The decode thread's part of join_video_again(): nothing is queued, and nothing is being decoded by us any more. If it
 * cannot be done within this program, the session starts the whole of it again. */
static void join_video_apply(join_ctx *c) {
    const ar8030_picture_mode m = c->mode; /* not written while `again` is set */
    const int r = fpvos_video_again(c->vout, FPVOS_CODEC_HEVC, m.width ? (int)m.width : 1920, m.width ? (int)m.height : 1080);
    if (r != 0) {
        printf("join: the video cannot start anew by itself: the program does\n");
        c->end = c->again_end;
        g_stop = 1;
        c->halt = 1;
        return; /* `again` stays: nothing more is fed */
    }
    fpvos_video_strips(c->vout, c->strips_use);
    const int pic = __atomic_load_n(&c->picture, __ATOMIC_RELAXED);
    fpvos_video_picture_size(pic);
    if (!c->free_panel && m.width && fpvos_video_follow(c->vout, fpvos_video_fps(&m)) != 0)
        printf("join: the panel cannot be locked to %u pictures a second\n", fpvos_video_fps(&m));
    uint32_t decoded = 0u;
    fpvos_video_stats(c->vout, &decoded, NULL, NULL, NULL);
    __atomic_store_n(&c->again_from, decoded, __ATOMIC_RELAXED);
    __atomic_store_n(&c->decoder_dead, 0, __ATOMIC_RELAXED);
    pthread_mutex_lock(&c->au_mu);
    c->au_anew = 1; /* nothing to a decoder before a keyframe */
    c->au_wait_key = 0u;
    __atomic_store_n(&c->again, 0, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&c->au_mu);
    fpvos_ui_set_applying(c->ui, 0, __atomic_load_n(&c->again_us, __ATOMIC_RELAXED), decoded, pic);
    join_on_damage(c);
}

/* The decoder's program ends with the thread that started it (PR_SET_PDEATHSIG), so this one stays until the video is closed. */
static void *join_au_worker(void *arg) {
    join_ctx *c = (join_ctx *)arg;
    pthread_mutex_lock(&c->au_mu);
    for (;;) {
        while (c->auq_head == c->auq_tail && __atomic_load_n(&c->again, __ATOMIC_ACQUIRE) != 2 && !c->au_done)
            pthread_cond_wait(&c->au_cv, &c->au_mu);
        if (c->au_done) break;
        if (__atomic_load_n(&c->again, __ATOMIC_ACQUIRE) == 2) {
            c->auq_tail = c->auq_head;
            __atomic_store_n(&c->again, 1, __ATOMIC_RELAXED);
            pthread_mutex_unlock(&c->au_mu);
            join_video_apply(c);
            pthread_mutex_lock(&c->au_mu);
            continue;
        }
        uint32_t i = c->auq_tail % (sizeof c->auq / sizeof c->auq[0]); /* stays ours until auq_tail moves */
        pthread_mutex_unlock(&c->au_mu);
        if (c->auq[i].strip && !c->strips_try) { /* before any decoder opens */
            fpvos_strips_try(c->strips);
            c->strips_try = 1;
        }
        int r = c->auq[i].strip ? fpvos_video_submit_strip(c->vout, c->auq[i].strip - 1u, c->auq[i].overlap, c->auq[i].data, c->auq[i].len, c->auq[i].pts)
                                : fpvos_video_submit_au(c->vout, c->auq[i].data, c->auq[i].len, c->auq[i].pts);
        if (!c->auq[i].strip && r == -4) __atomic_store_n(&c->decoder_dead, 1, __ATOMIC_RELAXED);
        if (c->strips_try == 1 && fpvos_video_strips_joined(c->vout) >= JOIN_STRIPS_PROVEN) {
            fpvos_strips_try(0);
            c->strips_try = 2;
        }
        pthread_mutex_lock(&c->au_mu);
        if (r != 0) c->au_errs++;
        c->auq_tail++;
    }
    c->au_idle = 1;
    pthread_cond_broadcast(&c->au_cv);
    while (c->au_done < 2) pthread_cond_wait(&c->au_cv, &c->au_mu);
    pthread_mutex_unlock(&c->au_mu);
    return NULL;
}

/* Restart only the video decoder with current resolution/strips/picture-size settings; HUD, menu, recorder, and link stay up. */
static void join_video_again(join_ctx *c, const char *why, int end) {
    if (__atomic_load_n(&c->again, __ATOMIC_ACQUIRE)) return;
    printf("join: %s: the video starts anew\n", why);
    if (!c->au_run) {
        c->end = end;
        g_stop = 1;
        c->halt = 1;
        return;
    }
    const uint64_t now = join_now_us();
    __atomic_store_n(&c->again_us, now, __ATOMIC_RELAXED);
    c->again_end = end;
    pthread_mutex_lock(&c->au_mu);
    __atomic_store_n(&c->again, 1, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&c->au_mu);

    ar8030_picture_mode video;
    c->mode_rate = c->session ? fpvos_setting_video(&video) : 0;
    if (c->session && memcmp(&video, &c->mode_set, sizeof video) != 0) c->no_mode = 0;
    if (c->session) c->mode_set = video;
    if (c->strips_try == 1 && !c->strips_bad) fpvos_strips_try(0);

    pthread_mutex_lock(&c->rx_mu);
    const int pic = c->session ? (c->ui ? fpvos_ui_picture_size(c->ui) : fpvos_setting_picture()) : 100;
    __atomic_store_n(&c->picture, pic, __ATOMIC_RELAXED);
    fpvos_ui_set_applying(c->ui, 1, now, __atomic_load_n(&c->again_from, __ATOMIC_RELAXED), pic);
    c->strips = c->session ? fpvos_setting_strips() : c->strips;
    c->strips_blocked = c->session && c->strips > 1 && fpvos_strips_tried(c->strips);
    c->strips_try = 0;
    c->strips_bad = 0;
    c->strips_asked_us = 0u;
    memset(&c->gate, 0, sizeof c->gate);
    __atomic_store_n(&c->gate_anew, 0, __ATOMIC_RELAXED);
    pthread_mutex_lock(&c->au_mu);
    if (c->session) {
        if (c->live_tx && !c->no_mode) c->mode = video;
        else memset(&c->mode, 0, sizeof c->mode);
    }
    c->strips_use = (c->mode.width && !c->strips_blocked) ? c->strips : 1;
    memset(&c->mode_seen, 0, sizeof c->mode_seen);
    c->mode_anew = 1;
    c->mode_other = 0;
    __atomic_store_n(&c->again, 2, __ATOMIC_RELEASE);
    pthread_cond_broadcast(&c->au_cv);
    pthread_mutex_unlock(&c->au_mu);
    pthread_mutex_unlock(&c->rx_mu);
    join_bind_push(c, now);
    printf("join: video: %ux%u at %u (0: as the air unit sends it), %d strips%s, %d %% of the screen\n",
           c->mode.width, c->mode.height, c->mode.fps, c->strips,
           c->strips_blocked ? " (they failed before: whole pictures)" : "", pic);
}

/* Decoder failed or exited unexpectedly: restart in-process up to FPVOS_APPLY_FAULTS times. */
static void join_video_fault(join_ctx *c, const char *why) {
    if (c->strips_try == 1) {
        c->strips_bad = 1;
        fpvos_strips_try(-c->strips);
    }
    if (fpvos_apply_fault(&c->video_faults, join_now_us())) {
        join_video_again(c, why, FPVOS_END_DECODER);
        return;
    }
    printf("join: %s, %d times\n", why, c->video_faults.n);
    c->end = FPVOS_END_DECODER;
    g_stop = 1;
    c->halt = 1;
}

static void join_print_latency(const char *what, const fpvos_lat_stats *s, unsigned percent) {
    static const char *const name[FPVOS_LAT_STAGES] = { "air", "radio", "decoder", "panel", "= at least" };
    printf("join: latency %s, ms, median/%u%%/worst:", what, percent);
    for (int k = 0; k < FPVOS_LAT_STAGES; k++)
        printf(" %s %.1f/%.1f/%.1f", name[k], fpvos_lat_ms(s, k, 50u), fpvos_lat_ms(s, k, percent), s->worst[k] / 1e3);
    printf(" (%u pictures)", s->n);
}

/* Takes the pictures shown since the last call. */
static void join_latency_take(join_ctx *c) {
    uint64_t pts;
    uint32_t dec, panel, skipped = 0u;
    if (c->vout) fpvos_video_stats(c->vout, NULL, NULL, &skipped, NULL);
    while (fpvos_video_timing(c->vout, &pts, &dec, &panel)) {
        fpvos_lat_one one;
        pthread_mutex_lock(&c->au_mu);
        const int got = fpvos_lat_take(&c->lat, pts, dec, panel, &one);
        const uint32_t lost = c->au_drops + __atomic_load_n(&c->damaged, __ATOMIC_RELAXED);
        pthread_mutex_unlock(&c->au_mu);
        if (got && c->ui) fpvos_ui_on_frame_shown(c->ui, pts, dec, panel, &one, lost, skipped);
    }
}

static void join_latency_status(join_ctx *c) {
    static fpvos_lat_stats s; /* large; the control thread alone comes here */
    join_latency_take(c);
    pthread_mutex_lock(&c->q_mu);
    const uint32_t slots = c->rxq_most;
    c->rxq_most = 0u;
    pthread_mutex_unlock(&c->q_mu);
    pthread_mutex_lock(&c->au_mu);
    const uint32_t pics = c->auq_most;
    c->auq_most = 0u;
    s = c->lat.last;
    fpvos_lat_clear(&c->lat.last);
    pthread_mutex_unlock(&c->au_mu);
    if (!s.n) return;
    join_print_latency("now", &s, 90u);
    printf(", queued at most: %u ms of radio, %u pictures\n", slots, pics);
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

static int join_ground_own(uint8_t ground[4]) {
    char line[4096];
    FILE *f = fopen(TG_FPVOS_GROUND_SERIAL_FILE, "r");
    const int ok = f && fgets(line, sizeof line, f) && fpvos_ground_from_cmdline(line, TG_FPVOS_GROUND_SERIAL_KEY, ground) == 0;
    if (f) fclose(f);
    return ok ? 0 : -1;
}

/* Our address: the one the air unit knows from the pairing before, else the one of these goggles (fpvos_ground.h), which is
 * also what we pair with. A random one only if they have none. */
static void join_pair_load(join_ctx *c, int bind, uint8_t ground[4], uint8_t air[4], int *have_ground, int *have_air) {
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
    if (*have_ground && !bind) return;
    if (join_ground_own(ground) == 0) {
        *have_ground = 1;
        *have_air = 0;
        return;
    }
    printf("join: these goggles have no serial to make an address from\n");
    if (*have_ground) return;
    f = fopen("/dev/urandom", "rb");
    *have_ground = f && fread(ground, 1u, 4u, f) == 4u;
    if (f) fclose(f);
    *have_air = 0;
}

/* Whose bursts these are, for both images: rx_mu is held, or nothing runs yet */
static void join_use_air(join_ctx *c, const uint8_t air[4]) {
    const uint8_t id = fpvos_reply_identity(air);
    fpvos_rx_use_air(c->rx, id);
    __atomic_store_n(&c->air_id, 1 + id, __ATOMIC_RELEASE);
}

static void join_on_mac(const open8030_mac_packet *pkt, void *ctx) {
    join_ctx *c = (join_ctx *)ctx;
    c->mac_pkts++;
    pthread_mutex_lock(&c->s_mu);
    const int what = fpvos_link_heard(&c->link, pkt);
    if (what == 2) fpvos_bind_done(&c->bind, join_now_us());
    const fpvos_link l = c->link;
    pthread_mutex_unlock(&c->s_mu);
    if (what) {
        printf("join: air unit %02x%02x%02x%02x %s\n", l.air[0], l.air[1], l.air[2], l.air[3],
               what == 1 ? "has no link: logging in" : "took us");
    }
    if (what) join_use_air(c, l.air);
    if (what == 2) {
        join_pair_save(c, &l);
        join_bind_push(c, join_now_us());
    }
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
        const uint32_t idx = c->rxq_tail % c->rxq_cap;
        const uint8_t *slot = c->rxq + (size_t)idx * S2_FIQ_SLOT_BYTES;
        int64_t arrival = c->rxq_ns[idx];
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

static void join_rxq_resize(join_ctx *c, uint32_t slots) {
    /* Called between lock and duplex streams (no producer running); wait for rx_thr to finish draining. */
    for (;;) {
        pthread_mutex_lock(&c->q_mu);
        if (c->rxq_head == c->rxq_tail || c->rx_done) {
            if (c->rxq_cap != slots) {
                uint8_t *p = malloc((size_t)slots * S2_FIQ_SLOT_BYTES);
                if (p) {
                    free(c->rxq);
                    c->rxq = p;
                    c->rxq_cap = slots;
                    c->rxq_head = c->rxq_tail = 0u;
                }
            }
            pthread_mutex_unlock(&c->q_mu);
            return;
        }
        pthread_mutex_unlock(&c->q_mu);
        usleep(1000);
    }
}

static void join_enqueue(join_ctx *c, const uint8_t *slot) {
    pthread_mutex_lock(&c->q_mu);
    const uint32_t lim = c->rxq_live && JOIN_RXQ_LIVE < c->rxq_cap ? JOIN_RXQ_LIVE : c->rxq_cap;
    uint32_t fill = (uint32_t)(c->rxq_head - c->rxq_tail);
    if (fill >= lim) c->rxq_skip = 1;
    else if (!c->rxq_live || fill <= JOIN_RXQ_RESUME) c->rxq_skip = 0;
    if (c->rxq_skip) {
        c->rxq_ovf++;
    } else {
        const uint32_t idx = c->rxq_head % c->rxq_cap;
        s2_fiq_slot_copy(c->rxq + (size_t)idx * S2_FIQ_SLOT_BYTES, slot);
        c->rxq_ns[idx] = fpvos_rx_host_ns();
        c->rxq_head++;
        if (fill + 1u > c->rxq_most) c->rxq_most = fill + 1u;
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
#define PROBE_WIDE_US 2000000u /* the same at 10 MHz: without replies in time the air unit gives up after 1 s */
#define PROBE_WIDTH_US 40000u  /* from asking for a width to having it, about */
#define PROBE_LATE_US 150.0    /* at 10 MHz bursts begin so much later in the cycle, and the replies follow them */

/* Every 50 ms once linked. Returns nonzero while the rates' own policy has to keep out of it: the modem's is off then, and the
 * requests are in the messages we give it. */
static int join_probe(join_ctx *c, uint64_t now, const fpvos_rx_stats *st) {
    const int top = fpvos_rate_index(6), stat = k_fpvos_rate[top].stat;
    /* With a width the samples come as they are and the DSP reads no bursts: the modem's policy has nothing to go by, so we ask from the start */
    const int own = c->probe_width != 0;
    if (c->probe == PROBE_WAIT && (own ? c->probe_rate.received != top : c->rate.target != top || c->rate.received != top)) c->probe_top = now;
    if (c->probe == PROBE_WAIT && now - c->probe_top >= PROBE_HOLD_US) {
        c->probe = PROBE_UP;
        c->probe_t0 = now;
        c->probe_ask = 0u;
        printf("join: probe: recording, asking for %d MHz and MCS %d\n", c->probe_width ? c->probe_width : 5, c->probe_mcs);
        join_ring_begin(c);
    }
    if (c->probe == PROBE_DONE || (c->probe == PROBE_WAIT && !own)) return 0;
    if (c->probe != PROBE_WAIT) join_ring_end(c);
    if (c->probe == PROBE_UP && now - c->probe_t0 >= (c->probe_width ? PROBE_WIDE_US : PROBE_UP_US)) {
        c->probe = PROBE_BACK;
        c->probe_back = now;
        c->probe_ask = 0u;
        printf("join: probe: asking for MCS %d again\n", k_fpvos_rate[top].mcs);
    }
    (void)fpvos_rate_step(&c->probe_rate, now, st->coded_blocks, st->coded_bad, 1); /* only for the rate that comes */
    if (c->probe == PROBE_BACK && c->ring_runs == 2 && c->probe_rate.received == top && st->coded_bad[stat] == c->probe_bad &&
        st->coded_blocks[stat] > c->probe_all) {
        c->probe = PROBE_DONE;
        printf("join: probe: MCS %d again %u ms after the first request\n", k_fpvos_rate[top].mcs, (unsigned)((now - c->probe_t0) / 1000u));
        pthread_mutex_lock(&c->s_mu);
        c->link.mcs = FPVOS_LINK_NO_MCS; /* the modem's turn again: a request of ours in the same reply would spoil both */
        c->link.mcs_left = 0u;
        pthread_mutex_unlock(&c->s_mu);
        return 1;
    }
    c->probe_all = st->coded_blocks[stat];
    c->probe_bad = st->coded_bad[stat];
    if (!c->probe_ask || now - c->probe_ask >= FPVOS_RATE_ASK_US) {
        c->probe_ask = now;
        pthread_mutex_lock(&c->s_mu);
        if (c->probe_width) fpvos_link_ask_width(&c->link, c->probe != PROBE_UP ? 2u : c->probe_width == 40 ? 5u : c->probe_width == 20 ? 4u : 3u);
        fpvos_link_ask_rate(&c->link, c->probe == PROBE_UP ? c->probe_mcs : k_fpvos_rate[top].mcs, FPVOS_RATE_RUN);
        pthread_mutex_unlock(&c->s_mu);
    }
    return 1;
}

/* The link's width (--width): fpvos_width.h chooses. The bridge changes over by itself as the air unit does, and back
 * when it loses it, which the slots tell. */
#define WIDTH_GONE_US  250000u

/* The modem has to find its own way back from a wide link. It could not search from the start if the air unit was new. */
static int join_width_seek(join_ctx *c) {
    if (c->width_seek == 1) return 1;
    pthread_mutex_lock(&c->rx_mu);
    c->width_seek = fpvos_rx_searches(c->rx) ? 1 : fpvos_rx_use_search(c->rx, 1) ? 2 : 0;
    if (c->width_seek == 2) fpvos_rx_use_bins(c->rx, FPVOS_RX_WORDS);
    pthread_mutex_unlock(&c->rx_mu);
    if (c->width_seek == 2) printf("join: width: the modem searches by itself from now on\n");
    return c->width_seek == 1;
}

/* Every 50 ms. The modem chooses the width (fpvos_reply_loop.h): what it says of that, and what it needs of us for it. */
static void join_width(join_ctx *c, uint64_t now, const fpvos_rx_stats *st, int linked) {
    const uint32_t r = __atomic_load_n(&c->width_report, __ATOMIC_RELAXED), was = c->width_was;
    const int want = (int)(r & 0xffu), from = (int)(r >> 8 & 0xffu), waits = (int)(r >> 16 & 1u), mcs = r >> 17 & 0xfu ? (int)(r >> 17 & 0xfu) - 2 : -99;
    const uint64_t came = __atomic_load_n(&c->burst_us, __ATOMIC_RELAXED);
    const int wide = came && now < came + WIDTH_GONE_US;
    const int mhz = wide ? (int)(__atomic_load_n(&c->burst_head[6], __ATOMIC_RELAXED) & 0xffu) : 5;
    const int is = c->rate.received >= 0 ? k_fpvos_rate[c->rate.received].mcs : -99;
    c->width_was = r;
    if (want && (r >> 24) != (was >> 24)) {
        const uint64_t n = st->halves - c->width_halves;
        printf("join: width: %d MHz, MCS %d wanted; %s %d MHz, MCS %d, %.1f passes a half burst\n", want, mcs,
               !linked ? "no login any more at" : want > from ? "up from" : want == from ? "it did not come, still" : "down from", !linked || want == from ? mhz : from, is,
               n ? (double)(st->passes - c->width_passes) / (double)n : 0.0);
        c->width_since = now;
        c->width_halves = st->halves;
        c->width_passes = st->passes;
    } else if (want && (was >> 16 & 1u) && !waits) {
        printf("join: width: %d MHz, MCS %d, %u ms later\n", want, is, (unsigned)((now - c->width_since) / 1000u));
    }
    /* It goes up only when it can find its own way back, and when this air unit's symbol 0 is in the image */
    if (linked && c->widths.steps > 1 && want <= 5 && !waits && (c->track & S2_FIQ_TRACK_REPLIES)) (void)join_width_seek(c);
    __atomic_store_n(&c->width_narrow, !wide && want <= 5, __ATOMIC_RELEASE);
    const int air = __atomic_load_n(&c->air_id, __ATOMIC_ACQUIRE);
    const int ready = air && __atomic_load_n(&c->burst_for, __ATOMIC_ACQUIRE) == air && __atomic_load_n(&c->shifts, __ATOMIC_ACQUIRE) == 3u;
    pthread_mutex_lock(&c->s_mu);
    c->widths_want = (int)FPVOS_WIDTHS(ready, c->widths.most, c->widths.fixed);
    pthread_mutex_unlock(&c->s_mu);
}

/* The setting, while the session runs */
static void join_width_setting(join_ctx *c) {
    const int most = fpvos_setting_width();
    if ((!c->session && !getenv("FPVOS_AIR")) || c->widths.fixed || !c->widths.most || most == c->widths.most) return;
    const int program = c->width && (most == 10) != (c->width == 10);
    if (program && c->armed) return;
    printf("join: width: up to %d MHz from now on\n", most);
    if (program) { /* another program */
        if (c->session) join_relink(c, RELINK_WIDTH);
        else c->end = FPVOS_END_SETTING, g_stop = 1;
        return;
    }
    fpvos_width_most(&c->widths, most);
}

/* The modem asks the air unit for the level that suits (fpvos_air_pwr.h). What it asked for and why, and the unit's own reports for it */
static void join_power(join_ctx *c, const fpvos_rx_stats *st) {
    static const char *const k_why[] = { "", "strong signal", "weak signal", "half bursts lost", "back at 5 MHz", "it says so", "fixed", "it does not answer", "once more, to be sure" };
    pthread_mutex_lock(&c->s_mu);
    if (st->air.dbm4) c->air_said = (uint32_t)st->air.count << 8 | st->air.dbm4;
    pthread_mutex_unlock(&c->s_mu);
    const uint32_t r = __atomic_load_n(&c->pwr_report, __ATOMIC_RELAXED), was = c->pwr_was, why = r >> 12 & 15u;
    if (!((r ^ was) & 0x00ffffffu)) return;
    const uint64_t n = st->halves - c->pwr_halves;
    char took[32] = "-";
    if (n && st->halves >= c->pwr_halves) (void)snprintf(took, sizeof took, "%.1f", (double)(st->passes - c->pwr_passes) / (double)n);
    if (why && why < sizeof k_why / sizeof k_why[0])
        printf("join: air unit's power: %s %u dBm, %u before: %s; signal %u dB over the noise, %s passes at MCS %d since the last change; it says %.2f dBm\n",
               why == FPVOS_PWR_SAID ? "taken to be" : "asking for", why == FPVOS_PWR_SAID ? r & 63u : r >> 6 & 63u, was & 63u, k_why[why], r >> 24 & 63u, took,
               c->rate.received >= 0 ? k_fpvos_rate[c->rate.received].mcs : -99, st->air.dbm4 / 4.0);
    c->pwr_was = r;
    c->pwr_halves = st->halves;
    c->pwr_passes = st->passes;
}

/* Once a second in a session: the air unit's power by the settings, and a message when it goes to low power or leaves it */
static void join_air(join_ctx *c, int linked, uint64_t now) {
    fpvos_air_want want = fpvos_setting_air();
    const int ui_ov = c->ui ? fpvos_ui_air_overrides(c->ui) : 0;
    pthread_mutex_lock(&c->rx_mu);
    const ar8030_air_report r = fpvos_rx_osd(c->rx)->air;
    pthread_mutex_unlock(&c->rx_mu);
    c->armed = linked && r.low_power == 0 && r.low_setting == 1;
    if (ui_ov & 1) want.power = 0;
    if ((ui_ov & 2) && r.low_setting >= 0) want.low_power = r.low_setting;
    want.power = fpvos_air_fit(want.power, &c->air, &r);
    if (want.power && linked && r.models != c->air.models && r.versions != c->air.versions) { /* one its list has: it may have been set for another one */
        fpvos_air_choice k[FPVOS_AIR_LEVELS];
        const int n = fpvos_air_offer(r.model, r.fine_power == 1, (r.has & AR8030_AIR_PWR400) != 0, k);
        want.power = k[fpvos_air_chosen(k, n, want.power)].power;
    }
    __atomic_store_n(&c->peek.full, r.low_power == 0 && r.dbm > 20.0f ? 1u : 0u, __ATOMIC_RELAXED);
    int say, value;
    char text[64];
    const int ask = fpvos_air_step(&c->air, &want, &r, linked, now, &say, &value);
    if (ask) {
        pthread_mutex_lock(&c->s_mu);
        if (ask & FPVOS_AIR_ASK_POWER) fpvos_link_ask_power(&c->link, (unsigned)want.power);
        if (ask & FPVOS_AIR_ASK_LOW) fpvos_link_ask_low(&c->link, want.low_power);
        pthread_mutex_unlock(&c->s_mu);
    }
    fpvos_air_want want_most = want;
    if ((ui_ov & 1) && r.power) want_most.power = (int)r.power;
    pthread_mutex_lock(&c->s_mu);
    const int most = linked ? fpvos_air_most(&c->air, &want_most, &r) : 0, news = most && most != c->air_most;
    c->air_most = most;
    pthread_mutex_unlock(&c->s_mu);
    /* for the list "Air unit power", once it has said both in this link */
    char vtx[sizeof c->vtx], path[320];
    if (c->session && linked && r.models != c->air.models && r.versions != c->air.versions && fpvos_air_note(&r, vtx, sizeof vtx) == 0 && strcmp(vtx, c->vtx) != 0 &&
        fpvos_run_file(path, sizeof path, TG_FPVOS_VTX_FILE) == 0) {
        FILE *f = fopen(path, "we");
        if (f) {
            (void)fputs(vtx, f);
            (void)fclose(f);
        }
        memcpy(c->vtx, vtx, sizeof vtx);
        printf("join: air unit: it is a %s, finer levels of power %d, 400 mW %d\n", r.model, r.fine_power == 1, (r.has & AR8030_AIR_PWR400) != 0);
    }
    if (news) printf("join: air unit: %s, up to %d dBm\n", r.models != c->air.models ? r.model : "it has not said its model", most);
    if (ask & FPVOS_AIR_ASK_POWER) printf("join: air unit: its power setting is %u, asking for %d (mW, one more: up to)\n", r.power, want.power);
    if (ask & FPVOS_AIR_ASK_LOW) printf("join: air unit: asking for low power while disarmed: %s\n", want.low_power ? "on" : "off");
    if (fpvos_air_text(say, value, text, sizeof text))
        printf("join: \"%s\"%s\n", text, fpvos_osd_link_say(&c->osd, say, value) ? "" : " (the goggles' UI does not listen)");
}

/* The number of the last start and what was sent then (run/fpvos/told): the next receiver, after a loss, need not send it again */
static void join_told(const join_ctx *c, fpvos_told *to) {
    char path[320], line[320] = "";
    if (fpvos_run_file(path, sizeof path, TG_FPVOS_TOLD_FILE) != 0) return;
    FILE *f = fopen(path, to ? "re" : "we");
    if (!f) return;
    if (to) {
        if (!fgets(line, sizeof line, f)) line[0] = 0;
        fpvos_told_read(to, line);
    } else if (fpvos_told_text(&c->set.told, line, sizeof line) == 0) {
        (void)fprintf(f, "%s\n", line);
    }
    (void)fclose(f);
}

/* Once a second in a session: whether the settings are those of the air unit that is linked. With another one than last time they are exchanged
 * first, which takes a moment, and nothing of the old ones may be sent to it meanwhile */
static int join_unit(join_ctx *c, int linked) {
    uint8_t air[4];
    if (!linked) return 0;
    pthread_mutex_lock(&c->s_mu);
    memcpy(air, c->link.air, 4u);
    pthread_mutex_unlock(&c->s_mu);
    if (c->unit_writer) {
        int st = 0;
        if (waitpid(c->unit_writer, &st, WNOHANG) == 0) return 0;
        c->unit_writer = 0;
        c->unit_ok = 1;
        if (!WIFEXITED(st) || WEXITSTATUS(st) != 0) printf("join: air unit: its settings could not be written (%d), those there are count\n", st);
        else if (fpvos_unit_done(c->unit_air) != 0) printf("join: air unit: whose settings these are could not be written\n");
    } else if (!c->unit_ok || memcmp(air, c->unit_air, 4u) != 0) {
        memcpy(c->unit_air, air, 4u);
        c->unit_ok = 0;
        const int r = fpvos_unit_use(air, &c->unit_writer);
        if (r > 0) return 0;
        c->unit_ok = 1;
        if (r < 0) printf("join: air unit: its settings could not be put in place, those there are count\n");
    } else {
        return 1;
    }
    ar8030_picture_mode m;
    (void)fpvos_setting_video(&m);
    c->mode_other = memcmp(&m, &c->mode_set, sizeof m) != 0;
    return 1;
}

/* Once a second in a session: the settings of the air unit's camera, encoder and rate choice, one a second (fpvos_air_set.h) */
static void join_air_set(join_ctx *c, int linked) {
    int32_t want[FPVOS_SETS];
    uint8_t air[4], data[4];
    fpvos_setting_air_set(want);
    pthread_mutex_lock(&c->rx_mu);
    const ar8030_air_report r = fpvos_rx_osd(c->rx)->air;
    pthread_mutex_unlock(&c->rx_mu);
    pthread_mutex_lock(&c->au_mu);
    const ar8030_picture_mode m = fpvos_video_ask(c->mode_seen);
    pthread_mutex_unlock(&c->au_mu);
    pthread_mutex_lock(&c->s_mu);
    const int busy = c->link.set_left || c->link.mode_left;
    memcpy(air, c->link.air, 4u);
    pthread_mutex_unlock(&c->s_mu);
    if (linked && (busy || c->place.step == 2 || !m.width)) return; /* (without a picture yet the mode is not known) */
    if (linked && c->turn) {
        c->turn = 0;
        pthread_mutex_lock(&c->s_mu);
        fpvos_link_ask_mode(&c->link, m.width, m.height, m.fps);
        pthread_mutex_unlock(&c->s_mu);
        printf("join: air unit: having it start the camera anew, to turn the picture\n");
        return;
    }
    const int id = fpvos_air_set_step(&c->set, want, &r, air, linked, c->armed);
    if (id < 0) return;
    const unsigned len = fpvos_set_data(id, want[id], data);
    pthread_mutex_lock(&c->s_mu);
    fpvos_link_ask_set(&c->link, k_fpvos_set[id].cmd, data, len);
    pthread_mutex_unlock(&c->s_mu);
    c->turn = id == FPVOS_SET_ROTATE;
    join_told(c, NULL);
    printf("join: air unit: setting %s to %d\n", k_fpvos_set[id].key, (int)want[id]);
}

/* Once a second, linked: the air unit is told in how many strips to send a picture until it does, whole ones too: another receiver may have asked
 * for strips. The decoders are set up for one number of them, so another one takes a new receiver, not in flight. */
static void join_strips(join_ctx *c, int linked, uint64_t now) {
    pthread_mutex_lock(&c->rx_mu);
    const uint32_t infos = fpvos_rx_osd(c->rx)->air.infos;
    const int most = fpvos_rx_osd(c->rx)->air.strips, said = fpvos_rx_osd(c->rx)->air.strips_now;
    pthread_mutex_unlock(&c->rx_mu);
    if (infos) __atomic_store_n(&c->strips_most, most, __ATOMIC_RELAXED);
    const int failed = fpvos_video_strips_failed(c->vout), next = c->session ? fpvos_setting_strips() : c->strips;
    if (g_stop || __atomic_load_n(&c->again, __ATOMIC_ACQUIRE)) return;
    if (failed || __atomic_load_n(&c->gate_anew, __ATOMIC_RELAXED)) { /* in flight too: nothing else would bring the picture back */
        if (failed) {
            c->strips_bad = 1;
            fpvos_strips_try(-c->strips); /* mark failed so menu shows FAILED, OFF */
        }
        join_video_again(c, failed ? "strips: the decoders failed" : "strips: the air unit no longer sends them", FPVOS_END_SETTING);
        return;
    }
    if (next == c->strips || c->armed || c->place.step > 1 || (c->ui && !fpvos_ui_menu_closed(c->ui))) {
        c->strips_step = 0;
    } else if (!c->strips_step || next != c->strips_next) {
        c->strips_next = next;
        c->strips_step = 1;
    } else {
        c->strips_step = 0;
        join_video_again(c, "strips changed", FPVOS_END_SETTING);
        return;
    }
    const int seen = __atomic_load_n(&c->strips_seen, __ATOMIC_RELAXED);
    const int want = most >= c->strips_use && __atomic_load_n(&c->gate.kind, __ATOMIC_RELAXED) != FPVOS_GATE_WHOLE ? c->strips_use : 1;
    /* On a new link it goes on with strips but says it sends whole pictures, and does so some seconds later if it is not asked again */
    if (!linked || !c->live_tx || most < 2 || (said == want && (!seen || seen == want)) || now - c->strips_asked_us < JOIN_STRIPS_EVERY_US) return;
    const uint8_t n = (uint8_t)want;
    pthread_mutex_lock(&c->s_mu);
    const int busy = c->link.set_left != 0u;
    if (!busy) fpvos_link_ask_set(&c->link, AR8030_CMD_STRIPS, &n, 1u);
    pthread_mutex_unlock(&c->s_mu);
    if (busy) return;
    c->strips_asked_us = now;
    printf("join: strips: the air unit says %d and sends %d, asking for %d\n", said, seen, want);
}

/* "Refresh Sync", once a second in a session: what the screen asks of the air unit's camera (fpvos_lead.h) goes there */
static void join_lead(join_ctx *c, int linked) {
    pthread_mutex_lock(&c->rx_mu);
    const float fastest = fpvos_rx_osd(c->rx)->air.camlock;
    pthread_mutex_unlock(&c->rx_mu);
    const int sync = fpvos_setting_sync();
    fpvos_video_lead_camera(c->vout, linked && c->live_tx && sync ? (double)fastest : 0.0, sync == 2);
    uint32_t period, anchor;
    const uint32_t seq = fpvos_video_lead(c->vout, &period, &anchor);
    if (!linked || !c->live_tx || seq == c->lead_sent) return;
    uint8_t d[9] = { period != 0u };
    for (int i = 0; i < 4; i++) d[1 + i] = (uint8_t)(period >> (8 * i)), d[5 + i] = (uint8_t)(anchor >> (8 * i));
    pthread_mutex_lock(&c->s_mu);
    const int busy = c->link.set_left != 0u;
    if (!busy) fpvos_link_ask_set(&c->link, AR8030_CMD_CAM_LOCK, d, sizeof d);
    pthread_mutex_unlock(&c->s_mu);
    if (busy) return;
    c->lead_sent = seq;
    if ((period != 0u) != c->lead_holds) printf("join: camera: %s\n", period ? "asking the air unit to hold it to this screen" : "letting it go");
    c->lead_holds = period != 0u;
}

/* "Max MCS" and "Link profile": the modem takes them up as the link runs */
static void join_rate_setting(join_ctx *c) {
    const int mcs = fpvos_setting_max_mcs(), profile = fpvos_setting_profile();
    if (mcs == c->max_mcs && profile == c->profile) return;
    printf("join: rate: up to MCS %d (-1: no limit), profile %d from now on\n", mcs, profile);
    c->max_mcs = mcs;
    c->profile = profile;
}

/* "Video mode": the decoder is set up for one size, so for another it takes a new receiver. Not in flight, and only for one that stays for a
 * second: in the menu others are passed on the way. The air unit is told before the end, so its camera starts while the receiver does. */
static void join_video_setting(join_ctx *c, int linked) {
    ar8030_picture_mode m;
    c->mode_rate = fpvos_setting_video(&m);
    if (!memcmp(&m, &c->mode_set, sizeof m)) c->mode_other = 0;
    if (!memcmp(&m, &c->mode_set, sizeof m) || c->armed || g_stop || __atomic_load_n(&c->again, __ATOMIC_ACQUIRE) ||
        (c->ui && !fpvos_ui_menu_closed(c->ui))) {
        c->mode_step = 0;
        return;
    }
    if (!c->mode_step || memcmp(&m, &c->mode_next, sizeof m) != 0) {
        c->mode_next = m;
        c->mode_step = 1;
        return;
    }
    if (linked && c->live_tx && c->mode_step++ == 1) {
        pthread_mutex_lock(&c->s_mu);
        fpvos_link_ask_mode(&c->link, m.width, m.height, m.fps);
        pthread_mutex_unlock(&c->s_mu);
        printf("join: video: %ux%u at %u is set now, telling the air unit\n", m.width, m.height, m.fps);
        return;
    }
    c->mode_step = 0;
    join_video_again(c, "resolution changed", FPVOS_END_SETTING);
}

/* Once a second: the link goes to the channel that is chosen (fpvos_channels.h), armed or not. The modem goes along by itself: for that it has to
 * follow the bursts by itself. */
static void join_place(join_ctx *c, int linked) {
    if (!c->session && !c->seek) return; /* --no-seek */
    if (!linked || !c->live_tx || fpvos_ch_row(c->channel) < 0 || !(c->track & S2_FIQ_TRACK_REPLIES) || !join_width_seek(c)) return;
    pthread_mutex_lock(&c->s_mu);
    const int busy = c->link.set_left != 0u;
    const uint32_t links = c->link.links;
    pthread_mutex_unlock(&c->s_mu);
    if (busy) return;
    fpvos_place *p = &c->place;
    const uint64_t came = __atomic_load_n(&c->burst_us, __ATOMIC_RELAXED);
    const int told = came && join_now_us() < came + WIDTH_GONE_US && __atomic_load_n(&c->burst_head[5], __ATOMIC_RELAXED) >= 64u;
    const int clean = told ? (int)(__atomic_load_n(&c->burst_head[15], __ATOMIC_RELAXED) >> 24) : 0;
    const int chosen = fpvos_ch_load(c->data), step = fpvos_place_step(p, chosen, links, c->channel, &c->levels, clean), hop = chosen == FPVOS_CH_HOP;
    if (step == FPVOS_PLACE_LIST && chosen == FPVOS_CH_AUTO)
        printf("join: channel: AUTO: %d MHz (on %d, the signal %d dB over the noise there; 0: not known)\n", fpvos_ch_mhz(p->to), fpvos_ch_mhz(c->channel), clean);
    if (step == FPVOS_PLACE_LIST || step == FPVOS_PLACE_GO) {
        pthread_mutex_lock(&c->s_mu);
        if (step == FPVOS_PLACE_LIST) fpvos_link_ask_channels(&c->link, p->khz, p->n);
        else fpvos_link_ask_move(&c->link, (uint32_t)fpvos_ch_mhz(p->to) * 1000u, hop);
        pthread_mutex_unlock(&c->s_mu);
    }
    if (step == FPVOS_PLACE_GO && hop) printf("join: channel: AUTO HOP: the air unit chooses from now on, from %d MHz\n", fpvos_ch_mhz(p->to));
    else if (step == FPVOS_PLACE_GO) printf("join: channel: %s: telling the air unit to go to %d MHz (on %d)\n", chosen > 0 ? "chosen" : "AUTO", fpvos_ch_mhz(p->to), fpvos_ch_mhz(c->channel));
    else if (step == FPVOS_PLACE_THERE && !hop) printf("join: channel: on %d MHz\n", fpvos_ch_mhz(c->channel));
    else if (step == FPVOS_PLACE_NOT) printf("join: channel: the air unit does not go to %d MHz: it stays on %d\n", fpvos_ch_mhz(p->to), fpvos_ch_mhz(c->channel));
}

/* The link is on this channel from now on. s_mu is held, or nothing runs yet. */
static void join_on_channel(join_ctx *c, uint8_t channel) {
    c->channel = c->link.channel = channel;
    if (c->session) fpvos_ch_note(c->channel_path, channel);
}

/* Between streams: listen on another channel */
static int join_tune(join_ctx *c, int channel) {
    s2_rx_stats st;
    if (s2_bridge_tune_5g((uint32_t)fpvos_ch_mhz(channel), 0x104u, &st, 5000) != 0) return -1;
    pthread_mutex_lock(&c->s_mu);
    join_on_channel(c, (uint8_t)channel);
    c->on_air = 0u; /* said before that */
    pthread_mutex_unlock(&c->s_mu);
    return 0;
}

/* AUTO: how loud each channel is, before the link. The gain settles first; then the radio's own measure of a millisecond now and then. */
#define LEVEL_SETTLE_US 90000u
#define LEVEL_EVERY_US  8000u
#define LEVEL_TIMES     16
static int join_float_cmp(const void *a, const void *b) {
    const float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}
static void join_levels(join_ctx *c) {
    const int from = c->channel;
    c->levels.known = 0;
    for (int i = 0; i < FPVOS_NCH && !g_stop; i++) {
        float p[LEVEL_TIMES], sum = 0.0f, low = 0.0f;
        int n = 0;
        if (join_tune(c, FPVOS_CH[i].index) != 0) return;
        usleep(LEVEL_SETTLE_US);
        for (int k = 0; k < LEVEL_TIMES; k++) {
            struct fpvos_l1c_mbox mb;
            usleep(LEVEL_EVERY_US);
            if (s2_bridge_read_shm((uint32_t)TG_S2DSP_L1C_DTCM_GLOBAL, &mb, sizeof mb, 1000) != 0) return;
            if (mb.rx_power[0] == 0u || mb.rx_power[1] == 0u) continue; /* it is just being measured */
            p[n] = 1e-3f;
            for (int a = 0; a < 2; a++) {
                const float by = powf(10.0f, 0.2f * (float)mb.gain_idx[a]); /* 2 dB less gain a step */
                p[n] += (float)mb.rx_power[a] * by;
            }
            sum += p[n++];
        }
        if (n < LEVEL_TIMES / 2) {
            (void)join_tune(c, from);
            return;
        }
        qsort(p, (size_t)n, sizeof *p, join_float_cmp);
        for (int k = 0; k < n / 4; k++) low += p[k];
        c->levels.mean[i] = 10.0f * log10f(sum / (float)n);
        c->levels.low[i] = 10.0f * log10f(low / (float)(n / 4));
    }
    if (join_tune(c, from) != 0 || g_stop) return;
    c->levels.known = 1;
    printf("join: channel: how loud, on average / when quiet:");
    for (int i = 0; i < FPVOS_NCH; i++) printf(" %d MHz %.1f/%.1f dB%s", FPVOS_CH[i].mhz, (double)c->levels.mean[i], (double)c->levels.low[i], i + 1 < FPVOS_NCH ? "," : "\n");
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

/* A slot from a wide link: what a gap was like, for the log. The bursts' place tells whether the air unit has moved, the power where they
 * were to be whether there was a signal. */
static void join_gap_slot(join_ctx *c) {
    const uint32_t *h = c->burst_head;
    const uint32_t taken = h[5], missed = h[9] & 0xffffu, power = h[12] > h[13] ? h[12] : h[13];
    if (c->gap.over != __atomic_load_n(&c->gap.told, __ATOMIC_ACQUIRE)) return; /* the last one is not in the log yet */
    if (taken && !missed && !(h[14] >> 31)) {
        if (c->gap.n >= 4u && c->gap.mhz == (h[6] & 0xffu)) {
            memcpy(c->gap.after, h, sizeof c->gap.after);
            memcpy(c->gap.gain_after, c->gain_tlm, sizeof c->gap.gain_after);
            c->gap.us = join_now_us() - c->gap.since;
            c->gap.n = 0u;
            __atomic_store_n(&c->gap.over, c->gap.over + 1u, __ATOMIC_RELEASE);
            return; /* the values from before it stay until they are in the log */
        }
        c->gap.n = 0u;
        c->gap.at = h[4];
        c->gap.step = (int32_t)h[8];
        c->gap.mhz = h[6] & 0xffu;
        c->gap.finds = h[9] >> 16 & 0xffu;
        memcpy(c->gap.gain, c->gain_tlm, sizeof c->gap.gain);
        c->gap.since = join_now_us();
        return;
    }
    if (!c->gap.n++) c->gap.low = c->gap.high = power;
    if (power < c->gap.low) c->gap.low = power;
    if (power > c->gap.high) c->gap.high = power;
}

/* The carrier as the wide status line has it */
static double wide_hz(const fpvos_wide_shape *s, int32_t step) { return step / 4294967296.0 * 1000.0 * s->per_ms + 480062.5; }

/* USB thread */
static void join_fall_slot(join_ctx *c, const uint8_t *slot) {
    uint32_t gain[4], comb[2];
    if (__atomic_load_n(&c->falls_due, __ATOMIC_ACQUIRE)) return; /* it is not in the log yet */
    memcpy(gain, slot + S2_FIQ_RXGAIN_OFF, 8u);
    memcpy(gain + 2, slot + S2_FIQ_RXGAIN2_OFF, 8u);
    memcpy(comb, slot + S2_FIQ_COMB_OFF, 4u);
    memcpy(comb + 1, slot + S2_FIQ_COMB2_OFF, 4u);
    if (fpvos_fall_put(&c->falls_kept, (const uint32_t *)(const void *)slot, gain, comb)) __atomic_store_n(&c->falls_due, 1, __ATOMIC_RELEASE);
}
static void join_fall_report(join_ctx *c) {
    if (!__atomic_load_n(&c->falls_due, __ATOMIC_ACQUIRE)) return;
    char text[FPVOS_FALL_TEXT];
    fpvos_fall_say(&c->falls_kept, text, sizeof text);
    fpvos_fall_done(&c->falls_kept);
    __atomic_store_n(&c->falls_due, 0, __ATOMIC_RELEASE);
    printf("join: half bursts failed at %s\n", text);
}

static void join_gap_report(join_ctx *c) {
    const uint32_t over = __atomic_load_n(&c->gap.over, __ATOMIC_ACQUIRE);
    if (over == c->gap.told) return;
    fpvos_wide_shape s;
    if (fpvos_wide_shape_of(c->gap.mhz, &s) == 0) {
        const double period = s.period_q8 / 256.0 / 122.88, away = fpvos_wide_from(&s, c->gap.after[4], c->gap.at) / 16.0 / s.per_ms * 1000.0;
        printf("join: gap: %u ms at %u MHz, back %+.0f us off its place, carrier %+.0f Hz, then %+.0f, %u searches, power there %u to %u (%u/%u after), gain %u/%u, then %u/%u steps down\n",
               (unsigned)(c->gap.us / 1000u), c->gap.mhz, remainder(away, period), wide_hz(&s, c->gap.step), wide_hz(&s, (int32_t)c->gap.after[8]), ((c->gap.after[9] >> 16) - c->gap.finds) & 0xffu, c->gap.low, c->gap.high,
               c->gap.after[12], c->gap.after[13], c->gap.gain[0] >> 24 & 0x7fu, c->gap.gain[1] >> 24 & 0x7fu, c->gap.gain_after[0] >> 24 & 0x7fu, c->gap.gain_after[1] >> 24 & 0x7fu);
    }
    __atomic_store_n(&c->gap.told, over, __ATOMIC_RELEASE);
}

/* Every 50 ms in a session: the samples to the run folder, for whoever looks into a flight. At most 10 MB; a session's
 * file takes the place of the last one's with its first samples. */
#define PEEK_QUEUE 64u
#define PEEK_LOW   150u
#define PEEK_FULL  1100u
#define PEEK_JUMPS 200u  /* whole slots, 2 MB, in a file of their own */
/* A burst that got louder (fpvos_peek.h): by how much on each antenna, to the log; and as it is, to the file */
static void join_jump_write(join_ctx *c, const uint32_t *s, const uint32_t *jump) {
    double db[4];
    if (c->peek.jumps >= PEEK_JUMPS) return;
    for (int a = 0; a < 4; a++) {
        double p[2];
        for (int part = 0; part < 2; part++) {
            const uint32_t *v = jump + FPVOS_PEEK_INFO + (part * 4 + a) * FPVOS_JUMP_EACH;
            double re = 0.0, im = 0.0, all = 0.0;
            for (int i = 0; i < FPVOS_JUMP_EACH; i++) {
                const double x = (int16_t)(v[i] & 0xffffu), y = (int16_t)(v[i] >> 16);
                re += x, im += y, all += x * x + y * y;
            }
            p[part] = (all - (re * re + im * im) / FPVOS_JUMP_EACH) / FPVOS_JUMP_EACH;
        }
        db[a] = 10.0 * log10((p[1] + 1e-3) / (p[0] + 1e-3));
    }
    printf("join: a burst got louder within its first half, %u MHz: antennas %+.1f %+.1f %+.1f %+.1f dB, shift %u, less by %06x\n", s[6] & 0xffu, db[0], db[1], db[2], db[3],
           jump[FPVOS_JUMP_TIMES], jump[FPVOS_JUMP_EASED]);
    if (!c->peek.jf) {
        char path[256];
        if (fpvos_run_file(path, sizeof path, "jumps.bin") != 0 || !(c->peek.jf = fopen(path, "wb"))) c->peek.jumps = PEEK_JUMPS;
    }
    if (c->peek.jf && fwrite(s, 1, FPVOS_BURST_SLOT, c->peek.jf) != FPVOS_BURST_SLOT) c->peek.jumps = PEEK_JUMPS;
    if (c->peek.jf) (void)fflush(c->peek.jf);
    c->peek.jumps++;
}
static void join_peek_write(join_ctx *c) {
    if (!c->session) return;
    if (!c->peek.slots) {
        uint8_t *q = malloc((size_t)PEEK_QUEUE * FPVOS_BURST_SLOT);
        __atomic_store_n(&c->peek.slots, q, __ATOMIC_RELEASE);
        return;
    }
    const uint32_t head = __atomic_load_n(&c->peek.head, __ATOMIC_ACQUIRE);
    for (; c->peek.tail != head; __atomic_store_n(&c->peek.tail, c->peek.tail + 1u, __ATOMIC_RELEASE)) {
        const uint32_t *s = (const uint32_t *)(const void *)(c->peek.slots + (size_t)(c->peek.tail % PEEK_QUEUE) * FPVOS_BURST_SLOT);
        const uint32_t *jump = fpvos_jump_there(s);
        if (jump) {
            join_jump_write(c, s, jump);
            continue;
        }
        const uint32_t full = s[3]; /* join_peek_slot()'s */
        if (c->peek.n[full] >= (full ? PEEK_FULL : PEEK_LOW)) continue;
        if (!c->peek.f) {
            char path[256];
            if (fpvos_run_file(path, sizeof path, "samples.bin") != 0 || !(c->peek.f = fopen(path, "wb"))) {
                c->peek.n[0] = PEEK_LOW, c->peek.n[1] = PEEK_FULL;
                continue;
            }
            printf("join: keeping samples in %s\n", path);
        }
        if (fwrite(s, 1, FPVOS_PEEK_FILE, c->peek.f) != FPVOS_PEEK_FILE) c->peek.n[0] = PEEK_LOW, c->peek.n[1] = PEEK_FULL;
        else if (++c->peek.n[full] == (full ? PEEK_FULL : PEEK_LOW)) printf("join: enough samples at %s power\n", full ? "full" : "low");
        if (c->peek.tail + 1u == head) (void)fflush(c->peek.f);
    }
}
/* USB thread: word 3, the bridge's clock, gives way to what is known of the power */
static void join_peek_slot(join_ctx *c, const uint8_t *slot) {
    uint8_t *q = __atomic_load_n(&c->peek.slots, __ATOMIC_ACQUIRE);
    const int jump = fpvos_jump_there((const uint32_t *)(const void *)slot) != NULL;
    if (!q || !(jump || fpvos_peek_there((const uint32_t *)(const void *)slot)) || c->peek.head - __atomic_load_n(&c->peek.tail, __ATOMIC_ACQUIRE) >= PEEK_QUEUE) return;
    q += (size_t)(c->peek.head % PEEK_QUEUE) * FPVOS_BURST_SLOT;
    if (jump) {
        memcpy(q, slot, FPVOS_BURST_SLOT);
    } else {
        memcpy(q, slot, FPVOS_PEEK_FILE_TLM);
        memcpy(q + FPVOS_PEEK_FILE_TLM, slot + FPVOS_BURST_SLOT_TLM, FPVOS_PEEK_FILE - FPVOS_PEEK_FILE_TLM);
    }
    const uint32_t full = __atomic_load_n(&c->peek.full, __ATOMIC_RELAXED);
    memcpy(q + 12u, &full, sizeof full);
    __atomic_store_n(&c->peek.head, c->peek.head + 1u, __ATOMIC_RELEASE);
}

static int join_fiq_cb(const uint8_t *slot, void *ctx) {
    join_ctx *c = (join_ctx *)ctx;
    uint32_t mark;
    if (g_stop) c->halt = 1;
    memcpy(&mark, slot + 24u, 4u);
    const int wide = (mark & 0xff000000u) == S2_FIQ_WIDE; /* not for the receiver */
    if (!wide) join_enqueue(c, slot);
    s2_sched_tlm_from_slot(slot, &c->tlm);
    c->tlm_valid = 1;
    memcpy(c->gain_tlm, slot + S2_FIQ_RXGAIN_OFF, 8u);
    memcpy(c->gain_tlm + 2, slot + S2_FIQ_RXGAIN2_OFF, 8u);
    memcpy(&c->comb_tlm, slot + S2_FIQ_COMB_OFF, sizeof c->comb_tlm);
    memcpy(&c->comb_tlm2, slot + S2_FIQ_COMB2_OFF, sizeof c->comb_tlm2);
    memcpy(&c->comb_excl, slot + S2_FIQ_COMB_EXCL_OFF, sizeof c->comb_excl);
    c->on_air = (uint8_t)fpvos_hop_channel(c->comb_excl >> 8 & 0xffffu);
    __atomic_store_n(&c->hops, c->comb_excl >> 24, __ATOMIC_RELAXED);
    c->comb_excl &= 15u;
    jp_frame(slot);
    jp_gap();
    uint32_t len;
    memcpy(&len, slot + 28u, 4u);
    uint32_t say;
    memcpy(&say, slot + S2_FIQ_SAY_OFF, sizeof say);
    c->say_done = say & 0xffffu;
    __atomic_store_n(&c->falls, (uint8_t)(say >> 24), __ATOMIC_RELAXED);
    memcpy(&say, slot + S2_FIQ_RATE_OFF, sizeof say);
    __atomic_store_n(&c->rate_report, say, __ATOMIC_RELAXED);
    memcpy(&say, slot + S2_FIQ_WIDTH_OFF, sizeof say);
    __atomic_store_n(&c->width_report, say, __ATOMIC_RELAXED);
    memcpy(&say, slot + S2_FIQ_PWR_OFF, sizeof say);
    __atomic_store_n(&c->pwr_report, say, __ATOMIC_RELAXED);
    memcpy(c->correct, slot + S2_FIQ_CORRECT_OFF, sizeof c->correct);
    memcpy(c->hurt, slot + S2_FIQ_HURT_OFF, sizeof c->hurt);
    memcpy(&say, slot + S2_FIQ_KEYS_OFF, sizeof say);
    __atomic_store_n(&c->keys_report, say, __ATOMIC_RELAXED);
    if (c->say_step == SAY_NEWS && c->say_done) c->packet = (uint8_t)(say >> 16);
    if (len == S2_FIQ_WORDS_BYTES) memcpy(&c->track, slot + S2_FIQ_WORDS_OFF + 12u, 4u);
    if (len == S2_FIQ_BURST_BYTES) {
        memcpy(c->burst_head, slot, sizeof c->burst_head);
        memcpy(&c->burst_bend, slot + 64u + 4u * FPVOS_BURST_BEND, sizeof c->burst_bend);
        __atomic_store_n(&c->burst_us, join_now_us(), __ATOMIC_RELAXED);
        join_gap_slot(c);
        join_fall_slot(c, slot);
        join_peek_slot(c, slot);
    }
    if (__atomic_load_n(&c->ring_on, __ATOMIC_ACQUIRE) && len != S2_FIQ_BINS_BYTES && len != S2_FIQ_WORDS_BYTES &&
        len != S2_FIQ_SEEK_BYTES && len != S2_FIQ_BURST_BYTES && (c->probe_width < 20 || wide) &&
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
    if (g_stop) ((join_ctx *)ctx)->halt = 1;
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
    if (c->on_air && c->on_air != l->channel && c->say_step != SAY_ALWAYS_GOES_ON && c->say_step != SAY_GO) {
        /* The link is on another channel, and our reports name it: the messages the modem keeps are to be made anew, as it goes on */
        printf("join: channel: the link is on %d MHz now\n", fpvos_ch_mhz(c->on_air));
        join_on_channel(c, c->on_air);
        if (c->say_step == SAY_NEWS) {
            a = fpvos_link_always(l);
            c->say_asks = 0u;
            c->say_key = -1;
            c->say_step = SAY_ALWAYS_GOES_ON;
        }
    }
    if (c->say_step == SAY_NEWS && l->login && (!c->say_login || now - c->say_t0 >= JOIN_LOGIN_US)) {
        c->slot_for = -1;
        c->say_step = SAY_STOP;
    }
    if (c->say_step == SAY_NEWS) {
        if (c->say_login && !l->login) {
            c->say_step = SAY_ALWAYS_GOES_ON;
        } else if (fpvos_link_commands(l) || l->mcs_left) {
            uint32_t next[FPVOS_LOOP_WORDS], count = 0u;
            const uint32_t kind = fpvos_link_commands(l) ? FPVOS_SAY_COMMAND : FPVOS_SAY_TIMES;
            for (;;) { /* the same message in a row is one order */
                fpvos_link was = *l;
                const int ok = (fpvos_link_commands(l) || l->mcs_left) &&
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
        } else if (c->say_rates < FPVOS_SAY_RATE_SETS * FPVOS_RATES) {
            /* What a rate turns over in a reply: the same one with and without it. Once, the patterns stay with the modem. */
            const uint32_t rate = c->say_rates % FPVOS_RATES, set = c->say_rates / FPVOS_RATES;
            uint32_t none[FPVOS_LOOP_WORDS];
            a.login = 0;
            a.mcs = FPVOS_LINK_NO_MCS;
            if (set & 2u) a.key_left = 1u; /* any command will do */
            fpvos_link b = a;
            fpvos_link_ask_rate(&b, k_fpvos_rate[rate].mcs, set & 1u ? 0u : 1u); /* (odd numbers name it) */
            if (fpvos_link_message(&a, 1u, c->carrier_hz, c->tx_rms, none) != 0 ||
                fpvos_link_message(&b, 1u, c->carrier_hz, c->tx_rms, c->say_msg) != 0) return 0;
            for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) c->say_msg[i] ^= none[i];
            c->say_rates++;
            join_say_order(c, FPVOS_SAY_RATE, FPVOS_SAY_RATE_AT(rate, set & 1u, set >> 1));
            return 1;
        } else if (c->say_pwrs < 2u * FPVOS_SAY_PWR_PARTS) {
            /* The same for a request for the air unit's power: one for 0 dBm, and what each bit of the level turns over */
            const uint32_t part = c->say_pwrs % FPVOS_SAY_PWR_PARTS, command = c->say_pwrs / FPVOS_SAY_PWR_PARTS;
            uint32_t none[FPVOS_LOOP_WORDS];
            a.login = 0;
            a.mcs = FPVOS_LINK_NO_MCS;
            if (command) a.key_left = 1u;
            fpvos_link b = a;
            a.dbm = part ? 1 : 0;
            b.dbm = part ? 1 + (1 << (part - 1u)) : 1;
            if (fpvos_link_message(&a, 1u, c->carrier_hz, c->tx_rms, none) != 0 ||
                fpvos_link_message(&b, 1u, c->carrier_hz, c->tx_rms, c->say_msg) != 0) return 0;
            for (uint32_t i = 0u; i < FPVOS_LOOP_WORDS; i++) c->say_msg[i] ^= none[i];
            c->say_pwrs++;
            join_say_order(c, FPVOS_SAY_RATE, FPVOS_SAY_PWR_AT(part, command));
            return 1;
        } else if (c->width && c->say_asks < 4u) {
            /* The packets that ask the air unit for a width. Once, they stay with the modem too. */
            a.login = 0;
            a.mcs = FPVOS_LINK_NO_MCS;
            fpvos_link_ask_width(&a, (uint8_t)(2u + c->say_asks));
            if (fpvos_link_message(&a, 0u, c->carrier_hz, c->tx_rms, c->say_msg) != 0) return 0;
            join_say_order(c, FPVOS_SAY_WIDTH, 2u + c->say_asks);
            c->say_asks++;
            return 1;
        } else if (!l->login && c->say_key != (int)(__atomic_load_n(&c->keys_report, __ATOMIC_RELAXED) & 0xffu)) {
            /* The packet with which the modem asks for a keyframe when it sees that one is needed. The air unit takes a command once
             * by its number: a new one after each. */
            a.login = 0;
            a.mcs = FPVOS_LINK_NO_MCS;
            a.key_left = 1u;
            a.key_no = l->msg_no++;
            if (fpvos_link_message(&a, 0u, c->carrier_hz, c->tx_rms, c->say_msg) != 0) return 0;
            c->say_key = (int)(__atomic_load_n(&c->keys_report, __ATOMIC_RELAXED) & 0xffu);
            join_say_order(c, FPVOS_SAY_WIDTH, FPVOS_SAY_KEY);
            return 1;
        } else if (c->width && c->widths_want != c->say_widths) {
            c->say_widths = c->widths_want;
            join_say_order(c, FPVOS_SAY_WIDTHS, (uint32_t)c->say_widths);
            return 1;
        } else if ((c->policy_want | (l->login ? 0 : 1 << 5)) != c->say_policy) {
            c->say_policy = c->policy_want | (l->login ? 0 : 1 << 5);
            join_say_order(c, FPVOS_SAY_POLICY, (uint32_t)c->say_policy);
            return 1;
        } else if (c->air_fixed != c->say_fixed) {
            c->say_fixed = c->air_fixed;
            join_say_order(c, FPVOS_SAY_AIR_FIXED, (uint32_t)c->say_fixed);
            return 1;
        } else if (c->air_most != c->say_most) {
            c->say_most = c->air_most;
            join_say_order(c, FPVOS_SAY_AIR_MOST, (uint32_t)c->say_most);
            return 1;
        } else if (c->say_most && c->air_said != c->say_said) {
            c->say_said = c->air_said;
            join_say_order(c, FPVOS_SAY_AIR_SAID, c->say_said & 0xffu);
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
        c->say_policy = c->say_key = -1; /* it takes the link for gone */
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
    const int air_id = __atomic_load_n(&c->air_id, __ATOMIC_ACQUIRE);
    /* What the modem needs before it may go wide: this air unit's symbol 0 in the image, and when the replies are due at each width */
    if (c->width && air_id && air_id != c->burst_for && __atomic_load_n(&c->width_narrow, __ATOMIC_ACQUIRE)) {
        const int words = ar8030_burst_sym0_row(c->width >= 20 ? 4 : c->width / 5, (uint8_t)(air_id - 1), c->burst_row);
        __atomic_store_n(&c->burst_for, air_id, __ATOMIC_RELEASE);
        pk->a0 = s2_bridge_burst_sym0(c->burst_row, (size_t)words);
        if (pk->a0) {
            pk->op = S2_DUPLEX_OP_WRITE;
            pk->a1 = pk->len = 4u * (uint32_t)words;
            pk->data = (const uint8_t *)c->burst_row;
            pthread_mutex_unlock(&c->a_mu);
            c->last_pkt_us = now;
            return 1;
        }
        fprintf(stderr, "join: width: the image has no symbol 0 to change\n");
    }
    if (c->width && c->shifts < 3u) {
        static const int k_mhz[3] = { 10, 20, 40 };
        const int mhz = k_mhz[c->shifts];
        const char *shift = getenv("FPVOS_WIDTH_SHIFT"); /* bench, us */
        pk->op = S2_DUPLEX_OP_WIDE;
        pk->a0 = FPVOS_BURST_ORDER_SHIFT | (uint32_t)mhz;
        pk->a1 = (uint32_t)(int32_t)lround((shift ? atoi(shift) : fpvos_width_shift(mhz)) * JOIN_TICKS_PER_US);
        __atomic_store_n(&c->shifts, c->shifts + 1u, __ATOMIC_RELEASE);
        pthread_mutex_unlock(&c->a_mu);
        c->last_pkt_us = now;
        return 1;
    }
    if (c->wide_req) {
        pk->op = S2_DUPLEX_OP_WIDE;
        pk->a0 = (uint32_t)c->wide_req - 1u;
        if (pk->a0 && c->comb_ants == 4) pk->a0 |= getenv("FPVOS_JOIN_PROBE_PACKED") ? S2_WIDE_PACKED : S2_WIDE_QUAD;
        const char *lpf = getenv("FPVOS_JOIN_LPF");
        pk->a1 = lpf ? (uint32_t)strtoul(lpf, NULL, 0) : 0u;
        c->wide_req = 0;
        pthread_mutex_unlock(&c->a_mu);
        c->last_pkt_us = now;
        return 1;
    }
    if (c->gain_req) {
        c->gain_req = 0;
        pk->op = S2_DUPLEX_OP_RXGAIN;
        pk->a0 = c->gain_bench;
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
        else if (!strncmp(a, "--fem2=", 7)) {
            unsigned t2 = 0, r2 = 0;
            if (sscanf(a + 7, "%x:%x", &t2, &r2) == 2 && t2 <= 0xffu && r2 <= 0xffu) {
                fe->fem_bank2_en = 1u; fe->fem_bank2_tx = (uint8_t)t2; fe->fem_bank2_rx = (uint8_t)r2;
            }
        }
        else if (!strcmp(a, "--rx-off")) fe->rx_off = TG_S2DSP_BOARD_N3 ? 2u : 1u;   /* ant 2/3 */
        else if (!strcmp(a, "--no-rx-mute")) { /* ant 0/1; on the N3 they are on the chip that transmits */
            fe->rx_mute = 0u;
            if (TG_S2DSP_BOARD_N3) fe->rx_off = 0u;
        }
        else if (i == 2 && !strcmp(a, "--session")) { /* handled by cmd_join */ }
        else if (!strcmp(a, "--free-run") || !strcmp(a, "--no-seek") || !strcmp(a, "--no-both") || !strncmp(a, "--width=", 8) || !strncmp(a, "--video=", 8) || !strcmp(a, "--free-panel") ||
                 !strcmp(a, "--quad") || !strncmp(a, "--region=", 9) || !strncmp(a, "--tx-power=", 11) || !strncmp(a, "--tx-cap=", 9) || !strncmp(a, "--air-power=", 12) ||
                 !strncmp(a, "--tx-rms=", 9) || !strcmp(a, "--no-tx-cal")) { /* handled by cmd_join */ }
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
    uint32_t           ramp_ms, ramp_from; /* FPVOS_GAIN_RAMP; where it began, 0: not yet */
    uint64_t           ramp_t0, halves, passes;
    uint8_t            falls;         /* c->falls at the last look */
    uint32_t           notes;         /* of fpvos_rx_order_notes(), told so far */
    uint32_t           correct[2];    /* the bridge's count of correction jobs at the last status */
    uint16_t           requests;      /* the modem's count of them at the last look */
    int                fell_from;     /* the modem left it at fell_at, and it still comes; 0: none */
    uint64_t           fell_at;
    uint32_t           good, seen;    /* pictures at the last look: without an error, shown */
    uint64_t           peak_n, peak_sum, halves_n, passes_sum;
    uint64_t           last_vbytes, last_key, last_ask;
    uint64_t           video_t0; /* the last time video came, or was asked for */
    uint64_t           last_coded[2]; /* blocks, failed blocks */
    uint64_t           last_lk;
    uint64_t           last_osd, osd_bytes, osd_blocks, osd_bad; /* at the last values for DJI's OSD */
    uint32_t           hud_pictures;                               /* pictures shown then */
    uint64_t           hud_us;                                     /* at the HUD's last numbers */
    int                hud_kbps, hud_quality, hud_fps;             /* of the last whole second */
    ar8030_picture_mode mode_told;    /* what the log says last */
    uint64_t           mode_t;        /* last request for another, and how many */
    uint32_t           mode_asks;
    uint32_t           video_asks;  /* in a row, without any video */
    uint64_t           arm_t, arm_since; /* the last word to the preload; fpvos_armed() */
} join_ctl;

/* Four times a second in a session with a link, as often as the air unit reports: the preload starts and ends DJI's recorder by it */
static void join_armed(join_ctx *c, join_ctl *k, uint64_t now) {
    if (now - k->arm_t < 250000u) return;
    k->arm_t = now;
    pthread_mutex_lock(&c->rx_mu);
    const int low_power = fpvos_rx_osd(c->rx)->air.low_power, low_setting = fpvos_rx_osd(c->rx)->air.low_setting;
    pthread_mutex_unlock(&c->rx_mu);
    (void)fpvos_osd_link_armed(&c->osd, fpvos_armed(&k->arm_since, low_power, low_setting, now));
}

#define MODE_EVERY_US 4000000u        /* the camera starts anew */
#define MODE_ASKS     3u              /* then it does not have it */
#define MODE_FRESH_US 1000000u        /* the last picture is no older, else it says nothing about now */

/* --video: ask for that size as long as pictures of another come, in a session also for its rate if the setting was chosen. A session that does not
 * get the size ends, to start again without: nothing would be shown. */
static void join_mode(join_ctx *c, join_ctl *k, uint64_t now) {
    if (c->mode_anew) c->mode_anew = 0, k->mode_asks = 0u;
    pthread_mutex_lock(&c->au_mu);
    const ar8030_picture_mode is = c->mode_seen;
    pthread_mutex_unlock(&c->au_mu);
    if (c->session && (!c->unit_ok || c->mode_other)) return; /* this mode is another unit's */
    if (!is.width || (int64_t)(now - __atomic_load_n(&c->last_video_us, __ATOMIC_RELAXED)) > (int64_t)MODE_FRESH_US) return;
    if (memcmp(&is, &k->mode_told, sizeof is) != 0) printf("join: video: %ux%u at %u\n", is.width, is.height, is.fps);
    k->mode_told = is;
    const int size = is.width == c->mode.width && is.height == c->mode.height;
    const int rate = is.fps == c->mode.fps || is.fps == fpvos_video_fps(&c->mode);
    if ((size && (rate || !c->mode_rate || c->armed)) || c->turn || c->place.step == 2 || c->mode_step > 1 || (k->mode_asks && now - k->mode_t < MODE_EVERY_US)) return;
    if (k->mode_asks >= MODE_ASKS) {
        if (!c->session || size) return;
        printf("join: video: the air unit does not send %ux%u\n", c->mode.width, c->mode.height);
        c->no_mode = 1;
        join_video_again(c, "no such resolution", FPVOS_END_NO_MODE);
        return;
    }
    k->mode_t = now;
    k->mode_asks++;
    pthread_mutex_lock(&c->s_mu);
    fpvos_link_ask_mode(&c->link, c->mode.width, c->mode.height, c->mode.fps);
    pthread_mutex_unlock(&c->s_mu);
    printf("join: video: asking for %ux%u at %u (%u)\n", c->mode.width, c->mode.height, c->mode.fps, k->mode_asks);
}

/* The air unit's encoder can be gone for good, with the link as it was (2026-12-25, at 94 C, and probably often before): starting the video
 * only ends its pause. For a size of picture, also for the one it has, it starts camera and encoder anew. */
#define JOIN_CAMERA_ASKS  3u
#define JOIN_CAMERA_EVERY 8u
static void join_camera(join_ctx *c, join_ctl *k) {
    if (++k->video_asks % JOIN_CAMERA_EVERY != JOIN_CAMERA_ASKS) return;
    pthread_mutex_lock(&c->rx_mu);
    const int gone = fpvos_rx_osd(c->rx)->air.encoder == 0 && !fpvos_rx_osd(c->rx)->air.paused;
    pthread_mutex_unlock(&c->rx_mu);
    pthread_mutex_lock(&c->au_mu);
    const ar8030_picture_mode is = fpvos_video_ask(c->mode_seen);
    pthread_mutex_unlock(&c->au_mu);
    if (c->session && (!c->unit_ok || c->mode_other)) return;
    /* The one that was asked for, also if no picture ever came; the one it has if only its rate is another, which is let be */
    const ar8030_picture_mode m = !c->mode.width || (!c->mode_rate && is.width == c->mode.width && is.height == c->mode.height) ? is : c->mode;
    if (!gone || !m.width || c->mode_step > 1) return;
    pthread_mutex_lock(&c->s_mu);
    fpvos_link_ask_mode(&c->link, m.width, m.height, m.fps);
    pthread_mutex_unlock(&c->s_mu);
    printf("join: its encoder does not run: having it start the camera anew, %ux%u at %u\n", m.width, m.height, m.fps);
}

/* The air unit's last report, for the log: temperature, power set, power measured, low power; its encoder, reads of that without a
 * picture, packets not sent (both only count up, 8 and 4 bits); how many reports so far (about 4 a second) */
static void join_air_text(const ar8030_air_report *a, char *out, size_t cap) {
    char temp[16] = "?";
    if (a->count && a->temp_c != AR8030_NO_TEMP) snprintf(temp, sizeof temp, "%dC", a->temp_c);
    snprintf(out, cap, "%s/%umW/%.1fdBm/%s/%s/e%u/s%u/n%llu", temp, a->power, (double)a->dbm, a->low_power < 0 ? "?" : a->low_power ? "low" : "full",
             a->encoder < 0 ? "?" : a->paused ? "paused" : a->encoder ? "video" : "stopped", a->no_picture, a->not_sent, (unsigned long long)a->count);
}

static void join_status(join_ctx *c, const char *tone, const char *detail, const char *shortv, int level) {
    char name[48];
    snprintf(name, sizeof name, "%u MHz", open8030_channel_freq_khz(c->channel) / 1000u);
    if (c->session) fpvos_session_status(tone, name, detail, shortv, level);
}

static int join_mhz_on_air(const join_ctx *c, uint64_t now) {
    const uint64_t came = __atomic_load_n(&c->burst_us, __ATOMIC_RELAXED);
    const int wide = came && now < came + WIDTH_GONE_US;
    const int mhz = wide ? (int)(__atomic_load_n(&c->burst_head[6], __ATOMIC_RELAXED) & 0xffu) : 5;
    return mhz == 10 || mhz == 20 || mhz == 40 ? mhz : 5;
}

static void join_ui_act(join_ctx *c) {
    if (!c->ui) return;
    if (c->ui_pending.type == FPVOS_UI_ACT_SEND) {
        pthread_mutex_lock(&c->s_mu);
        if (!c->link.set_left) {
            fpvos_link_ask_set(&c->link, c->ui_pending.cmd, c->ui_pending.data, c->ui_pending.len);
            c->ui_pending.type = FPVOS_UI_ACT_NONE;
        }
        pthread_mutex_unlock(&c->s_mu);
        if (c->ui_pending.type != FPVOS_UI_ACT_NONE) return;
    }
    fpvos_ui_action act;
    while (fpvos_ui_poll_action(c->ui, &act)) {
        switch (act.type) {
        case FPVOS_UI_ACT_STOP:
            c->end = FPVOS_END_STOPPED;
            g_stop = 1;
            c->halt = 1;
            return;
        case FPVOS_UI_ACT_BIND:
            if (c->session && c->live_tx) {
                const uint64_t now = join_now_us();
                pthread_mutex_lock(&c->s_mu);
                const int running = c->bind.state == FPVOS_BIND_RUNNING;
                if (running) fpvos_bind_cancel(&c->bind);
                else fpvos_bind_open(&c->bind, now);
                pthread_mutex_unlock(&c->s_mu);
                join_bind_push(c, now);
                join_relink(c, running ? RELINK_BACK : RELINK_BIND);
            }
            return;
        case FPVOS_UI_ACT_RESTART:
            if (c->session && !c->armed) {
                if (act.channel >= 60 && act.channel <= 100) __atomic_store_n(&c->picture, act.channel, __ATOMIC_RELAXED);
                join_video_again(c, "picture size", FPVOS_END_SETTING);
            }
            return;
        case FPVOS_UI_ACT_MOVE:
            if (c->session && fpvos_ch_row(act.channel) >= 0) {
                (void)fpvos_ch_save(c->data, act.channel);
                c->ch_mode = FPVOS_CH_FIXED;
                c->place.begun = 0;
                join_bind_push(c, join_now_us());
                printf("join: menu: channel set to CH %d (%d MHz)\n", fpvos_ch_number(act.channel), fpvos_ch_mhz(act.channel));
            }
            break;
        case FPVOS_UI_ACT_CH_MODE:
            if (c->session) {
                const int save = act.channel == FPVOS_CH_AUTO ? FPVOS_CH_AUTO
                               : act.channel == FPVOS_CH_HOP  ? FPVOS_CH_HOP
                               : (fpvos_ch_row(c->channel) >= 0 ? (int)c->channel : TG_FPVOS_OPEN8030_DEFAULT_CHANNEL);
                (void)fpvos_ch_save(c->data, save);
                c->ch_mode = act.channel;
                c->place.begun = 0;
                join_bind_push(c, join_now_us());
                printf("join: menu: channel mode set to %s\n",
                       act.channel == FPVOS_CH_AUTO ? "AUTO" : act.channel == FPVOS_CH_HOP ? "AUTO HOP" : "FIXED");
                if (act.channel == FPVOS_CH_AUTO && !c->levels.known && !c->armed) join_relink(c, RELINK_MODE);
            }
            break;
        case FPVOS_UI_ACT_SEND:
            pthread_mutex_lock(&c->s_mu);
            if (c->link.set_left) {
                c->ui_pending = act;
                pthread_mutex_unlock(&c->s_mu);
                return;
            }
            fpvos_link_ask_set(&c->link, act.cmd, act.data, act.len);
            pthread_mutex_unlock(&c->s_mu);
            break;
        default:
            break;
        }
    }
}

static void join_ui_push(join_ctx *c, join_ctl *k, int linked, int tick_1hz, uint64_t now) {
    if (!c->ui) return;
    join_latency_take(c);
    fpvos_ui_state ust;
    memset(&ust, 0, sizeof ust);
    ust.linked = linked;
    ust.channel = c->channel;
    ust.width_mhz = c->width ? join_mhz_on_air(c, now) : 5;
    ust.kbps = k->hud_kbps;
    ust.quality = k->hud_quality;
    ust.fps = k->hud_fps;
    ust.mcs = c->rate.received >= 0 ? k_fpvos_rate[c->rate.received].mcs : -99;
    ust.link_kbps = ust.mcs > -99 ? fpvos_rate_kbps(ust.mcs, ust.width_mhz) : 0;
    ust.ap_peer = c->ap_peer;
    ust.last_video_us = __atomic_load_n(&c->last_video_us, __ATOMIC_RELAXED);
    ust.width_default = fpvos_setting_width();
    ust.channel_mode = c->ch_mode;
    ust.strips_failed = c->strips_blocked ? c->strips : 0;
    pthread_mutex_lock(&c->s_mu);
    ust.bind_state = c->bind.state;
    ust.bind_s = fpvos_bind_left(&c->bind, now);
    pthread_mutex_unlock(&c->s_mu);
    pthread_mutex_lock(&c->au_mu);
    ust.latency_ms = c->lat.last.n ? (float)fpvos_lat_ms(&c->lat.last, FPVOS_LAT_SUM, 50u) : -1.0f;
    ust.mode_seen = c->mode_seen;
    pthread_mutex_unlock(&c->au_mu);
    pthread_mutex_lock(&c->rx_mu);
    const ar8030_osd_parser *o = fpvos_rx_osd(c->rx);
    ust.air = o->air;
    ust.osd_screens = o->screen.count;
    ust.osd_bad_screens = o->bad_screens;
    ust.osd_bad_other = o->bad_other;
    ust.fc = fpvos_rx_take_fc(c->rx);
    pthread_mutex_unlock(&c->rx_mu);
    fpvos_ui_update(c->ui, &ust, tick_1hz);
}

/* Control thread (runs while the USB thread is inside stream_duplex): keep the L1C anchor
 * on the RX rhythm, repeat the handshake if it did not take, and print a 1 s status line. */
static void *join_ctl_worker(void *arg) {
    join_ctl *k = (join_ctl *)arg;
    k->ramp_ms = getenv("FPVOS_GAIN_RAMP") ? (uint32_t)strtoul(getenv("FPVOS_GAIN_RAMP"), NULL, 0) : 0u;
    k->ramp_t0 = join_now_us();
    const char *fade = getenv("FPVOS_FADE");
    const uint64_t fade_us = fade ? strtoull(fade, NULL, 0) * 1000u : 0u, fade_t0 = join_now_us();
    const uint64_t fade_from = fade && strchr(fade, ':') ? strtoull(strchr(fade, ':') + 1, NULL, 0) * 1000000u : 3000000u;
    const char *gap = getenv("FPVOS_GAP"), *gap_ms = gap ? strchr(gap, ':') : NULL, *gap_s = gap_ms ? strchr(gap_ms + 1, ':') : NULL;
    const uint64_t gap_us = gap_ms ? strtoull(gap_ms + 1, NULL, 0) * 1000u : 0u, gap_from = gap_s ? strtoull(gap_s + 1, NULL, 0) * 1000000u : 9000000u;
    const uint32_t gap_n = gap && !strncmp(gap, "blind", 5u) ? (uint32_t)strtoul(gap + 5, NULL, 10) & 0xffu : 0u;
    /* bench: fpvos_again.h off, fpvos_sway off, fpvos_bend.h off */
    const char *hurt = getenv("FPVOS_HURT"); /* 0, 1: that half of every 61st burst counts as unreadable, 2: both */
    const uint32_t without = (getenv("FPVOS_NO_AGAIN") ? FPVOS_RXGAIN_NO_AGAIN : 0u) | (getenv("FPVOS_NO_SWAY") ? FPVOS_RXGAIN_NO_SWAY : 0u) |
                             (getenv("FPVOS_NO_BEND") ? FPVOS_RXGAIN_NO_BEND : 0u) |
                             (getenv("FPVOS_NO_CP_MRC") ? FPVOS_RXGAIN_NO_CP_MRC : 0u) |
                             (getenv("FPVOS_NO_IRC") ? FPVOS_RXGAIN_NO_IRC : 0u) |
                             (!hurt ? 0u : hurt[0] == '0' ? FPVOS_RXGAIN_HURT0 : hurt[0] == '1' ? FPVOS_RXGAIN_HURT1 : FPVOS_RXGAIN_HURT0 | FPVOS_RXGAIN_HURT1);
    int faded = 0, gapped = 0;
    join_ctx *c = k->c;
    if (without) {
        pthread_mutex_lock(&c->a_mu);
        c->gain_bench = without;
        c->gain_req = 1;
        pthread_mutex_unlock(&c->a_mu);
    }
    uint64_t t_status = join_now_us(), t_anchor = t_status;
    k->last_osd = k->video_t0 = t_status;
    k->falls = __atomic_load_n(&c->falls, __ATOMIC_RELAXED);
    {
        fpvos_rx_stats st; /* this thread starts anew every epoch, the counters go on */
        pthread_mutex_lock(&c->rx_mu);
        fpvos_rx_get_stats(c->rx, &st);
        pthread_mutex_unlock(&c->rx_mu);
        k->osd_bytes = st.video_bytes;
        for (int i = 0; i < FPVOS_RATE_STATS; i++) { k->osd_blocks += st.coded_blocks[i]; k->osd_bad += st.coded_bad[i]; }
    }
    while (!k->stop && !g_stop && !c->halt) {
        usleep(50000);
        uint64_t now = join_now_us();
        if (c->session) join_bind_tick(c);
        if (c->ring_path && c->ring_on) {
            char stop[512];
            snprintf(stop, sizeof stop, "%s.stop", c->ring_path);
            if (access(stop, F_OK) == 0) join_ring_flush(c, "stop file");
        }
        if (c->secs && now - k->t0 >= (uint64_t)c->secs * 1000000u) {
            g_stop = 1; /* --seconds elapsed: end the duplex stream now, not at the epoch boundary */
            break;
        }
        join_peek_write(c);
        s2_sched_tlm t = c->tlm;
        /* (a wider signal begins at another time and cannot be read: the replies keep to what was, until the link is lost and
         * the signal back at 5 MHz) */
        pthread_mutex_lock(&c->s_mu);
        const int blind = c->probe_width && !c->link.login && (c->probe == PROBE_UP || c->probe == PROBE_BACK);
        pthread_mutex_unlock(&c->s_mu);
        const double late = blind && now - c->probe_t0 >= PROBE_WIDTH_US &&
                            (c->probe == PROBE_UP || now - c->probe_back < PROBE_WIDTH_US) ? PROBE_LATE_US : 0.0;
        const int moved = late != c->probe_late;
        if (moved) printf("join: probe: replies %.0f us later from now on\n", late);
        if (moved && c->probe_width >= 20) {
            pthread_mutex_lock(&c->a_mu);
            c->wide_req = late == 0.0 ? 1 : c->probe_width == 40 ? 3 : 2;
            pthread_mutex_unlock(&c->a_mu);
        }
        /* When the replies are due: from our rhythm until the modem follows the bursts, then it times them itself (ap_fpvos.c) */
        const int ours = !(c->track & S2_FIQ_TRACK_REPLIES);
        if (c->tlm_valid && t.enabled && (moved || (ours && !blind && now - t_anchor >= 1000000u))) {
            t_anchor = now;
            c->ul_us += late - c->probe_late;
            c->probe_late = late;
            uint32_t tx = 0u, fr = 0u;
            pthread_mutex_lock(&c->rx_mu);
            const ar8030_rhythm_tracker *rt = fpvos_rx_rhythm(c->rx);
            double cyc = rt ? rt->cycle_ticks : 0.0;
            int64_t near64 = 0;
            int ok = join_predict(c, t.next_tx, 0, &tx, &fr) == 0;
            /* only from a fresh rhythm: then any error is real, however large, and is corrected */
            ok = ok && rt && fpvos_rx_unwrap_now(c->rx, t.next_tx, &near64) == 0 &&
                 (moved || near64 - rt->last_tick64 < (int64_t)(200000.0 * JOIN_TICKS_PER_US));
            pthread_mutex_unlock(&c->rx_mu);
            int64_t d = ((int64_t)tx - (int64_t)t.next_tx + JOIN_WRAP) % JOIN_WRAP;
            if (d >= JOIN_WRAP / 2) d -= JOIN_WRAP;
            double dd = (double)d + ((double)fr - (double)t.next_frac) / 256.0;
            if (ok && cyc > 0.0) c->ul_meas_us = c->ul_us - dd / JOIN_TICKS_PER_US;
            /* Once the bridge follows the bursts it needs one more to know when the replies are due, and times them itself */
            const int hand_over = ours && c->track >= 40u;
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
        const int unpaired = c->pairing && !c->link.links;
        pthread_mutex_unlock(&c->s_mu);
        if (c->session && !login && !unpaired) join_armed(c, k, now);
        join_ui_act(c);
        if (c->ui && now - k->hud_us >= 250000u) {
            k->hud_us = now;
            join_ui_push(c, k, !login && !unpaired, 0, now);
        }

        if (c->rate.on) {
            fpvos_rx_stats rs;
            pthread_mutex_lock(&c->rx_mu);
            fpvos_rx_get_stats(c->rx, &rs);
            pthread_mutex_unlock(&c->rx_mu);
            /* The modem chooses the rate, here is what it says of it */
            const int was = c->rate.target;
            const uint32_t report = __atomic_load_n(&c->rate_report, __ATOMIC_RELAXED);
            const uint8_t falls = __atomic_load_n(&c->falls, __ATOMIC_RELAXED);
            c->rate.target = (int)(report & 0xfu) - 1;
            c->rate.received = report >> 24 & 1u ? (int)(report >> 4 & 0xfu) - 1 : c->probe_rate.received; /* (its policy is off for a probe) */
            if ((uint16_t)((report >> 8) - k->requests) < 0x8000u) c->rate.requests += (uint16_t)((report >> 8) - k->requests); /* (else it began anew) */
            k->requests = (uint16_t)(report >> 8);
            if (falls != k->falls) {
                if (was > 0) {
                    printf("join: rate: the modem has left MCS %d\n", k_fpvos_rate[was].mcs);
                    k->fell_from = was;
                    k->fell_at = now;
                }
                k->falls = falls;
            }
            if (c->width) join_width(c, now, &rs, !login);
            const int probes = c->probe && !login && join_probe(c, now, &rs);
            pthread_mutex_lock(&c->s_mu);
            /* the setting only lowers, and only what is chosen automatically */
            const int limit = c->rate.automatic && c->max_mcs >= 0 ? fpvos_rate_index(c->max_mcs) : -1;
            c->policy_want = (int)(FPVOS_POLICY(!probes, c->rate.automatic, limit >= 0 && limit < c->rate.max ? limit : c->rate.max, 0) |
                                   FPVOS_POLICY_PROFILE(c->profile));
            pthread_mutex_unlock(&c->s_mu);
            if (k->fell_from && c->rate.received != k->fell_from) {
                printf("join: rate: receiving MCS %d %u ms later\n", c->rate.received >= 0 ? k_fpvos_rate[c->rate.received].mcs : -99,
                       (unsigned)((now - k->fell_at) / 1000u));
                k->fell_from = 0;
            }
            if (c->rate.target != was && c->rate.target >= 0)
                printf("join: rate: MCS %d wanted, receiving MCS %d\n", k_fpvos_rate[c->rate.target].mcs,
                       c->rate.received >= 0 ? k_fpvos_rate[c->rate.received].mcs : -99);
        }

        join_gap_report(c);
        join_fall_report(c);
        /* FPVOS_GAP=blind|mute|shift:MS[:S] (bench): from S on every 4 s for that long; blindN: every second, N bursts each time. What
         * it does is in fpvos_rx_gain.h */
        const int gap_now = gap_us && now - fade_t0 >= gap_from && (now - fade_t0 - gap_from) % (gap_n ? 1000000u : 4000000u) < gap_us;
        if (gap_now != gapped) {
            gapped = gap_now;
            pthread_mutex_lock(&c->a_mu);
            c->gain_bench = without | (gap_now ? gap[0] == 'b' ? FPVOS_RXGAIN_BLIND | gap_n : gap[0] == 'm' ? FPVOS_RXGAIN_MUTE : FPVOS_RXGAIN_SHIFT : 0u);
            c->gain_req = 1;
            pthread_mutex_unlock(&c->a_mu);
            printf("join: bench: %s %s, %u replies so far\n", gap, gap_now ? "begins" : "ends", t.fires);
        }
        /* FPVOS_FADE=MS[:S] (bench): from S on every 3 s nothing is received for that long, the gain being as low as it goes */
        const int fade_now = fade_us && now - fade_t0 >= fade_from && (now - fade_t0) % 3000000u < fade_us;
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
        join_key(c, now);
        /* The modem asks by itself for what it sees: a gap that is over, a narrower link (fpvos_reply_loop.h) */
        const uint32_t keys = __atomic_load_n(&c->keys_report, __ATOMIC_RELAXED);
        if ((keys ^ c->keys_was) & 0xffu) {
            const uint32_t n = (keys - c->keys_was) & 0xffu;
            k->last_ask = now;
            pthread_mutex_lock(&c->s_mu);
            c->key_runs += n;
            if (c->key.broken) c->key.asked = now, c->key.asks++; /* (not once more for the same from here) */
            pthread_mutex_unlock(&c->s_mu);
            printf("join: some was lost: the modem has asked for a keyframe (%u); blocks mended %u, given up %u, damaged copies let be %u\n",
                   c->key_runs, keys >> 8 & 0xffu, keys >> 16 & 0xffu, keys >> 24);
        }
        c->keys_was = keys;
        if (c->mode.width && !login) join_mode(c, k, now);
        if (login) k->video_t0 = now;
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
            if (vb >= JOIN_KEY_MIN_BYTES) k->video_t0 = now, k->video_asks = 0u;
            if (now - k->video_t0 >= JOIN_VIDEO_EVERY_US) { /* all replies with the command can get lost */
                k->video_t0 = now;
                pthread_mutex_lock(&c->s_mu);
                fpvos_link_ask_video(&c->link);
                pthread_mutex_unlock(&c->s_mu);
                printf("join: linked but no video: asking for it again\n");
                join_camera(c, k);
            }
            /* a picture may have come since `now` was read */
            if ((spoilt && now - k->last_ask >= JOIN_KEY_EVERY_US / 2u) || (vb >= JOIN_KEY_MIN_BYTES &&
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
            char notes[1200];
            const size_t noted = fpvos_rx_order_notes(c->rx, &k->notes, notes, sizeof notes);
            pthread_mutex_unlock(&c->rx_mu);
            if (noted) printf("join: blocks (number/half):%s\n", notes);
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
                if (c->session) join_relink(c, unpaired ? RELINK_BIND : RELINK_LOST);
                else c->end = unpaired ? FPVOS_END_NO_AIR_UNIT : FPVOS_END_LOST, g_stop = 1;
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
            k->hud_kbps = kbps;
            k->hud_quality = quality;
            uint32_t shown_now = 0u;
            if (c->vout) fpvos_video_stats(c->vout, NULL, &shown_now, NULL, NULL);
            k->hud_fps = secs > 0.1 ? (int)((double)(shown_now - k->hud_pictures) / secs + 0.5) : 0;
            k->hud_pictures = shown_now;
            if (c->ui) join_ui_push(c, k, !login && !unpaired, 1, now);
            /* a session shows DJI's UI all the time, without its O4 parts (preload/stock_osd.c): its menus work */
            const int osd = fpvos_osd_link_tick(&c->osd, kbps, quality);
            if (!fpvos_ui_active(c->ui)) fpvos_video_show_ui(c->vout, osd || c->session);
            if (c->session) {
                const int level = (quality + 24) / 25;
                if (level != c->level && now - c->level_us >= JOIN_LEVEL_US) {
                    c->level = level;
                    c->level_us = now;
                }
                if (aus != c->aus_seen) c->aus_seen = aus, c->aus_us = now;
                char what[80];
                const int stopped = aus && now - c->aus_us >= JOIN_NO_VIDEO_US;
                int n = snprintf(what, sizeof what, "%s", stopped ? "No video from air unit" : c->pairing ? "Paired, video" : "Video");
                if (st.air.count && st.air.temp_c != AR8030_NO_TEMP) snprintf(what + n, sizeof what - (size_t)n, ", %d \xc2\xb0""C", st.air.temp_c);
                if (aus) join_status(c, stopped ? "amber" : "green", what, stopped ? "No video" : "Video", c->level);
                else if (unpaired) join_status(c, "amber", JOIN_PRESS, "Pairing", -1);
                else join_status(c, "amber", "Linking", "Linking", -1);
                fpvos_session_log_cap();
                c->ch_mode = fpvos_ch_mode(fpvos_ch_load(c->data));
                const int linked = !login && !unpaired;
                if (c->vout && !__atomic_load_n(&c->again, __ATOMIC_ACQUIRE)) {
                    if (fpvos_video_decoder_gone(c->vout)) join_video_fault(c, "the video decoder's program ended");
                    else if (__atomic_load_n(&c->decoder_dead, __ATOMIC_RELAXED)) join_video_fault(c, "the video decoder did not start");
                }
                if (c->then_ch >= 0 && linked && ++c->then_wait >= 3 && !c->armed) {
                    if (c->ch_mode == FPVOS_CH_FIXED && fpvos_ch_row(c->then_ch) >= 0) (void)fpvos_ch_save(c->data, c->then_ch);
                    c->then_ch = -1;
                }
                join_width_setting(c);
                join_rate_setting(c);
                const int ours = join_unit(c, linked);
                join_air(c, ours, now);
                if (ours || !linked) {
                    join_video_setting(c, linked);
                    join_place(c, linked);
                }
                if (c->vout) join_strips(c, linked, now); /* before the settings, which take a second each: the decoders wait for it */
                join_air_set(c, ours);
                if (c->vout) join_lead(c, linked);
            } else if (getenv("FPVOS_AIR")) { /* bench: the settings' width and power also without a session */
                join_width_setting(c);
                join_air(c, 1, now);
                join_place(c, !login && !unpaired);
            }
            if (!c->session && c->vout) join_strips(c, !login && !unpaired, now);
            join_power(c, &st);
            uint32_t shown = 0u, verr = 0u;
            if (c->vout) fpvos_video_stats(c->vout, NULL, &shown, NULL, &verr);
            char gstr[40], sstr[40], astr[96];
            join_air_text(&st.air, astr, sizeof astr);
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
                   "ul=%.1f au=%u bcn=%u peer=%08x mac=%u %s T=%.2fus rms=%.2fus ovf=%u logins=%u bursts=%llu/%llu miss=%llu vbytes=%llu shown=%u vdrop=%u verr=%u peak=%.0f gain=%s sum=%s bad=%llu/%llu,%llu/%llu,%llu/%llu,%llu/%llu,%llu/%llu passes=%.1f base=%llu/%llu,%llu/%llu gaps=%llu late=%llu again=%llu mended=%llu bins=%llu words=%llu/%llu track=%u%s link=%dkbps/%d%% ask=%u falls=%u air=%s ch=%d/%u\n",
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
                   (unsigned long long)st.mac_missing, (unsigned long long)st.mac_late, (unsigned long long)st.mac_resent, (unsigned long long)st.mac_mended,
                   (unsigned long long)st.slots_bins, (unsigned long long)st.slots_words, (unsigned long long)st.slots_ok,
                   c->track & ~S2_FIQ_TRACK_REPLIES, c->track & S2_FIQ_TRACK_REPLIES ? "+replies" : "",
                   kbps, quality, c->rate.requests, k->falls, astr, fpvos_ch_mhz(c->channel), __atomic_load_n(&c->hops, __ATOMIC_RELAXED));
            join_latency_status(c);
            if (st.slots_wide) {
                uint32_t h[16];
                memcpy(h, c->burst_head, sizeof h);
                const uint32_t now0 = c->correct[0], now1 = c->correct[1];
                const uint32_t jobs = ((now1 >> 20) - (k->correct[1] >> 20)) & 0xfffu; /* (in this second) */
                printf("join: wide: %u MHz %u dB over the noise slots=%llu halves=%llu taken=%u missed=%u finds=%u again=%u late=%+.2f carrier=%+.1f Hz place=%u lag=%u power=%u/%u over=%x state=%u longest=%u us, correction jobs %u of %.0f us and %.2f passes\n", h[6] & 0xffu, h[15] >> 24,
                       (unsigned long long)st.slots_wide, (unsigned long long)st.halves_wide, h[5], h[9] & 0xffffu, h[9] >> 16 & 0xffu, h[9] >> 24, (int32_t)h[10] / 16.0,
                       (int32_t)h[8] / 4294967296.0 * 11.2e6 * ((h[6] & 0xffu) == 40u ? 4.0 : (h[6] & 0xffu) == 20u ? 2.0 : 1.0) + 480062.5,
                       h[11] & 0xfffffu, h[11] >> 20, h[12], h[13], h[14] & 0xffffffu, h[14] >> 24 & 15u, (unsigned)((h[15] & 0xffffffu) / 123u),
                       jobs, jobs ? (now0 - k->correct[0]) / 122.88 / jobs : 0.0, jobs ? (double)(((now1 & 0xfffffu) - (k->correct[1] & 0xfffffu)) & 0xfffffu) / jobs : 0.0);
                const uint32_t bend = c->burst_bend; /* fpvos_bend.h */
                if ((h[6] & 0xffu) >= 20u) printf("join: wide: peaks squashed by %.2f%s, phase within a symbol %s\n", (int16_t)bend / 4096.0, bend >> 16 & 1u ? " (corrected)" : "",
                                                  bend >> 24 ? "corrected" : "left as it is");
                const uint32_t hu = c->hurt[0], took = c->hurt[1];
                if (hu) printf("join: bench: made unreadable and come again: first halves %u, %u (%.1f blocks later), second halves %u, %u (%.1f)\n", hu & 0xffu, hu >> 8 & 0xffu,
                               hu >> 8 & 0xffu ? (double)(took & 0xffffu) / (hu >> 8 & 0xffu) : 0.0, hu >> 16 & 0xffu, hu >> 24, hu >> 24 ? (double)(took >> 16) / (hu >> 24) : 0.0);
                k->correct[0] = now0;
                k->correct[1] = now1;
            }
            k->peak_n = st.bursts_locked;
            k->peak_sum = st.peak_sum;
            k->halves_n = st.halves;
            k->passes_sum = st.passes;
            if (!k->clip_told && st.bursts_locked > 100u && st.bursts_clipped * 2u > st.bursts_locked) {
                k->clip_told = 1;
                const uint32_t d0 = c->gain_tlm[0] >> 24 & 0x7fu, d1 = c->gain_tlm[1] >> 24 & 0x7fu;
                const int at_floor = (d0 >= FPVOS_GAIN_MAX_DOWN || d1 >= FPVOS_GAIN_MAX_DOWN);
                const char *hint = c->gain_ant >= 2u ? "try --ant=1"
                                 : at_floor ? "RFIC at max attenuation: increase antenna separation"
                                 : "the gain control should have prevented it";
                printf("join: warning: the receiver is overdriven (%llu of %llu bursts clipped, gain=-%u/-%u dB): %s\n",
                       (unsigned long long)st.bursts_clipped, (unsigned long long)st.bursts_locked,
                       2u * d0, 2u * d1, hint);
            }
            fflush(stdout);
        }
    }
    if (g_stop) c->halt = 1;
    return NULL;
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
    for (int i = 0; !found && !g_stop && !c->halt && i < tries; i++) {
        uint32_t got = 0u;
        *err = s2_bridge_stream_duplex(sel | S2_STREAM_F_DDC, JOIN_SEEK_FRAMES, join_lock_cb, c, join_order_cb, c, &c->halt, &got, 3000);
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

/* The other channels, one after the other. 1: it was on one of them, and the link goes on there; 0: on none, and it is the first one's turn again. */
static int join_elsewhere(join_ctx *c, uint32_t sel, int *err, uint32_t *slots) {
    const int was = c->channel, first = TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
    for (int i = -1; i < FPVOS_NCH && !g_stop && !c->halt; i++) { /* the first one before the others */
        const int ch = i < 0 ? first : FPVOS_CH[i].index;
        if (ch == was || (i >= 0 && ch == first)) continue;
        if (c->ui) fpvos_ui_set_searching(c->ui, ch);
        if (join_tune(c, ch) != 0) break;
        if (join_seek(c, sel, JOIN_SEEK_ELSEWHERE, err, slots) > 0) {
            if (c->ui) fpvos_ui_set_searching(c->ui, 0);
            return 1;
        }
        if (*err != 0) {
            if (c->ui) fpvos_ui_set_searching(c->ui, 0);
            return 0;
        }
    }
    if (c->ui) fpvos_ui_set_searching(c->ui, 0);
    if (join_tune(c, first) != 0) *err = -1;
    return 0;
}

/* Calibrated TX power solver + PA-OFF loopback cal + per-channel power solve.
 * full_init=1 after Sparrow2 radio load; full_init=0 after a channel-only re-tune. */
static int join_setup_live_tx(uint8_t ch, uint32_t freq_mhz, const ar8030_s2_rfc_tx_fe_opts *fe,
                              uint32_t reg_blk, int reg_auto, const char *reg_cc,
                              double tx_pwr_dbm, double tx_cap_dbm, int do_tx_cal, int full_init) {
    s2_rx_stats rst;
    memset(&rst, 0, sizeof rst);
    struct fpvos_l1c_tx_tlm tx_tlm;
    memset(&tx_tlm, 0, sizeof tx_tlm);
    int32_t cap_hdb = (int32_t)llround(tx_cap_dbm * 2.0);
    if (cap_hdb < FPVOS_TX_MIN_PWR_HDB) cap_hdb = FPVOS_TX_MIN_PWR_HDB;
    if (cap_hdb > TG_S2DSP_TX_PWR_MAX_CAP_HDB) cap_hdb = TG_S2DSP_TX_PWR_MAX_CAP_HDB;
    if (full_init) {
        if (!reg_auto && s2_bridge_tx_pwr_stage_region(reg_blk, 3000) != 0) {
            fprintf(stderr, "join: refusing --live-tx: failed to stage pwr.bin region=%u\n", reg_blk);
            return -1;
        }
        if (s2_bridge_tx_pwr_init(reg_blk, cap_hdb, &tx_tlm, 3000) != 0) {
            fprintf(stderr, "join: refusing --live-tx: stock calibration/thermal gate failed (valid=0x%x temp_flags=0x%x)\n",
                    tx_tlm.valid_mask, tx_tlm.temp_flags);
            return -1;
        }
        if (do_tx_cal) {
            fpvos_tx_cal_result cres;
            if (fpvos_tx_cal_run((uint8_t)TG_S2DSP_TXDFE_5G_LANE, 0, 1, &cres) != 0)
                fprintf(stderr, "join: warning: PA-OFF internal loopback TX IQMC/LO cal failed; using unity trims\n");
            if (s2_bridge_tune_5g(freq_mhz, 0x104u, &rst, 5000) != 0) {
                fprintf(stderr, "join: post-cal re-tune %u MHz failed\n", freq_mhz);
                return -1;
            }
        }
    }
    uint8_t tx_ant = (fe->fem_bank2_en && fe->fem_bank2_tx == 0x01u) ? 2u : 0u;
    int32_t req_hdb = (int32_t)llround(tx_pwr_dbm * 2.0);
    if (req_hdb < -20) req_hdb = -20;
    if (req_hdb > 62) req_hdb = 62;
    if (s2_bridge_tx_pwr_set(open8030_channel_freq_khz(ch), tx_ant, 2u, 0u, 0u,
                             (int8_t)req_hdb, 0u, 0, &tx_tlm, 2000) != 0 ||
        tx_tlm.reject_mask != 0u) {
        char rbuf[128];
        fpvos_tx_fmt_reject(tx_tlm.reject_mask, rbuf, sizeof rbuf);
        fprintf(stderr, "join: refusing --live-tx: stock TX power solver rejected (%s)\n", rbuf);
        return -1;
    }
    printf("join: TX power solved region=%u(%s) ant=%u req=%+.1fdBm cap=%+.1fdBm -> "
           "regcap=%+.1fdBm eff=%+.1fdBm idx=%u rfic=0x%02x dig=0x%02x PA=%d/%dC Die=%.1fC\n",
           reg_blk, reg_cc, tx_ant, 0.5 * req_hdb, 0.5 * cap_hdb,
           0.5 * (int8_t)(tx_tlm.solved_word1 & 0xffu),
           0.5 * (int8_t)((tx_tlm.solved_word1 >> 8) & 0xffu),
           tx_tlm.solved_word0 & 0xffu, (tx_tlm.solved_word0 >> 8) & 0xffu,
           (tx_tlm.solved_word0 >> 16) & 0xffu,
           (int8_t)(tx_tlm.temps_word & 0xffu), (int8_t)((tx_tlm.temps_word >> 8) & 0xffu),
           0.1 * (int16_t)((tx_tlm.temps_word >> 16) & 0xffffu));
    return 0;
}

static int join_receivers(join_ctx *c, const fpvos_rx_config *cfg, const fpvos_rx_config *probe, int own_dsp) {
    static uint32_t maps[FPVOS_MAPS_WORDS];
    c->rx = fpvos_rx_create(cfg);
    if (!c->rx) return -1;
    if (own_dsp) {
        fpvos_rx_maps(c->rx, maps);
        fpvos_rx_use_maps(c->rx, s2_bridge_dsp_maps(maps, FPVOS_MAPS_WORDS));
    }
    c->rx_bind = fpvos_rx_create(probe);
    return 0;
}

static void join_run_reset(join_ctx *c, const join_ctx *fresh) {
#define AS_NEW(f) memcpy(&c->f, &fresh->f, sizeof c->f)
    pthread_mutex_lock(&c->s_mu);
    AS_NEW(refused); AS_NEW(key); AS_NEW(rate); AS_NEW(probe_rate); AS_NEW(max_mcs); AS_NEW(profile);
    AS_NEW(tlm); AS_NEW(tlm_valid); AS_NEW(track); AS_NEW(next_seq); AS_NEW(slot_for); AS_NEW(air_id); AS_NEW(burst_for); AS_NEW(burst_row);
    AS_NEW(say_step); AS_NEW(say_at); AS_NEW(say_no); AS_NEW(say_done); AS_NEW(say_again); AS_NEW(say_kind); AS_NEW(say_count);
    AS_NEW(say_msg); AS_NEW(say_one); AS_NEW(say_us); AS_NEW(say_t0); AS_NEW(say_login); AS_NEW(say_rates); AS_NEW(say_pwrs);
    AS_NEW(policy_want); AS_NEW(say_policy); AS_NEW(rate_report); AS_NEW(say_asks); AS_NEW(widths_want); AS_NEW(say_widths);
    AS_NEW(air_most); AS_NEW(say_most); AS_NEW(air_fixed); AS_NEW(say_fixed); AS_NEW(air_said); AS_NEW(say_said);
    AS_NEW(pwr_report); AS_NEW(pwr_was); AS_NEW(pwr_halves); AS_NEW(pwr_passes);
    AS_NEW(width_report); AS_NEW(width_was); AS_NEW(width_since); AS_NEW(width_halves); AS_NEW(width_passes); AS_NEW(width_narrow); AS_NEW(width_seek);
    AS_NEW(keys_report); AS_NEW(keys_was); AS_NEW(say_key); AS_NEW(shifts); AS_NEW(falls); AS_NEW(packet); AS_NEW(last_pkt_us);
    AS_NEW(air); AS_NEW(burst_head); AS_NEW(burst_bend); AS_NEW(burst_us); AS_NEW(gap); AS_NEW(falls_kept); AS_NEW(falls_due);
    AS_NEW(heard_n); AS_NEW(heard_us); AS_NEW(on_air); AS_NEW(hops); AS_NEW(ap_peer); AS_NEW(place);
    AS_NEW(then_wait); AS_NEW(lead_sent); AS_NEW(lead_holds); AS_NEW(strips_asked_us); AS_NEW(ul_meas_us);
    pthread_mutex_unlock(&c->s_mu);
    pthread_mutex_lock(&c->a_mu);
    AS_NEW(anchor_req); AS_NEW(wide_req); AS_NEW(gain_req);
    c->order_tail = c->order_head;
    pthread_mutex_unlock(&c->a_mu);
#undef AS_NEW
    fpvos_ui_reset_link(c->ui, c->channel);
    pthread_mutex_lock(&c->au_mu);
    c->au_anew = 1;
    c->au_wait_key = 0u;
    memset(&c->mode_seen, 0, sizeof c->mode_seen);
    pthread_mutex_unlock(&c->au_mu);
}

static int join_video_anew(join_ctx *c) {
    if (!c->session) return 0;
    ar8030_picture_mode want;
    (void)fpvos_setting_video(&want);
    const int pic = c->ui ? fpvos_ui_picture_size(c->ui) : fpvos_setting_picture();
    return (c->picture && pic != c->picture) || fpvos_setting_strips() != c->strips ||
           memcmp(&want, &c->mode_set, sizeof want) != 0;
}

/* join: as the menu starts it, but at 5 MHz unless --width= says so, and without transmitting unless --live-tx does. The options
 * are in the usage text below.
 * Without --live-tx (DRYRUN) the scheduler splices a benign no-op RFC program and never enables
 * TXDFE or the RFIC TX chain; slots are still refilled so the whole timing/refill path runs. */
int cmd_join(int argc, char **argv) {
    const char *assets = NULL;
    const char *reg_str = "auto";
    int bind = 0, live = 0, ok = 1, do_tx_cal = 1;
    double tx_pwr_dbm = 0.5 * (double)TG_S2DSP_TX_PWR_DEFAULT_CAP_HDB;
    double tx_cap_dbm = 0.5 * (double)TG_S2DSP_TX_PWR_MAX_CAP_HDB;
    uint8_t ch = (uint8_t)TG_FPVOS_OPEN8030_DEFAULT_CHANNEL;
    uint8_t gain = AR8030_S2_TX_GAIN_SAFE_MAX;
    uint32_t ant = 1u, secs = 0u;
    int32_t lat = (int32_t)TG_S2DSP_L1C_LITE_RFC_LATENCY_TICKS;
    uint32_t slots[2] = { S2_TX_SLOT0, S2_TX_SLOT1 };
    ar8030_s2_rfc_tx_fe_opts fe;
    memset(&fe, 0, sizeof fe);
    /* The external 5.8 GHz amplifiers: antenna 0 transmits, then all receive (contract) */
    fpvos_join_tx_defaults(&fe, &gain, TG_S2DSP_BOARD_N3);
    join_ctx *c = calloc(1, sizeof *c);
    if (!c) return 1;
    c->carrier_hz = JOIN_CARRIER_HZ;
    c->say_policy = c->say_key = c->say_widths = c->widths_want = c->say_most = -1;
    (void)fpvos_rate_parse(&c->probe_rate, "6");
    c->tx_rms = 500.0f;
    c->ul_us = 3285.0; /* on air some 20 us later: the latency was calibrated on leakage (docs/status.md) */
    (void)fpvos_rate_parse(&c->rate, "auto"); /* --mcs= is for the bench */
    join_fill_args(argc, argv, &ok, &assets, &bind, &ch, &gain, &live, &ant, &c->carrier_hz, &lat, &c->ul_us, slots, &secs, &fe, &c->rate);
    if (ant == 0xffu) ant = 1u;
    if (ant >= 2u) {
        fprintf(stderr, "join: --ant=2 and 3 alone are not received; --quad uses all four\n");
        ok = 0;
    }
    /* Receive from the radio's IQ dump ring. */
    uint32_t stream_f = ant < 4u ? S2_STREAM_F_RING : 0u;
#if TG_S2DSP_BOARD_N3
    if (fe.fem_bank2_en) {
        fprintf(stderr, "join: the amplifier options for GPIO bank 2 are for the Goggles 3\n");
        ok = 0;
    }
#endif
    if (!fpvos_tx_gain_allowed(gain, TG_S2DSP_BOARD_N3)) {
        fprintf(stderr, "join: --tx-gain above 0x%02x is not allowed on these goggles (contract.json: tx_safe_gain_max)\n",
                (unsigned)TG_S2DSP_TX_SAFE_GAIN_MAX);
        ok = 0;
    }
    if (live && !TG_S2DSP_TX_LIVE) {
        fprintf(stderr, "join: transmitting is not enabled on these goggles (contract.json: tx_live)\n");
        ok = 0;
    }
    int comb_ants = 2;
    c->seek = !bind; /* what is known is the air unit from before */
    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--free-run")) c->free_run = 1;
        else if (!strcmp(argv[i], "--no-seek")) c->seek = 0;
        else if (!strncmp(argv[i], "--width=", 8)) {
            const int automatic = !strncmp(argv[i] + 8, "auto:", 5), most = fpvos_width_parse(argv[i] + (automatic ? 13 : 8));
            fpvos_width_init(&c->widths, most, !automatic);
            c->width = most == 5 && automatic ? 20 : most; /* the setting can change */
            if (!most) ok = 0;
        }
        else if (!strncmp(argv[i], "--video=", 8)) {
            ar8030_picture_mode *m = &c->mode;
            if (sscanf(argv[i] + 8, "%ux%u@%u", &m->width, &m->height, &m->fps) != 3 || m->width < 320u || m->width > 1920u || m->width % 2u ||
                m->height < 240u || m->height > 1080u || m->height % 2u || m->fps < 1u || m->fps > 255u) ok = 0;
        }
        else if (!strcmp(argv[i], "--free-panel")) c->free_panel = 1;
        else if (!strcmp(argv[i], "--no-both")) comb_ants = 1;
        else if (!strcmp(argv[i], "--quad")) comb_ants = 4;
        else if (!strncmp(argv[i], "--region=", 9)) reg_str = argv[i] + 9;
        else if (!strncmp(argv[i], "--tx-power=", 11)) tx_pwr_dbm = atof(argv[i] + 11);
        else if (!strncmp(argv[i], "--tx-cap=", 9)) tx_cap_dbm = atof(argv[i] + 9);
        else if (!strncmp(argv[i], "--tx-rms=", 9)) {
            float rms = (float)atof(argv[i] + 9);
            if (rms >= 20.0f && rms <= 2000.0f) c->tx_rms = rms;
            else ok = 0;
        }
        else if (!strcmp(argv[i], "--no-tx-cal")) do_tx_cal = 0;
        else if (!strncmp(argv[i], "--air-power=", 12)) { /* bench: with FPVOS_AIR=1, and the air unit set to "up to" a higher one */
            c->air_fixed = atoi(argv[i] + 12);
            if (c->air_fixed < 13 || c->air_fixed > 26) ok = 0;
        }
    }
    uint32_t reg_blk = FPVOS_TX_REGION_CE;
    int reg_auto = 1;
    char reg_cc[4] = { 0 };
    if (fpvos_tx_parse_region(reg_str, &reg_blk, &reg_auto, reg_cc) != 0) {
        fprintf(stderr, "join: invalid --region=%s (use auto|ce|fcc|0..14)\n", reg_str);
        ok = 0;
    }
    c->comb_ants = comb_ants;
    c->secs = secs;
    c->live_tx = live;
    c->session = argc > 2 && !strcmp(argv[2], "--session");
    if (c->session && assets) fpvos_setting_hud(assets);
    c->channel = ch;
    c->then_ch = -1;
    c->strips = c->session ? fpvos_setting_strips() : 1;
    c->strips_blocked = c->session && c->strips > 1 && fpvos_strips_tried(c->strips);
    c->strips_use = (c->mode.width && !c->strips_blocked) ? c->strips : 1; /* the size has to be known */
    c->strips_most = -1;
    if (c->strips_blocked) {
        printf("join: strips: %d did not end well twice: whole pictures until another number is chosen\n", c->strips);
    }
    c->data = assets;
    c->ch_mode = c->session ? fpvos_ch_mode(fpvos_ch_load(assets)) : FPVOS_CH_FIXED;
    if (c->session) (void)fpvos_run_file(c->channel_path, sizeof c->channel_path, TG_FPVOS_CHANNEL_FILE);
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
        const char *pw = getenv("FPVOS_JOIN_PROBE_WIDTH");
        const int up = pr ? atoi(pr) : 0, wide = pw && (atoi(pw) == 10 || atoi(pw) == 20 || atoi(pw) == 40) ? atoi(pw) : 0;
        if (wide && (!stream_f || ant > 1u || (comb_ants == 4 && wide < 20))) {
            fprintf(stderr, "join: FPVOS_JOIN_PROBE_WIDTH needs --ant=0 or 1, and 20 or 40 with --quad\n");
            ok = 0;
        }
        if (pr && c->iqring && up > (wide ? -2 : 6) && up <= 11) {
            c->probe_width = wide;
            c->probe = PROBE_WAIT;
            c->probe_mcs = up;
            c->seek = 0; /* while the modem searches by itself, the DSP cannot be told to go back to samples */
            printf("join: ring: %u slots for %s with a probe of MCS %d at %d MHz\n", c->ring_n, c->ring_path, up, wide ? wide : 5);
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
    if (ant == 2u || ant == 3u) fe.rx_mute = 0u; /* it is for ant 0 and 1 */
#if !TG_S2DSP_BOARD_N3
    if (comb_ants == 4) fe.rx_off = 1u; /* RFIC1 hosts ANT2/3 RX + 5.8 GHz TX: mute ANT2/3 during TX */
#endif
    const int muted = fpvos_join_reply_muted(&fe, ant, TG_S2DSP_BOARD_N3);
    if (comb_ants == 4 && stream_f && muted) stream_f |= S2_STREAM_F_QUAD;
    else if (comb_ants == 2 && stream_f && ant < 2u && muted) stream_f |= S2_STREAM_F_BOTH;
    if (c->width && !c->widths.fixed && c->probe) c->width = 0;
    if (c->width && (!stream_f || ant > 1u || comb_ants == 1 || !muted || (c->widths.fixed && !c->seek) || c->probe_width)) { /* else the search begins with the link: join_width_seek() */
        fprintf(stderr, "join: --width needs --ant=0 or 1, two or four antennas and the modem's search\n");
        ok = 0;
    }
    if (!ok || !assets || lat < -100000 || lat > 4 * 122880 || c->ul_us < 0.0 || c->ul_us > 20000.0) {
        fprintf(stderr, "usage: fpvos_view join --assets=DIR [--live-tx] [--bind] [--channel=N] [--seconds=N]\n"
                        "         [--mcs=-1|0|3|5|6|8|10|auto[:MAX]] [--width=5|10|20|40|auto:MAX] [--video=1280x720@90 [--free-panel]]\n"
                        "         [--ant=0..3|auto] [--no-both|--quad] [--no-seek] [--no-rx-mute] [--rx-off]\n"
                        "         [--tx-gain=0x00..0x15] [--tx-power=DBM] [--tx-cap=DBM] [--air-power=13..26] [--region=auto|ce|fcc|0..14]\n"
                        "         [--tx-rms=LSB] [--no-tx-cal] [--fem2=TX:RX] [--ul-us=US] [--latency=TICKS]\n"
                        "         [--carrier-hz=HZ] [--slots=A,B] [--free-run]\n");
        free(c);
        return 2;
    }
    c->slot_addr[0] = slots[0];
    c->slot_addr[1] = slots[1];
    c->slot_for = -1;
    fpvos_told_none(&c->set.told);
    c->max_mcs = -1;
    if (c->session) {
        c->mode_rate = fpvos_setting_video(&c->mode_set);
        join_told(c, &c->set.told);
    }

    uint8_t ground[4] = { 0 }, air[4] = { 0 };
    int have_ground = 0, have_air = 0;
    snprintf(c->pair_path, sizeof c->pair_path, "%s/pair", assets);
    join_pair_load(c, bind, ground, air, &have_ground, &have_air);
    if (!have_ground) {
        fprintf(stderr, "join: no address\n");
        free(c);
        return 1;
    }
    fpvos_link_init(&c->link, ground, ch, bind, (uint8_t)(join_now_us() >> 16));
    c->pairing = bind;
    if (c->session && bind) fpvos_bind_open(&c->bind, join_now_us());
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
    c->rxq_cap = JOIN_RXQ_SLOTS;
    c->rxq = malloc((size_t)c->rxq_cap * S2_FIQ_SLOT_BYTES);
    int mem_ok = c->burst && c->rxq;

    size_t ap_len = 0, l1c_len = 0, cp_len = 0;
    uint8_t *ap = mem_ok ? fpvos_load_ap_image(&ap_len) : NULL, *l1c = mem_ok ? fpvos_load_l1c_image(&l1c_len) : NULL;
    uint8_t *cp = (mem_ok && !getenv("FPVOS_NO_CP_MRC")) ? fpvos_load_cp_image(&cp_len) : NULL;
    int loaded = 0, own_dsp = 0;
    pthread_t rx_thr, au_thr;
    int rx_thr_ok = 0, au_thr_ok = 0;
    join_ctx *fresh = c->session ? malloc(sizeof *fresh) : NULL;
    if (fresh) memcpy(fresh, c, sizeof *fresh);
    const s2_load_plan plan = {
        .ap = ap, .ap_len = ap_len,
        .l1c = l1c, .l1c_len = l1c_len,
        .cp = cp, .cp_len = cp_len,
    };
    fpvos_rx_config rcfg, bcfg;
    memset(&rcfg, 0, sizeof rcfg);
    memset(&bcfg, 0, sizeof bcfg);
    int parked = -1;

    if (ap && l1c) loaded = (fpvos_radio_load(&plan, &g_stop) == 0);
    int tuned = 0;
    uint32_t freq_mhz = open8030_channel_freq_khz(ch) / 1000u;
    s2_rx_stats rst;
    memset(&rst, 0, sizeof rst);
    if ((tuned = loaded && s2_bridge_tune_5g(freq_mhz, 0x104u, &rst, 5000) == 0)) {
        if (live && join_setup_live_tx(ch, freq_mhz, &fe, reg_blk, reg_auto, reg_cc, tx_pwr_dbm, tx_cap_dbm, do_tx_cal, 1) != 0)
            tuned = 0;
    }
    if (tuned && live && !bind && (c->session || getenv("FPVOS_AIR")) && fpvos_ch_row(ch) >= 0 && fpvos_ch_load(assets) == FPVOS_CH_AUTO) join_levels(c);
    if (tuned) {
        own_dsp = fpvos_dsp_image_load() == 0;
        rcfg.workers = JOIN_RX_WORKERS;
        rcfg.worker_nice = JOIN_RX_NICE;
        rcfg.on_au = join_on_au;
        rcfg.on_strip = join_on_strip;
        if (getenv("FPVOS_VIDEO_SAVE")) rcfg.video_save = fopen(getenv("FPVOS_VIDEO_SAVE"), "wb");
        rcfg.on_beacon = join_on_beacon;
        rcfg.on_mac = join_on_mac;
        rcfg.on_osd = join_on_osd;
        rcfg.on_msp = join_on_msp;
        rcfg.on_damage = join_on_damage;
        rcfg.cb_ctx = c;
        const int pic_pct = c->session ? fpvos_setting_picture() : 100;
        c->picture = pic_pct;
        fpvos_video_picture_size(pic_pct);
        c->vout = fpvos_video_open(FPVOS_CODEC_HEVC, c->mode.width ? (int)c->mode.width : 1920, c->mode.width ? (int)c->mode.height : 1080, 1);
        if (!c->vout) fprintf(stderr, "join: warning: VC8000D video_out unavailable\n");
        else {
            if (c->strips_use > 1) fpvos_video_strips(c->vout, c->strips_use);
            c->au_run = au_thr_ok = pthread_create(&au_thr, NULL, join_au_worker, c) == 0;
        }
        if (c->vout && c->session) {
            const fpvos_ui_config ucfg = {
                .session = c->session, .live_tx = c->live_tx, .pairing = c->pairing,
                .channel = c->channel, .data_dir = assets, .osd_link = &c->osd, .picture_size = pic_pct,
            };
            c->ui = fpvos_ui_create(&ucfg);
            if (c->ui) {
                (void)fpvos_ui_start(c->ui, c->vout);
                join_bind_push(c, join_now_us());
            }
        }
        if (c->vout && c->mode.width && !c->free_panel && fpvos_video_follow(c->vout, fpvos_video_fps(&c->mode)) != 0) printf("join: the panel cannot be locked to %u pictures a second\n", fpvos_video_fps(&c->mode));
        if (c->session && !c->vout) c->end = FPVOS_END_SCREEN;
        bcfg.mode_2m5 = 1;
        if (c->end == FPVOS_END_STOPPED && join_receivers(c, &rcfg, &bcfg, own_dsp) == 0 && c->link.have_air) join_use_air(c, c->link.air);
        if (c->width && (!own_dsp || fpvos_burst_image_load(c->width >= 20 ? 4 : c->width / 5) != 0)) c->width = 0;
        rx_thr_ok = c->rx && pthread_create(&rx_thr, NULL, join_rx_worker, c) == 0;
    }

again:;
    /* 1. Lock the TDD rhythm on the VTX downlink. */
    int locked = 0, bind_mode = 0, bind_told = 0;
    fpvos_rx_stats bst;
    memset(&bst, 0, sizeof bst);
    uint32_t lock_slots = 0u;
    const int lock_tries = c->session ? JOIN_LOCK_TRIES_SESSION : JOIN_LOCK_TRIES;
    if (c->session && tuned) {
        if (!fpvos_ui_active(c->ui)) fpvos_video_show_ui(c->vout, 1);
        if (bind) join_status(c, "amber", JOIN_PRESS, "Pairing", -1);
        else join_status(c, "amber", "Waiting for the air unit", "Waiting", -1);
    }
    int lock_err = 0;
    /* The modem finds the bursts itself, if this air unit is known. Else, or if it finds none: samples, as below. */
    const int seek = c->seek && rx_thr_ok && stream_f;
    int asked = seek ? join_seek(c, ant | stream_f, JOIN_SEEK_TRIES, &lock_err, &lock_slots) : -1;
    locked = asked > 0;
    /* It can be on another channel still: it stays there when only we begin anew */
    const int elsewhere = c->session && !bind && fpvos_ch_row(ch) >= 0;
    if (asked == 0 && elsewhere && !g_stop && !c->halt) locked = join_elsewhere(c, ant | stream_f, &lock_err, &lock_slots);
    asked = locked ? 1 : asked;
    for (int tries = 0; rx_thr_ok && !locked && !bind_mode && !g_stop && !c->halt && tries < lock_tries; tries++) {
        if (c->session) join_ui_act(c), join_bind_tick(c);
        if (g_stop || c->halt) break;
        uint32_t got = 0u;
        lock_err = s2_bridge_stream_fiq_cb(ant | stream_f, JOIN_LOCK_FRAMES, join_lock_cb, c, &c->halt, &got, 5000);
        lock_slots += got;
        if (lock_err != 0) break;
        while (!g_stop && !c->halt) { /* let the decoder drain */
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
        if (bind_mode && c->session) { /* it goes over to 5 MHz by itself: go on listening */
            if (!bind_told) {
                printf("join: the air unit is in pairing mode (2.5 MHz bursts)\n");
                join_status(c, "amber", "The air unit is in pairing mode", "Pairing", -1);
            }
            bind_told = 1, bind_mode = 0;
        }
        /* Switched on after us? Then the modem can take over now. If not, once more from samples: the rhythm has aged. */
        if (locked && asked == 0) {
            asked = 1;
            locked = join_seek(c, ant | stream_f, JOIN_SEEK_AGAIN, &lock_err, &lock_slots) > 0;
            if (lock_err != 0) break;
            if (!locked) tries = 0;
        } else if (!locked && !bind_mode && ((asked == 0 && elsewhere && tries % JOIN_SEEK_EVERY == JOIN_SEEK_EVERY - 1) ||
                                             fpvos_ui_searching(c->ui))) {
            locked = join_elsewhere(c, ant | stream_f, &lock_err, &lock_slots);
            if (lock_err != 0) break;
        }
        join_ui_act(c);
    }
    if (locked && c->channel != TG_FPVOS_PAIRING_CHANNEL) parked = -1;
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
           c->channel, open8030_channel_freq_khz(c->channel) / 1000u, live ? "LIVE-TX Band-4" : "DRYRUN (RF OFF)", gain,
           ground[0], ground[1], ground[2], ground[3], bind ? ", pairing" : "",
           locked ? "LOCKED" : "NOT locked");
    if (!locked && !bind_mode && !g_stop && !c->halt) {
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
    if (!bind_mode && !c->halt && (locked || c->free_run)) {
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
            cfg_ok = ar8030_s2_build_rfc_tx_prog_ex(AR8030_S2_TX_5G_SPI_PORT, 1u, gain, 0x20u, sc.burst_ticks, &fe, &prog) == 0 &&
                     ar8030_s2_build_txdfe_desc(c->slot_addr[0], FPVOS_REPLY_OUT_SAMPLES, 0x50u, td[0]) == 0 &&
                     ar8030_s2_build_txdfe_desc(c->slot_addr[1], FPVOS_REPLY_OUT_SAMPLES, 0x51u, td[1]) == 0 &&
                     ar8030_s2_txdfe_rate(td[0], FPVOS_REPLY_TX_HZ) == 0 && ar8030_s2_txdfe_rate(td[1], FPVOS_REPLY_TX_HZ) == 0;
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
    uint32_t epoch_frames = S2_DUPLEX_CONTINUOUS;
    const char *ef = getenv("FPVOS_JOIN_EPOCH"); /* bench: short epochs to exercise the restart */
    if (ef && strtoul(ef, NULL, 0) >= 500u && strtoul(ef, NULL, 0) <= JOIN_EPOCH_FRAMES)
        epoch_frames = (uint32_t)strtoul(ef, NULL, 0);
    uint32_t epochs = 0u;
    while (cfg_ok && stream_ok && !g_stop && !c->halt) {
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
        c->say_policy = c->say_key = c->say_widths = c->say_most = c->say_fixed = -1;
        c->track = 0u;
        c->on_air = 0u;
        join_rxq_resize(c, JOIN_RXQ_LIVE);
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
        /* (10 MHz does not fit into 5.6 MS/s: all of it comes as the radio delivers it) */
        const uint32_t ddc_f = stream_f && !c->probe_width && fpvos_rx_takes_resampled(c->rx) ? S2_STREAM_F_DDC : 0u;
        c->use_bins = ddc_f ? FPVOS_RX_WORDS : FPVOS_RX_SAMPLES;
        fpvos_rx_use_bins(c->rx, c->use_bins);
        pthread_mutex_unlock(&c->rx_mu);
        const int stream_timeout_ms = (epoch_frames == S2_DUPLEX_CONTINUOUS)
                                    ? 5000
                                    : (int)(epoch_frames * 2u + 5000u);
        const uint32_t hop_f = fpvos_ch_row(c->channel) >= 0 ? S2_STREAM_F_HOPS : 0u; /* go along with the air unit */
        int sr = s2_bridge_stream_duplex(ant | stream_f | ddc_f | hop_f, epoch_frames, join_fiq_cb, c, join_pull_cb, c,
                                         &c->halt, &got, stream_timeout_ms);
        rt.sched_priority = 0;
        (void)sched_setscheduler(0, SCHED_OTHER, &rt);
        epochs++;
        ctl.stop = 1;
        if (ctl_ok) pthread_join(ctl_thr, NULL);
        if (sr != 0 && !g_stop && !c->halt) {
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
        const int kept = c->width ? s2_bridge_burst_check() : 0;
        if (c->width) printf("join: width: the image and its table %s\n", !kept ? "are as they were put there" : kept > 0 ? "have CHANGED" : "cannot be read: the modem does not answer");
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
        if (live) {
            struct fpvos_l1c_tx_tlm tx_fin;
            if (s2_bridge_tx_pwr_query(&tx_fin, 1000) == 0 && tx_fin.magic == FPVOS_L1C_TX_TLM_MAGIC) {
                printf("join: tx-safety final PA=%d/%dC Die=%.1fC tflags=0x%x duty_rej=%u duty_ticks=%u idx=%u rfic=0x%02x dig=0x%02x\n",
                       (int8_t)(tx_fin.temps_word & 0xffu), (int8_t)((tx_fin.temps_word >> 8) & 0xffu),
                       0.1 * (int16_t)((tx_fin.temps_word >> 16) & 0xffffu),
                       tx_fin.temp_flags & 0xffu, tx_fin.temp_flags >> 8, tx_fin.duty_ticks,
                       tx_fin.solved_word0 & 0xffu, (tx_fin.solved_word0 >> 8) & 0xffu,
                       (tx_fin.solved_word0 >> 16) & 0xffu);
            }
        }
        if (cp != NULL) {
            struct fpvos_cp_ctrl cpc;
            memset(&cpc, 0, sizeof cpc);
            if (s2_bridge_read_shm((uint32_t)TG_S2DSP_CP_CTRL_GLOBAL, &cpc, sizeof cpc, 1000) == 0 &&
                cpc.magic == FPVOS_CP_MRC_MAGIC) {
                printf("join: cp magic=0x%08x ver=%u rdy=%u hb=%u seq=%u/%u wgen=%u wslot=%u hdr=%u pil=%u cyc(hdr=%.1fus max=%.1fus pil=%.1fus) irc=%u last(sgn=%d rate=%d along=%d/%d pwr=%d sh=%u/%u/%u/%u) fault=(0x%08x,0x%08x)\n",
                       cpc.magic, cpc.version, cpc.ready, cpc.heartbeat, cpc.req_seq, cpc.ack_seq,
                       cpc.w_gen, cpc.w_slot, cpc.header_cnt, cpc.pilot_cnt,
                       cpc.last_header_cyc / 416.0, cpc.max_header_cyc / 416.0, cpc.last_pilot_cyc / 416.0,
                       cpc.irc_used_cnt, cpc.out_signs, cpc.out_rate, cpc.out_along, cpc.out_all,
                       cpc.out_power_sum, cpc.out_share_q8[0], cpc.out_share_q8[1],
                       cpc.out_share_q8[2], cpc.out_share_q8[3], cpc.fault_cfsr, cpc.fault_hfsr);
            }
        }
        rc = stream_ok || g_stop ? 0 : 1;
    }
    /* In-session relink: restart only the link while video, HUD, menu, and recorder stay up. */
    int why = c->relink;
    pthread_mutex_lock(&c->s_mu);
    const int bind_running = c->bind.state == FPVOS_BIND_RUNNING;
    pthread_mutex_unlock(&c->s_mu);
    if (!why && c->session && !locked && !lock_err) why = bind_running ? RELINK_BIND : RELINK_UNHEARD;
    if (why && !g_stop && au_thr_ok && join_video_anew(c)) join_video_again(c, "set anew while there was no air unit", FPVOS_END_SETTING);
    if (why && fresh && tuned && rx_thr_ok && !g_stop && c->end == FPVOS_END_STOPPED) {
        const int was_bind = bind;
        bind = bind_running;
        ch = c->channel;
        if (why == RELINK_BIND && !was_bind) {
            const int saved = fpvos_ch_load(c->data);
            if (fpvos_ch_row(ch) < 0) ch = (uint8_t)(fpvos_ch_row(saved) >= 0 ? saved : TG_FPVOS_OPEN8030_DEFAULT_CHANNEL);
            c->then_ch = ch != TG_FPVOS_PAIRING_CHANNEL && fpvos_ch_row(ch) >= 0 ? (int)ch : -1;
            ch = TG_FPVOS_PAIRING_CHANNEL;
            parked = -1;
        } else if (why == RELINK_BACK) {
            const int saved = fpvos_ch_load(c->data);
            ch = (uint8_t)(fpvos_ch_row(saved) >= 0 ? saved : TG_FPVOS_OPEN8030_DEFAULT_CHANNEL);
            c->then_ch = parked = -1;
        } else if (why == RELINK_LOST && ch == TG_FPVOS_PAIRING_CHANNEL && c->then_ch >= 0) {
            parked = c->then_ch;
        } else if (why == RELINK_UNHEARD && parked >= 0) {
            c->then_ch = ch == TG_FPVOS_PAIRING_CHANNEL ? -1 : parked;
            ch = (uint8_t)(ch == TG_FPVOS_PAIRING_CHANNEL ? parked : TG_FPVOS_PAIRING_CHANNEL);
        } else if (why == RELINK_WIDTH) {
            const int most = fpvos_setting_width();
            c->width = most == 5 ? 20 : most;
        }
        const int reload = cfg_ok || (why != RELINK_BIND && why != RELINK_BACK);
        static const char *const k_why[] = { "", "pairing", "no longer pairing", "the air unit was lost", "no air unit heard", "another width", "another channel mode" };
        printf("join: the link starts anew: %s, CH %d%s\n", k_why[why], fpvos_ch_number(ch), reload ? "" : ", the radio stays");
        fflush(stdout);
        join_rxq_resize(c, JOIN_RXQ_SLOTS);
        pthread_mutex_lock(&c->q_mu);
        c->rxq_live = c->rxq_skip = 0;
        pthread_mutex_unlock(&c->q_mu);
        c->channel = ch;
        c->pairing = bind;
        join_run_reset(c, fresh);
        join_status(c, "amber", bind ? JOIN_PRESS : "Waiting for the air unit", bind ? "Pairing" : "Waiting", -1);
        int up = 1;
        if (reload) up = fpvos_radio_stock() == 0 && fpvos_radio_load(&plan, &g_stop) == 0;
        freq_mhz = open8030_channel_freq_khz(ch) / 1000u;
        up = up && s2_bridge_tune_5g(freq_mhz, 0x104u, &rst, 5000) == 0;
        if (up && live)
            up = join_setup_live_tx(ch, freq_mhz, &fe, reg_blk, reg_auto, reg_cc, tx_pwr_dbm, tx_cap_dbm, do_tx_cal, reload) == 0;
        if (up && reload) {
            if (live && !bind && c->ch_mode == FPVOS_CH_AUTO && !c->levels.known && fpvos_ch_row(ch) >= 0) join_levels(c);
            own_dsp = fpvos_dsp_image_load() == 0;
            if (c->width && (!own_dsp || fpvos_burst_image_load(c->width >= 20 ? 4 : c->width / 5) != 0)) c->width = 0;
        }
        if (up) {
            join_pair_load(c, bind, ground, air, &have_ground, &have_air);
            pthread_mutex_lock(&c->rx_mu);
            fpvos_rx_destroy(c->rx);
            if (c->rx_bind) fpvos_rx_destroy(c->rx_bind);
            c->rx = c->rx_bind = NULL;
            up = have_ground && join_receivers(c, &rcfg, &bcfg, own_dsp) == 0;
            pthread_mutex_lock(&c->s_mu);
            fpvos_link_init(&c->link, ground, ch, bind, (uint8_t)(join_now_us() >> 16));
            if (have_air && !bind) {
                memcpy(c->link.air, air, 4u);
                c->link.have_air = 1;
            }
            fpvos_width_init(&c->widths, fpvos_setting_width(), 0);
            pthread_mutex_unlock(&c->s_mu);
            if (up && have_air && !bind) join_use_air(c, air);
            pthread_mutex_unlock(&c->rx_mu);
        }
        if (up && !g_stop) {
            c->seek = !bind;
            c->relink = RELINK_NONE;
            c->halt = 0;
            join_bind_push(c, join_now_us());
            goto again;
        }
        if (!g_stop) c->end = FPVOS_END_RADIO;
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
    if (c->rx && getenv("FPVOS_JOIN_OSD")) { /* bench: the last OSD screen, for the air unit's temperature */
        const ar8030_osd_screen *o = &fpvos_rx_osd(c->rx)->screen;
        for (int r = 0; r < AR8030_OSD_ROWS; r++) {
            char line[AR8030_OSD_COLS + 1];
            int used = 0;
            for (int k = 0; k < AR8030_OSD_COLS; k++) {
                const uint8_t v = o->cell[r][k];
                line[k] = v > 32u && v < 127u ? (char)v : v == 32u || !v ? ' ' : '~';
                if (line[k] != ' ') used = k + 1;
            }
            if (used) printf("join: osd %2d: %.*s\n", r, used, line);
        }
    }
    /* Free HUD, key grab, and RX buffers before restoring stock O4 radio so teardown never thrashes RAM or traps BACK. */
    if (c->rx) { fpvos_rx_destroy(c->rx); c->rx = NULL; }
    free(c->rxq); c->rxq = NULL;
    free(c->burst); c->burst = NULL;
    free(fresh); fresh = NULL;
    if (c->ui) {
        fpvos_ui_stop(c->ui, c->end == FPVOS_END_NO_AIR_UNIT);
        c->ui = NULL;
    }
    /* Restore stock O4 radio before closing vout so a wedged decoder/2D engine can never leave our radio running. */
    fprintf(stderr, "fpvos_view: restoring stock O4 radio...\n");
    fprintf(stderr, "fpvos_view: stock O4 radio %s\n", fpvos_radio_stock() == 0 ? "is back" : "RESTORE FAILED: reboot the goggles");
    if (au_thr_ok) {
        pthread_mutex_lock(&c->au_mu);
        c->au_done = 1;
        pthread_cond_broadcast(&c->au_cv);
        while (!c->au_idle) pthread_cond_wait(&c->au_cv, &c->au_mu);
        pthread_mutex_unlock(&c->au_mu);
    }
    if (c->strips_bad) fpvos_strips_try(-c->strips);
    else if (c->strips_try == 1) fpvos_strips_try(0); /* it ended as it should */
    if (c->vout) {
        uint32_t dec = 0u, push = 0u, back = 0u, err = 0u;
        fpvos_video_stats(c->vout, &dec, &push, &back, &err);
        printf("join: pictures received=%u dropped=%u refused=%u decoded=%u shown=%u skipped=%u errors=%u\n",
               c->video_aus, c->au_drops, c->au_errs, dec, push - back, back, err);
        join_latency_take(c);
        if (c->lat.run.n) {
            join_print_latency("of the run", &c->lat.run, 99u);
            printf("\n");
        }
        fpvos_video_close(c->vout);
    }
    if (au_thr_ok) {
        pthread_mutex_lock(&c->au_mu);
        c->au_done = 2;
        pthread_cond_broadcast(&c->au_cv);
        pthread_mutex_unlock(&c->au_mu);
        pthread_join(au_thr, NULL);
    }
    fpvos_osd_link_close(&c->osd);
    for (uint32_t i = 0; i < sizeof c->auq / sizeof c->auq[0]; i++) free(c->auq[i].data);
    pthread_mutex_destroy(&c->au_mu);
    pthread_cond_destroy(&c->au_cv);
    if (c->dump_f) fclose(c->dump_f);
    if (c->iqring) {
        join_ring_flush(c, "exit");
        free(c->iqring);
    }
    free(ap);
    free(l1c);
    free(cp);
    free(fresh);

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
