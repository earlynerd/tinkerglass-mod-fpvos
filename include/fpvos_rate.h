/*
 * fpvos_rate.h — which rate (MCS) the air unit is asked to send at.
 *
 * The receiver chooses the rate: the header of its replies carries a request, repeated until the air unit's
 * bursts arrive at that rate (fpvos_link.h puts it there).
 *
 * It runs on the modem (fpvos_reply_loop.h), which has every half burst's passes and puts the request into the reply itself.
 * Pure logic with no I/O or clock, for the host test. The same at every width (fpvos_width.h). The error correction's passes say how
 * much is in reserve, so the next rate is asked for as soon as there is enough for it. Should it not hold all the same, it is left
 * alone for a while, longer each time; not so with half the passes, 3 to 5 dB more: then it was a gap in the signal, not the rate.
 * Unless it failed right after the step up: short disturbances break blocks at the higher rate and hardly show in the passes of the lower.
 * The way down is quicker than that: fpvos_loop_half() asks for the next lower rate half burst by half burst, and
 * fpvos_rate_fell() takes note of it. What is here goes down too, for what that does not see.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_RATE_H
#define FPVOS_RATE_H

#include <stddef.h>
#include <stdint.h>
#ifndef FPVOS_RATE_BARE     /* the modem's bridge has no C library: it leaves out what reads text and what takes floating point */
#include <stdlib.h>
#include <string.h>
#else
void *memset(void *dst, int c, size_t n);
#endif

#define FPVOS_RATES            7
#define FPVOS_RATE_STATS       7    /* fpvos_rx_stats counts as many */
#define FPVOS_RATE_AUTO        6    /* automatic goes up to this one: MCS 10 */
#define FPVOS_RATE_RUN         3u   /* a request is this many replies long */

#define FPVOS_RATE_ASK_US      250000u  /* a request takes ~60 ms to get on air, the answer some more */
#define FPVOS_RATE_ASK_MAX     8u       /* automatic: a higher rate not given after this many requests is left alone */
#define FPVOS_RATE_LEAST_US    300000u  /* at a rate at least this long before the next, as Open8030 */
#define FPVOS_RATE_LOOK_N      24u      /* half bursts for a quick look (350 to 470 come in a second): one step down with more than 1 in 8 failed */
#define FPVOS_RATE_WINDOW_N    64u      /* for a full one: down with more than 1 failed (on a wide link WIDE_BURST), up with none */
#define FPVOS_RATE_GONE_US     150000u  /* 3 in 4 failed for so long, whatever the rate: to MCS 3 at once */
#define FPVOS_RATE_BLOCK_US    1000000u /* a rate that failed is not tried for this long, then twice as long ... */
#define FPVOS_RATE_BLOCK_MAX   32000000u
#define FPVOS_RATE_SOON_US     800000u  /* failed so soon after the step up: 1 s, then 2, 4 and 8 without it, whatever the passes say */
/* On a wide link, where every lost half burst is a broken picture and the rate below looks nearly as good: a rate has to hold for
 * HOLDS_US before its failures count for less, and single failures, too few for a window, count as well: SPOTS of them in a row, each
 * within SPOT_US of the one before. */
#define FPVOS_RATE_WIDE_PLENTY 4u     /* a quarter of the passes: near the ground 0 to 4 a half burst, in the air 16 to 21 whether the next rate holds or not */
#define FPVOS_RATE_HOLDS_US    12000000u
#define FPVOS_RATE_WIDE_FIRST  4000000u /* the first wait after a failure */
#define FPVOS_RATE_SPOTS       3u
#define FPVOS_RATE_SPOT_US     1500000u
/* In flight single bursts get lost whole, both halves, while the ones next to them take few passes: the rate has no part in it, and from the one below
 * there is no way back before the link has left 40 MHz (2026-12-25). So so many failed in a window are still no reason, but at MCS 10. */
#define FPVOS_RATE_WIDE_BURST  2u
#define FPVOS_RATE_SILENT_US   300000u  /* nothing decoded for this long: a step down */

/* The setting "Link profile", after fpvOS's own (Open8030's bb_config). LOW: one lost half burst less is enough for a step down, a rate that failed
 * is not tried again for 10 s, then twice as long up to 80 s, and no two steps up at once. QUALITY: one lost half burst more is put up with. MCS 10
 * at 40 MHz is only for that one; the others stay at MCS 8 there. */
#define FPVOS_PROFILE_BALANCED 0
#define FPVOS_PROFILE_LOW      1
#define FPVOS_RATE_LOW_FIRST   10000000u
#define FPVOS_RATE_LOW_MAX     80000000u
#define FPVOS_PROFILE_QUALITY  2

/* lowest first; `stat` is the rate's place in fpvos_rx_stats.coded_blocks */
static const struct { int mcs; int stat; } k_fpvos_rate[FPVOS_RATES] = {
    { -1, 6 }, { 0, 5 }, { 3, 0 }, { 5, 1 }, { 6, 2 }, { 8, 3 }, { 10, 4 },
};
/* What a link carries at `mcs` and `mhz`, kbps; 0: not known. Open8030's link_rate_kbps() (MIT), which gives stock's figure: eight blocks
 * a cycle of 288 symbols x the modulation's bits, doubled per width step from 5 MHz (40 MHz are coded as 20 and take a shorter cycle), seven
 * bytes off per group of code words. MCS -1 is MCS 0 with each bit twice. */
static inline int fpvos_rate_kbps(int mcs, int mhz) {
    static const uint8_t bits[5] = { 1, 2, 4, 6, 8 }, cr[16] = { 0,0,0,1,2,0,1,2,0,1,2,0,1,2,0,1 };
    static const uint8_t mod[16] = { 0,0,0,0,0,1,1,1,2,2,2,3,3,3,4,4 }, grp[3] = { 4, 4, 8 };
    if (mcs < -1 || mcs > 13 || (mhz != 5 && mhz != 10 && mhz != 20 && mhz != 40)) return 0;
    const int index = mcs + 2, shift = (mhz == 5 ? 2 : mhz == 10 ? 3 : 4) - (index == 0 ? 2 : index == 1 ? 1 : 0);
    const uint32_t coded = (bits[mod[index]] * 288u) << shift, c = cr[index];
    const uint32_t groups = (coded / 2304u + grp[c] - 1u) / grp[c];
    const int bytes = (int)(coded * (c + 1u) / (c + 2u) / 8u) - 7 * (int)groups;
    return bytes > 0 ? (int)((uint64_t)bytes * 64000u / (mhz == 40 ? 4234u : 5634u)) : 0;
}
/* Twice the pairs of code words a half burst has per 5 MHz (MCS -1 has one pair at 5 MHz as well), and 1/100 passes a pair up to which there
 * is enough for the next rate, with 1 dB to spare (fpvos_width.h's table). */
static const struct { uint8_t pairs2, up; } k_fpvos_reserve[FPVOS_RATES] = { { 1, 140 }, { 2, 170 }, { 4, 185 }, { 4, 110 }, { 8, 170 }, { 8, 90 }, { 12, 0 } };
/* MCS 10 on a wide link. Recordings with noise added: its passes, 0.3 a pair at 25.8 dB, 1.0 from 24 to 22.5, 1.3 at 21, 1.9 at 19.6, 2.2 at 18.6. At
 * 20 MHz there is time for that, at 40 for 1 to 1.5 a pair. A signal so good leaves MCS 8 next to none, so they do not tell whether it is good
 * enough: going up is a trial, and one that failed is not made again soon, whatever the passes say. In flight MCS 8 took 0.1 to 0.25 a pair, and
 * MCS 10 would not have held (2026-12-25: 17 to 18 dB left at full power without the correction of ar8030_burst_still(), which MCS 10 did not have yet; some 20 to 22 with it).
 * First 40 MHz, which carry as much more for the same 3 dB and come sooner: hence the wait. */
#define FPVOS_RATE_TEN_UP      5u          /* 1/100 passes a pair at MCS 8, at 20 and 40 MHz */
#define FPVOS_RATE_TEN_AFTER   3000000u    /* at MCS 8 for so long */
#define FPVOS_RATE_TEN_FIRST   30000000u   /* the first wait after a failure, then four times as long ... */
#define FPVOS_RATE_TEN_MAX     480000000u
/* A wide link does without MCS 5: with rate 3/4 it has little against short disturbances. In two flights 1.1 and 2.4 % of its half bursts
 * failed, 0.3 and 1.0 % at MCS 6 after it, 0.0 and 0.3 % at MCS 3. So from MCS 3 on with enough for MCS 6, and 2 dB to spare. */
#define FPVOS_RATE_WIDE_NOT    3
#define FPVOS_RATE_WIDE_UP3    90u  /* 1/100 passes a pair at MCS 3 */

typedef struct {
    int      on, automatic;
    int      max;       /* index into k_fpvos_rate; the rate itself if not automatic */
    int      profile;   /* FPVOS_PROFILE_* */
    int      target;    /* -1: not known yet */
    int      received;  /* the rate the last blocks came at; -1: none yet */
    uint32_t asks;      /* requests for this target that went unanswered so far */
    uint32_t requests;
    uint64_t last_ask, since, last_block;
    uint64_t seen[FPVOS_RATES], failed[FPVOS_RATES]; /* the counters at the last step */
    uint32_t n, bad;    /* blocks at the target since it was reached or the window began */
    uint64_t blocked_until[FPVOS_RATES];
    uint32_t block_us[FPVOS_RATES];
    uint32_t soon[FPVOS_RATES]; /* so often in a row it failed right after the step up */
    uint32_t spots;     /* single failures in a row at this target */
    uint64_t spot_at;   /* the last one */
    int      climbed;   /* the target was reached from below */
    uint32_t refused;   /* bit i: the air unit did not go there when asked */
    uint32_t wide;      /* the width in 5 MHz: 1, 2, 4, and 4 for 40 too */
    int      at40;      /* it is 40 MHz, or is about to be */
    uint64_t passes, passes0; /* so far; when the window began */
    uint64_t fine;      /* when it was last not nearly all that failed */
} fpvos_rate;

static inline int fpvos_rate_index(int mcs) {
    for (int i = 0; i < FPVOS_RATES; i++) if (k_fpvos_rate[i].mcs == mcs) return i;
    return -1;
}

/* Off, nothing known */
static inline void fpvos_rate_init(fpvos_rate *r) {
    memset(r, 0, sizeof *r);
    r->target = r->received = -1;
    r->max = FPVOS_RATE_AUTO;
    r->wide = 1u;
}

#ifndef FPVOS_RATE_BARE
/* "3": always MCS 3. "auto": up to MCS 10, "auto:3": up to MCS 3. Returns 0, or -1 if it is none of these. */
static inline int fpvos_rate_parse(fpvos_rate *r, const char *s) {
    fpvos_rate_init(r);
    if (!strncmp(s, "auto", 4)) {
        r->automatic = 1;
        s += 4;
        if (!*s) { r->on = 1; return 0; }
        if (*s++ != ':') return -1;
    }
    char *end = NULL;
    const long v = strtol(s, &end, 10);
    if (end == s || *end || v < -1 || v > 10 || (r->max = fpvos_rate_index((int)v)) < 0) return -1;
    r->on = 1;
    return 0;
}
#endif

/* The next one down and up */
static inline int fpvos_rate_lower(const fpvos_rate *r, int t) { return t - 1 - (r->wide > 1u && t - 1 == FPVOS_RATE_WIDE_NOT); }
static inline int fpvos_rate_higher(const fpvos_rate *r, int t) { return t + 1 + (r->wide > 1u && t + 1 == FPVOS_RATE_WIDE_NOT); }

/* MCS 10 on a wide link: rarer trials */
static inline int fpvos_rate_ten(const fpvos_rate *r, int i) { return r->wide > 1u && k_fpvos_rate[i].mcs == 10; }

/* How high automatic goes */
static inline int fpvos_rate_top(const fpvos_rate *r) {
    return r->automatic && r->at40 && r->profile != FPVOS_PROFILE_QUALITY && k_fpvos_rate[r->max].mcs == 10 ? r->max - 1 : r->max;
}

static inline void fpvos_rate_go(fpvos_rate *r, int target, uint64_t now_us) {
    r->climbed = 0;
    r->spots = 0u;
    r->target = target;
    r->asks = 0u;
    r->last_ask = 0u;
    r->since = now_us;
    r->n = r->bad = 0u;
    r->passes0 = r->passes;
}

static inline void fpvos_rate_block(fpvos_rate *r, int i, uint64_t now_us) {
    const uint32_t usual = fpvos_rate_ten(r, i) ? FPVOS_RATE_TEN_FIRST : r->wide > 1u ? FPVOS_RATE_WIDE_FIRST : FPVOS_RATE_BLOCK_US;
    const int low = r->profile == FPVOS_PROFILE_LOW;
    const uint32_t first = low && usual < FPVOS_RATE_LOW_FIRST ? FPVOS_RATE_LOW_FIRST : usual;
    const uint32_t longest = fpvos_rate_ten(r, i) ? FPVOS_RATE_TEN_MAX : low ? FPVOS_RATE_LOW_MAX : FPVOS_RATE_BLOCK_MAX, times = fpvos_rate_ten(r, i) ? 4u : 2u;
    r->block_us[i] = !r->block_us[i] ? first : r->block_us[i] >= longest / times ? longest : r->block_us[i] * times;
    r->blocked_until[i] = now_us + r->block_us[i];
    if (i == r->target && r->climbed && now_us - r->since < FPVOS_RATE_SOON_US) r->soon[i] += r->soon[i] < 4u;
    else if (i == r->target && r->climbed) r->soon[i] = 0u;
}

/* Before each fpvos_rate_step(): how wide the link is (in 5 MHz; 4 for 40) and the passes so far. What failed at another width
 * says nothing here. */
static inline void fpvos_rate_width(fpvos_rate *r, uint64_t now_us, uint32_t wide, uint64_t passes) {
    r->passes = passes;
    if (wide == r->wide) return;
    r->fine = now_us;
    r->wide = wide;
    r->n = r->bad = 0u;
    r->passes0 = passes;
    memset(r->blocked_until, 0, sizeof r->blocked_until);
    memset(r->block_us, 0, sizeof r->block_us);
    memset(r->soon, 0, sizeof r->soon);
}

/* A gap in the signal, seen in the counters over all rates: nonzero once when it is over, the time to ask for a keyframe. What was lost
 * damages every picture until the next one, and one asked for before would get lost as well. */
#define FPVOS_GAP_N            8u       /* so many half bursts lost since all was well */
typedef struct { uint64_t n, bad; uint32_t lost; } fpvos_gap;
static inline int fpvos_gap_over(fpvos_gap *g, uint64_t n, uint64_t bad) {
    const uint64_t dn = n - g->n, db = bad - g->bad;
    g->n = n;
    g->bad = bad;
    if (db) g->lost += (uint32_t)db;
    if (db || dn < 4u) return 0;
    const int over = g->lost >= FPVOS_GAP_N;
    g->lost = 0u;
    return over;
}

/* Pictures build on each other: a damaged or missing one spoils all after it until a keyframe, or for the 17 pictures in which intra refresh
 * goes over the whole picture. So ask for a keyframe at once, and again until one has come whole: the request or the keyframe can get lost. */
#define FPVOS_KEY_AGAIN_US     150000u  /* one takes some 85 ms to come */
#define FPVOS_KEY_LATER_US     500000u  /* after three in vain */
typedef struct { int broken; uint32_t asks; uint64_t since, asked; } fpvos_key;
static inline void fpvos_key_broken(fpvos_key *k, uint64_t now_us) {
    if (k->broken) return;
    k->broken = 1;
    k->asks = 0u;
    k->since = now_us;
}
/* A keyframe has come; if it is damaged itself, fpvos_key_broken() follows. How long it took, 0: nothing was broken */
static inline uint64_t fpvos_key_whole(fpvos_key *k, uint64_t now_us) {
    const uint64_t us = k->broken ? now_us - k->since : 0u;
    k->broken = 0;
    return us;
}
/* Nonzero: ask now */
static inline int fpvos_key_due(fpvos_key *k, uint64_t now_us) {
    if (!k->broken || (k->asked && now_us - k->asked < (k->asks < 3u ? FPVOS_KEY_AGAIN_US : FPVOS_KEY_LATER_US))) return 0;
    k->asked = now_us;
    k->asks++;
    return 1;
}

/* Which rate (an index) the modem is to watch and leave for the next lower one by itself; -1: none */
static inline int fpvos_rate_watch(const fpvos_rate *r, int linked) {
    return r->on && r->automatic && linked && r->target > 0 && k_fpvos_rate[r->target].mcs >= 3 ? r->target : -1;
}

/* It has done so, watching `from`. Returns nonzero if that is a step down for us too. Before fpvos_rate_step(). */
static inline int fpvos_rate_fell(fpvos_rate *r, int from, uint64_t now_us) {
    if (!r->automatic || from <= 0 || r->target != from) return 0;
    fpvos_rate_block(r, from, now_us);
    fpvos_rate_go(r, fpvos_rate_lower(r, from), now_us);
    return 1;
}

/* The new blocks since the last call, in dn and db; notes at which rate they came */
static inline void fpvos_rate_count(fpvos_rate *r, uint64_t now_us, const uint64_t blocks[FPVOS_RATE_STATS], const uint64_t bad[FPVOS_RATE_STATS],
                                    uint64_t dn[FPVOS_RATES], uint64_t db[FPVOS_RATES]) {
    uint64_t most = 0u;
    int came = -1;
    for (int i = 0; i < FPVOS_RATES; i++) {
        const int s = k_fpvos_rate[i].stat;
        dn[i] = blocks[s] - r->seen[i];
        db[i] = bad[s] - r->failed[i];
        r->seen[i] = blocks[s];
        r->failed[i] = bad[s];
        if (dn[i] > most) { most = dn[i]; came = i; }
    }
    if (came >= 0) {
        r->received = came;
        r->refused &= ~(1u << came);
        r->last_block = now_us;
    }
}

/* In place of fpvos_rate_step() while the link's width is the matter (fpvos_width.h): what is lost now, or the silence of a
 * change that failed, says nothing about the rate at 5 MHz. */
static inline void fpvos_rate_hold(fpvos_rate *r, uint64_t now_us, const uint64_t blocks[FPVOS_RATE_STATS], const uint64_t bad[FPVOS_RATE_STATS]) {
    uint64_t dn[FPVOS_RATES], db[FPVOS_RATES];
    if (!r->on) return;
    fpvos_rate_count(r, now_us, blocks, bad, dn, db);
    r->last_block = now_us;
    r->n = r->bad = 0u;
    r->passes0 = r->passes;
}

/* fpvos_rate_step()'s choice of the target */
static inline void fpvos_rate_choose(fpvos_rate *r, uint64_t now_us, const uint64_t dn[FPVOS_RATES], const uint64_t db[FPVOS_RATES]) {
    const int t = r->target, top = fpvos_rate_top(r);
    const int low = 2;                  /* MCS 3 */
    int others = 0;
    uint64_t n = 0u, bad = 0u;
    for (int i = 0; i < FPVOS_RATES; i++) others |= i != t && dn[i], n += dn[i], bad += db[i];
    if (n && 4u * bad < 3u * n) r->fine = now_us;
    if (t > top) {
        fpvos_rate_go(r, top, now_us);
        return;
    }
    if (r->wide == 1u && now_us - r->last_block > FPVOS_RATE_SILENT_US) { /* (a wide link is given up then: fpvos_width.h) */
        r->last_block = r->fine = now_us;
        if (t > 0) { fpvos_rate_block(r, t, now_us); fpvos_rate_go(r, fpvos_rate_lower(r, t), now_us); }
        return;
    }
    if (t > low && now_us - r->fine >= FPVOS_RATE_GONE_US) {
        fpvos_rate_block(r, t, now_us);
        fpvos_rate_go(r, low, now_us);
        return;
    }
    if (others) { /* the passes are not of this rate alone */
        r->n = r->bad = 0u;
        r->passes0 = r->passes;
        if (r->asks >= FPVOS_RATE_ASK_MAX && r->received < t) {
            r->refused |= 1u << t;
            fpvos_rate_block(r, t, now_us);
            fpvos_rate_go(r, r->received, now_us);
        }
        return;
    }
    r->n += (uint32_t)dn[t];
    r->bad += (uint32_t)db[t];
    if (r->wide > 1u && db[t]) {
        r->spots = r->spots && now_us - r->spot_at < FPVOS_RATE_SPOT_US ? r->spots + 1u : 1u;
        r->spot_at = now_us;
        if (r->spots >= FPVOS_RATE_SPOTS && t > low) {
            fpvos_rate_block(r, t, now_us);
            fpvos_rate_go(r, fpvos_rate_lower(r, t), now_us);
            return;
        }
    }
    const int full = r->n >= FPVOS_RATE_WINDOW_N, low_latency = r->profile == FPVOS_PROFILE_LOW;
    const uint32_t usual = r->wide > 1u && !fpvos_rate_ten(r, t) ? FPVOS_RATE_WIDE_BURST : 1u;
    const uint32_t most_bad = usual + (r->profile == FPVOS_PROFILE_QUALITY) - (uint32_t)low_latency;
    if (r->n < FPVOS_RATE_LOOK_N || (!full && 8u * r->bad <= r->n && !(low_latency && r->bad > most_bad))) return;
    if (8u * r->bad > r->n || r->bad > most_bad) {
        if (t > 0) {
            fpvos_rate_block(r, t, now_us);
            fpvos_rate_go(r, fpvos_rate_lower(r, t), now_us);
        } else {
            r->n = r->bad = 0u;
            r->passes0 = r->passes;
        }
        return;
    }
    const int up = fpvos_rate_higher(r, t), ten = up < FPVOS_RATES && fpvos_rate_ten(r, up);
    const uint32_t enough = ten && r->wide > 2u ? FPVOS_RATE_TEN_UP : r->wide > 1u && up != t + 1 ? FPVOS_RATE_WIDE_UP3 : k_fpvos_reserve[t].up;
    const uint64_t took = 200u * (r->passes - r->passes0), most = (uint64_t)enough * (t || r->wide > 1u ? k_fpvos_reserve[t].pairs2 * r->wide : 2u) * r->n;
    const int good = !r->bad && took <= most, plenty = !ten && !low_latency && (r->wide > 1u ? FPVOS_RATE_WIDE_PLENTY : 2u) * took <= most;
    if (now_us - r->since >= (r->wide > 1u ? FPVOS_RATE_HOLDS_US : 2u * (uint64_t)FPVOS_RATE_BLOCK_US)) r->block_us[t] = 0u; /* it holds */
    r->n = r->bad = 0u;
    r->passes0 = r->passes;
    if (!good || up > top || now_us - r->since < (ten ? FPVOS_RATE_TEN_AFTER : FPVOS_RATE_LEAST_US)) return;
    const uint32_t soon = r->soon[up];
    uint64_t until = r->blocked_until[up];
    if (plenty && !(r->refused >> up & 1u)) until += (soon ? FPVOS_RATE_BLOCK_US << (soon - 1u) : 0u) - (uint64_t)r->block_us[up];
    if (now_us < until) return;
    r->soon[t] = 0u; /* this one is good */
    fpvos_rate_go(r, up, now_us);
    r->climbed = 1;
}

/* Call about every 50 ms with the receiver's block counters. `linked`: the handshake is over.
 * Returns the index of the rate to request now, or -1. */
static inline int fpvos_rate_step(fpvos_rate *r, uint64_t now_us, const uint64_t blocks[FPVOS_RATE_STATS],
                                  const uint64_t bad[FPVOS_RATE_STATS], int linked) {
    if (!r->on) return -1;
    uint64_t dn[FPVOS_RATES], db[FPVOS_RATES];
    fpvos_rate_count(r, now_us, blocks, bad, dn, db);
    if (!linked) { /* also a new handshake: it starts over at MCS -1 */
        r->target = -1;
        return -1;
    }
    if (r->target < 0) {
        if (r->received < 0) return -1;
        fpvos_rate_go(r, r->automatic && r->received < fpvos_rate_top(r) ? r->received : fpvos_rate_top(r), now_us);
        r->last_block = now_us;
    }

    if (!r->automatic && r->target != r->max) fpvos_rate_go(r, r->max, now_us);
    if (r->automatic) fpvos_rate_choose(r, now_us, dn, db);
    if (r->received == r->target) {
        r->asks = 0u;
        return -1;
    }
    if (r->last_ask && now_us - r->last_ask < FPVOS_RATE_ASK_US) return -1;
    r->last_ask = now_us;
    r->asks++;
    r->requests++;
    return r->target;
}

#ifndef FPVOS_RATE_BARE
/* 0..100 for DJI's signal bars, from a second's blocks. Its UI warns from 55 down: here 5 % failed. */
static inline int fpvos_rate_quality(uint64_t blocks, uint64_t bad) {
    static const struct { double loss, q; } p[] = { { 0, 100 }, { 0.01, 80 }, { 0.05, 55 }, { 0.2, 20 }, { 1, 1 } };
    if (!blocks) return 0;
    const double x = bad >= blocks ? 1.0 : (double)bad / (double)blocks;
    int i = 1;
    while (i < 4 && x > p[i].loss) i++;
    return (int)(p[i - 1].q + (x - p[i - 1].loss) * (p[i].q - p[i - 1].q) / (p[i].loss - p[i - 1].loss) + 0.5);
}
#endif

#endif /* FPVOS_RATE_H */
