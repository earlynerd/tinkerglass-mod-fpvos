/*
 * fpvos_tx_sched.h — L1C autonomous one-reply-per-TDD-cycle uplink scheduler: shared
 * SHARERAM layout + freestanding timing math (used by dsp/m7/l1c/txdfe.c, ap_fpvos.c,
 * service/s2_loader.c and a host unit test). No libc, no 64-bit division.
 *
 * Timing model (mirrors include/ar8030_tx.h, agent-B contract):
 *   on_air = sf_base(fire subframe) + latency + wait + AR8030_S2_PRE_SLOT_ADVANCE
 * The host folds latency + PRE_SLOT_ADVANCE into `lat_total`, and gives the on-air start of
 * the TX window of one cycle (`anchor_tx`, linear ticks) plus the cycle period (Q8 ticks).
 * Linear tick = sf * 122880 + tick, modulo FPVOS_SCHED_WRAP (1024 subframes).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_TX_SCHED_H
#define FPVOS_TX_SCHED_H

#include <stdint.h>

#define FPVOS_SCHED_BASE        0x733f8500u /* after TXDFE desc @ 0x733f8400..0x733f848f */
#define FPVOS_SCHED_MAGIC       0x31535854u /* 'TXS1' */
#define FPVOS_SCHED_TICKS_SF    122880u
#define FPVOS_SCHED_WRAP        (1024u * 122880u) /* 125,829,120 */
#define FPVOS_SCHED_WAIT_WORDS  4u
#define FPVOS_SCHED_WAIT_MIN    4u
#define FPVOS_SCHED_WAIT_MAX    (4u * 0xffffu)
#define FPVOS_SCHED_WAIT_IDX    2u          /* RFC desc_words[2..5] = WAIT words */
#define FPVOS_SCHED_HB_MAX      200u        /* RFC calls (~ms) without host heartbeat -> disable */

#define FPVOS_SCHED_F_LIVE      0x1u        /* submit TXDFE + AFE_TX (else: program-only DRYRUN) */
#define FPVOS_SCHED_F_WAIT      0x2u        /* patch desc_words[2..5] with the computed wait */

#define FPVOS_SLOT_FREE         0u
#define FPVOS_SLOT_READY        1u
#define FPVOS_SLOT_PLAYING      2u

#define FPVOS_SCHED_FIRE        0
#define FPVOS_SCHED_NOT_YET     1
#define FPVOS_SCHED_MISSED      2

struct fpvos_sched_slot {
    volatile uint32_t state;  /* FPVOS_SLOT_* : host FREE->READY, L1C READY->PLAYING->FREE */
    volatile uint32_t seq;    /* reply sequence number this slot holds (fires when == consume_seq) */
    volatile uint32_t addr;   /* SHARERAM IQ address (informational; desc carries the DMA offset) */
    volatile uint32_t nsamp;  /* samples (multiple of 1024) */
};

struct fpvos_sched {
    /* host/AP -> L1C (+0x000) */
    volatile uint32_t enable;      /* +0x00 FPVOS_SCHED_MAGIC = run */
    volatile uint32_t flags;       /* +0x04 FPVOS_SCHED_F_* */
    volatile uint32_t anchor_gen;  /* +0x08 bump after writing anchor_tx/anchor_frac */
    volatile uint32_t anchor_tx;   /* +0x0c on-air TX window start of some cycle (linear ticks) */
    volatile uint32_t anchor_frac; /* +0x10 Q8 fraction of anchor_tx */
    volatile uint32_t period_q8;   /* +0x14 TDD cycle in Q8 ticks (5633.9 us = 177,227,162) */
    volatile uint32_t lat_total;   /* +0x18 RFC start latency + PRE_SLOT_ADVANCE (ticks) */
    volatile uint32_t burst_ticks; /* +0x1c TX burst length from TX-on (ticks), for AFE hold */
    volatile uint32_t heartbeat;   /* +0x20 incremented by AP on every host duplex/sched packet */
    volatile uint32_t rsv0[3];     /* +0x24 */
    struct fpvos_sched_slot slot[2];       /* +0x30..+0x4f */
    volatile uint32_t txdfe[2][36];        /* +0x50..+0x16f per-slot TXDFE CFG descriptor */
    /* L1C -> host (+0x170) */
    volatile uint32_t cur_gen;     /* +0x170 anchor_gen last adopted */
    volatile uint32_t next_tx;     /* +0x174 next cycle on-air start (linear ticks) */
    volatile uint32_t next_frac;   /* +0x178 */
    volatile uint32_t consume_seq; /* +0x17c next reply sequence to fire */
    volatile uint32_t fires;       /* +0x180 cycles a reply was spliced */
    volatile uint32_t misses;      /* +0x184 cycles skipped: slot for consume_seq not READY */
    volatile uint32_t late;        /* +0x188 cycles skipped: no idle RFC slot in reach */
    volatile uint32_t last_bb28;   /* +0x18c bb28 at last fire */
    volatile uint32_t last_wait;   /* +0x190 wait ticks at last fire */
    volatile uint32_t last_slot;   /* +0x194 slot index of last fire (PLAYING until AFE off) */
    volatile uint32_t hb_seen;     /* +0x198 heartbeat value last observed */
    volatile uint32_t hb_age;      /* +0x19c RFC calls since heartbeat changed */
    volatile uint32_t wd_trips;    /* +0x1a0 heartbeat watchdog disables */
    volatile uint32_t done;        /* +0x1a4 bursts completed (AFE powered down) */
    /* why a cycle was counted in `misses` */
    volatile uint32_t miss_slot;   /* +0x1a8 slot not READY; [31:16] of these: still PLAYING */
    volatile uint32_t miss_seq;    /* +0x1ac slot READY with another reply */
    volatile uint32_t miss_margin; /* +0x1b0 [31:16] too little time to the request, [15:0] last time left / 16 ticks */
};

#define FPVOS_SCHED_TLM_OFF     0x170u
#define FPVOS_SCHED_TLM_WORDS   14u
#define FPVOS_SCHED_SIZE        0x1b4u

/* bb28 [31:20] = sf (0..1023), [19:0] = tick (0..122879) -> linear tick. */
static inline uint32_t fpvos_sched_lin(uint32_t bb28) {
    return ((bb28 >> 20) & 0x3ffu) * FPVOS_SCHED_TICKS_SF + (bb28 & 0xfffffu);
}

static inline uint32_t fpvos_sched_bb28(uint32_t lin) {
    uint32_t sf = 0u;
    lin %= FPVOS_SCHED_WRAP;
    while (lin >= FPVOS_SCHED_TICKS_SF * 64u) { lin -= FPVOS_SCHED_TICKS_SF * 64u; sf += 64u; }
    while (lin >= FPVOS_SCHED_TICKS_SF) { lin -= FPVOS_SCHED_TICKS_SF; sf++; }
    return (sf << 20) | lin;
}

/* (a - b) modulo FPVOS_SCHED_WRAP, for a, b in [0, WRAP); any 32-bit b allowed if < 2*WRAP. */
static inline uint32_t fpvos_sched_sub(uint32_t a, uint32_t b) {
    while (b >= FPVOS_SCHED_WRAP) b -= FPVOS_SCHED_WRAP;
    return (a >= b) ? (a - b) : (a + FPVOS_SCHED_WRAP - b);
}

/* Wait (ticks) from the program start of a commit in subframe `sf` to the TX-on that puts
 * the window on air at `tx_lin`. Values above WRAP/2 mean "already passed". */
static inline uint32_t fpvos_sched_wait(uint32_t tx_lin, uint32_t sf, uint32_t lat_total) {
    uint32_t base = sf * FPVOS_SCHED_TICKS_SF + lat_total;
    return fpvos_sched_sub(tx_lin, base);
}

/* FIRE as soon as the wait fits the two WAIT words; NOT_YET while further ahead; MISSED once
 * the instant can no longer be reached. */
static inline int fpvos_sched_decide(uint32_t w) {
    if (w >= FPVOS_SCHED_WRAP / 2u || w < FPVOS_SCHED_WAIT_MIN) return FPVOS_SCHED_MISSED;
    if (w > FPVOS_SCHED_WAIT_MAX) return FPVOS_SCHED_NOT_YET;
    return FPVOS_SCHED_FIRE;
}

/* Four WAIT words, each 1..0xffff, summing to w (w in WAIT_MIN..WAIT_MAX). */
static inline void fpvos_sched_split(uint32_t w, volatile uint32_t *out) {
    uint32_t rem = w;
    for (uint32_t i = 0u; i < FPVOS_SCHED_WAIT_WORDS; i++) {
        uint32_t left = FPVOS_SCHED_WAIT_WORDS - 1u - i;
        uint32_t take = (rem > 0xffffu + left) ? 0xffffu : (rem - left);
        out[i] = take;
        rem -= take;
    }
}

/* Anchor word 1: Q8 fraction in [7:0]; low 24 bits of the measured Q8 cycle in [31:8] (0: keep the period). */
static inline uint32_t fpvos_sched_anchor_word(uint32_t frac, uint32_t period_q8) {
    return (frac & 0xffu) | (period_q8 << 8);
}

/* Period carried by an anchor word: the value nearest `cur` with those low 24 bits, taken only within 0.1 %. */
static inline uint32_t fpvos_sched_anchor_period(uint32_t cur, uint32_t word) {
    uint32_t lo = word >> 8;
    if (lo == 0u) return cur;
    int32_t d = (int32_t)((lo - (cur & 0xffffffu)) << 8) / 256;
    int32_t lim = (int32_t)(cur / 1000u);
    return (d > lim || d < -lim) ? cur : cur + (uint32_t)d;
}

static inline void fpvos_sched_advance(uint32_t *tx, uint32_t *frac, uint32_t period_q8) {
    uint32_t f = *frac + (period_q8 & 0xffu);
    uint32_t t = *tx + (period_q8 >> 8) + (f >> 8);
    *frac = f & 0xffu;
    while (t >= FPVOS_SCHED_WRAP) t -= FPVOS_SCHED_WRAP;
    *tx = t;
}

/* Whether SPI port 0 is free of our reply's own writes (rx_mute switches ant 0/1 off at its start and on again after it), by
 * the cycle alone: next_tx may be the coming reply or, once that is handed over, the one after it. With room on both sides
 * for the start's calibration, the words after the burst, and a caller that is held up after asking. */
#define FPVOS_SCHED_SPI0_GUARD  12288u      /* 100 us */
static inline int fpvos_sched_clear(uint32_t now, uint32_t next_tx, uint32_t period_q8, uint32_t burst_ticks, uint32_t guard) {
    const uint32_t period = period_q8 >> 8;
    if (period <= burst_ticks + 2u * guard) return 1; /* not set up */
    uint32_t d = fpvos_sched_sub(now, next_tx);
    d = d < FPVOS_SCHED_WRAP / 2u ? d % period : period - 1u - (FPVOS_SCHED_WRAP - 1u - d) % period;
    return d > burst_ticks + guard && d < period - guard;
}

static inline int fpvos_sched_spi0_free(uint32_t now, uint32_t next_tx, uint32_t period_q8, uint32_t burst_ticks) {
    return fpvos_sched_clear(now, next_tx, period_q8, burst_ticks, FPVOS_SCHED_SPI0_GUARD);
}

/* AFE/TXDFE hold for txdfe_en (3 -> 2 -> 0 protocol generalised): the burst ends
 * lat_eff + w + burst_ticks after the commit's subframe base (where req actually starts near
 * the end of the commit subframe when lat_total is still uncalibrated < 1 sf). While
 * txdfe_en >= 3 AFE_TX stays powered and no new reply is spliced; stock RFC requests are always
 * chained untouched (a stub with the wrong number of 0x383c0028 RXDFE start strobes stops RX,
 * assert 0x250/0x69b). At txdfe_en == 2 AFE_TX powers down. */
static inline uint32_t fpvos_sched_hold(uint32_t lat_total, uint32_t w, uint32_t burst_ticks) {
    uint32_t lat_eff = (lat_total < FPVOS_SCHED_TICKS_SF)
                           ? (lat_total + FPVOS_SCHED_TICKS_SF)
                           : lat_total;
    uint32_t end = lat_eff + w + burst_ticks;
    uint32_t c = (end + FPVOS_SCHED_TICKS_SF - 1u) / FPVOS_SCHED_TICKS_SF;
    if (c < 2u) c = 2u;
    if (c > 6u) c = 6u;
    return c + 1u;
}

/* LIVE-program safety gate (AP CMD_SCHED_CTL & L1C TX fire): RFC FIFO words are either
 * 16-bit RFIC SPI words (reg<<8|val; 0x7c selects the bank) or 32-bit MIPI RFFE pairs
 * (0x01U000RR followed by an 8-bit value). Only bank 0 may be written, and only the 5G TX
 * chain registers: gain 0x17/0x3f <= max_gain, 0x16/0x3e in {0x0f, 0x6b, 0x7b}, enable
 * 0x10/0x38 in {0x00, 0x07}. Anything else is rejected, and the program must end with both
 * 5G TX chains off and RX restored. */
#define FPVOS_SCHED_TX_GAIN_MAX 0x15u

static inline int fpvos_sched_spi_safe_ex(const uint32_t *spi, uint32_t n, uint8_t max_gain) {
    uint32_t bank = 0u, tx_on = 0u, bcast = 0u, rx_off = 0u;
    for (uint32_t i = 0u; i < n; i++) {
        uint32_t w = spi[i];
        if (w > 0xffffu) {
            /* Only allow well-formed MIPI RFFE addr+data pairs: 0x01U000RR + 8-bit val. */
            if ((w & 0xff0fff00u) != 0x01000000u || i + 1u >= n || spi[i + 1u] > 0xffu) return 0;
            i++;
            continue;
        }
        uint32_t reg = w >> 8, val = w & 0xffu;
        if (w == 0x0780u) continue; /* SPI framing header */
        if (reg == 0x7cu) { bank = val; continue; }
        if (reg == 0x78u) {                     /* broadcast only to all TX banks, or unicast */
            if (val != 0x00u && val != 0xc3u && val != 0x3cu) return 0;
            bcast = val;
            continue;
        }
        if (bcast == 0x3cu) {                   /* RX-bank half of the stock deep wake only */
            if (bank != 4u || w != 0x4369u) return 0;
            continue;
        }
        if (bank == 1u && bcast == 0u) {        /* common bank: exact stock deep-wake values only */
            if (w != 0x4269u && w != 0x5d29u && w != 0x5eb9u && w != 0x471fu && w != 0x541fu && w != 0x5627u) return 0;
            continue;
        }
        if (bank == 2u && bcast == 0xc3u) {     /* TX-bank wake/sleep only (s2-docs 04 idle deep wake/sleep) */
            if (reg != 0x42u || (val != 0x68u && val != 0x69u)) return 0;
            continue;
        }
        if ((bank == 3u || bank == 8u) && bcast == 0u) { /* 5G TX chain banks: exact stock 5.8 GHz values only */
            if (w != 0x4500u && w != 0x4100u && w != 0x4269u && w != 0x4307u && w != 0x4422u &&
                w != 0x46f3u && w != 0x470fu && w != 0x4b16u && w != 0x4064u &&
                w != 0x7291u) return 0;
            continue;
        }
        if (bank != 0u || bcast != 0u) return 0;
        if (reg == 0x17u || reg == 0x3fu) {
            if (val > (uint32_t)max_gain) return 0;
        } else if (reg == 0x16u || reg == 0x3eu) {
            if (val != 0x0fu && val != 0x6bu && val != 0x7bu) return 0;
        } else if (reg == 0x11u || reg == 0x39u) {
            if (val != 0x0bu) return 0; /* TX output route only; never the 0x4b loopback or others */
        } else if (reg == 0x20u || reg == 0x28u) { /* 5G RX chain off during TX, must be restored */
            uint32_t bit = (reg == 0x20u) ? 1u : 2u;
            if (val == 0x00u) rx_off |= bit;
            else if (val == 0x01u) rx_off &= ~bit;
            else return 0;
        } else if (reg == 0x21u || reg == 0x29u) { /* stock RX restore strobe */
            if (val != 0x7du && val != 0x7cu) return 0;
        } else if (reg == 0x10u || reg == 0x38u) {
            uint32_t bit = (reg == 0x10u) ? 1u : 2u;
            if (val == 0x07u) tx_on |= bit;
            else if (val == 0x00u) tx_on &= ~bit;
            else return 0;
        } else {
            return 0;
        }
    }
    return tx_on == 0u && rx_off == 0u && bcast == 0u && bank == 0u;
}

static inline int fpvos_sched_spi_safe(const uint32_t *spi, uint32_t n) {
    return fpvos_sched_spi_safe_ex(spi, n, FPVOS_SCHED_TX_GAIN_MAX);
}

/* The N3's own rule for a live program, besides fpvos_sched_spi_safe(): its amplifier pins (GPIO bank 1) may only go from
 * receive to the one transmit pattern and back, and stay there no longer than the burst; no other pin, no MIPI front end, no
 * other lane, chip or chain. The FIFO is played whole and in order: TX on before the pins, TX off before they go back, with
 * a wait of at least FPVOS_SCHED_SPI_WORD_TICKS a word in between for the SPI words to land, so the amplifiers do not switch
 * under a transmitting chip. No gate word after TX off. One end mark, after all of it, and only waits behind it: the
 * sequencer may stop there. */
#define FPVOS_SCHED_BANK1(v)       (0x29000001u | ((uint32_t)(v) << 16))
#define FPVOS_SCHED_N3_BURST_MAX   245760u
#define FPVOS_SCHED_N3_ON_EXTRA    4096u /* the gate's lead and tail */
#define FPVOS_SCHED_SPI_WORD_TICKS 72u   /* = AR8030_S2_RFC_SPI_WORD_TICKS */
#define FPVOS_SCHED_N3_SETTLE_MAX  4608u /* 64 words: longest wait between TX off and the pins' return */

/* How long the N3's lane plays a TXDFE descriptor (words 1 and 12; ar8030_s2_build_txdfe_desc(), ar8030_s2_txdfe_rate()),
 * without its tail, in 122.88 MHz ticks: its symbols of 1024 samples and the flush. Word 12 is the resampler's ratio, 2^29 at
 * 247 / 16 MS/s. 0 for a ratio outside the transmitter's own range. */
#define FPVOS_TXDFE_RATIO_MAX 0x20000000u
#define FPVOS_TXDFE_RATIO_MIN 0x08000000u
static inline uint32_t fpvos_txdfe_play_ticks(uint32_t d1, uint32_t d12) {
    if (d12 < FPVOS_TXDFE_RATIO_MIN || d12 > FPVOS_TXDFE_RATIO_MAX) return 0u;
    /* 1024 * 122.88 * 16 / 247 = 8150.8 ticks a symbol at 2^29; both sides scaled by 2^-13 to stay within 32 bits */
    return (((d1 >> 14) & 0x3ffu) + 1u) * (8151u * 65536u / (d12 >> 13));
}

static inline int fpvos_sched_n3_safe(const uint32_t *spi, uint32_t sc, const uint32_t *desc, uint32_t dc, uint32_t lane,
                                      uint32_t port, uint32_t fem_tx, uint32_t fem_rx, uint32_t burst) {
    uint32_t on = 0u, restored = 0u, n_spi = 0u, fifo = 0u, ticks = 0u, ended = 0u, need = 0u, settle = 0u;
    if (burst > FPVOS_SCHED_N3_BURST_MAX) return 0;
    for (uint32_t i = 0u; i < sc; i++) {
        if (spi[i] > 0xffffu || spi[i] == 0x3807u) return 0;
    }
    for (uint32_t i = 0u; i < dc; i++) {
        uint32_t w = desc[i], hi = w & 0xffff0000u;
        if (i >= FPVOS_SCHED_WAIT_IDX && i < FPVOS_SCHED_WAIT_IDX + FPVOS_SCHED_WAIT_WORDS && hi != 0u) return 0; /* these get patched */
        if (i == 0u && (w == 0x383c0028u || w == 0x28u)) continue;
        if (ended && hi != 0u) return 0;
        if (w == 0x10000000u) {
            if (on || !restored || n_spi != 2u) return 0;
            ended = 1u;
        } else if (hi == 0u) {
            if (on && n_spi == 2u) settle += w; /* TX off is out, the pins not yet back */
            else if (on) ticks += w;
        } else if ((w & 0xf8070000u) == 0x90000000u) {
            uint32_t n = ((w >> 19) & 0x3fu) + 2u;
            /* the first (TX on) before the pins; the second (TX off) while they still transmit */
            if (((w >> 25) & 3u) != port || n_spi > 1u || on != n_spi || restored || (w & 0xffffu) != fifo) return 0;
            if (n_spi == 1u) need = n * FPVOS_SCHED_SPI_WORD_TICKS;
            fifo += n;
            n_spi++;
        } else if (w == FPVOS_SCHED_BANK1(fem_tx)) {
            if (on || restored || n_spi != 1u) return 0;
            on = 1u;
        } else if (w == FPVOS_SCHED_BANK1(fem_rx)) {
            if (!on || n_spi != 2u || settle < need) return 0;
            on = 0u;
            restored = 1u;
        } else {
            uint32_t op = hi & ~(0xfu << 18);
            if (!on || n_spi != 1u || (op != 0x38800000u && op != 0x30010000u && op != 0x30000000u)) return 0;
            if (((w >> 18) & 0xfu) != (1u << lane)) return 0;
            ticks += w & 0xffffu;
        }
        if (ticks > burst + FPVOS_SCHED_N3_ON_EXTRA || settle > FPVOS_SCHED_N3_SETTLE_MAX) return 0;
    }
    return ended && restored && !on && n_spi == 2u && fifo == sc;
}

/* A program for a dry run: waits and an SPI bank select only. */
static inline int fpvos_sched_n3_quiet(const uint32_t *spi, uint32_t sc, const uint32_t *desc, uint32_t dc) {
    for (uint32_t i = 0u; i < sc; i++) {
        if (spi[i] != 0x0780u && spi[i] != 0x7c00u) return 0;
    }
    for (uint32_t i = 0u; i < dc; i++) {
        uint32_t w = desc[i];
        if ((i == 0u && w == 0x383c0028u) || w == 0x10000000u || w <= 0xffffu) continue;
        if ((w & 0xf8070000u) != 0x90000000u || (w & 0xffffu) + ((w >> 19) & 0x3fu) + 2u > sc) return 0;
    }
    return 1;
}

/* Patch every Bank-0 5.8 GHz TX gain write (0x17 / 0x3f) in a validated SPI FIFO buffer
 * to L1C's solved RFIC gain code. Returns number of gain words patched. */
static inline uint32_t fpvos_sched_spi_patch_gain(uint32_t *spi, uint32_t n, uint8_t gain_code) {
    uint32_t bank = 0u, bcast = 0u, patched = 0u;
    for (uint32_t i = 0u; i < n; i++) {
        uint32_t w = spi[i];
        if (w > 0xffffu) { i++; continue; }
        if (w == 0x0780u) continue;
        uint32_t reg = w >> 8, val = w & 0xffu;
        if (reg == 0x7cu) { bank = val; continue; }
        if (reg == 0x78u) { bcast = val; continue; }
        if (bank == 0u && bcast == 0u && (reg == 0x17u || reg == 0x3fu)) {
            spi[i] = (reg << 8) | (uint32_t)gain_code;
            patched++;
        }
    }
    return patched;
}

/* RFC descriptor cold-switching & hardware-timed PA-OFF safety validator:
 *   - No FEM#0 TX (0x14) simultaneously with FEM#0 RX (0x08), nor FEM#1 TX (0xa0) with FEM#1 RX (0x40).
 *   - No SPDT Bank 2 switch (0x2a / 0x21) while FEM Bank 1 PA is ON (cold-switching invariant).
 *   - Every FEM TX PA assertion must end with FEM PA OFF at end of descriptor list.
 *   - Every TXDFE start (0x3001xxxx) must be paired with TXDFE stop (0x3000xxxx), with
 *     active burst duration <= max_burst_ticks. */
static inline int fpvos_sched_desc_safe(const uint32_t *desc, uint32_t n, uint32_t max_burst_ticks) {
    if (!desc || n < 5u || n > 32u) return 0;
    uint32_t pa_on = 0u, txdfe_on = 0u, active_ticks = 0u;
    for (uint32_t i = 0u; i < n; i++) {
        uint32_t w = desc[i];
        uint32_t op = w >> 24;
        if (op == 0x29u) {
            uint32_t val = (w >> 16) & 0xffu;
            uint32_t f0 = (val >> 2) & 0x07u; /* FEM#0 bits [4:2]: 0x5=TX, 0x2/0x6=RX, 0x0=OFF */
            uint32_t f1 = (val >> 5) & 0x07u; /* FEM#1 bits [7:5]: 0x5=TX, 0x2/0x6=RX, 0x0=OFF */
            /* Reject any invalid TX+RX simultaneous state (bit 0=CTX with bit 1=CRX). */
            if (((f0 & 1u) && (f0 & 2u)) || ((f1 & 1u) && (f1 & 2u))) return 0;
            pa_on = ((f0 == 5u) ? 1u : 0u) | ((f1 == 5u) ? 2u : 0u);
        } else if (op == 0x2au || op == 0x21u) {
            if (pa_on != 0u) return 0; /* cold-switching violation: SPDT moved while PA ON */
        } else if ((w & 0xff030000u) == 0x30010000u) {
            txdfe_on = 1u;
            active_ticks = 0u;
        } else if ((w & 0xff030000u) == 0x30000000u) {
            txdfe_on = 0u;
        } else if (txdfe_on) {
            if ((w >> 16) == 0u || (w & 0xff800000u) == 0x38800000u) {
                active_ticks += (w & 0xffffu);
                if (active_ticks > max_burst_ticks) return 0;
            }
        }
    }
    return pa_on == 0u && txdfe_on == 0u;
}

/* A slot's 36-word TXDFE descriptor must DMA exactly that slot: qword offset (words 33/34)
 * relative to 0x73100000, sample count (word 35 low 18 bits) and 1024-sample symbols
 * (word 1 bits 14..23). */
static inline int fpvos_sched_txdfe_ok(const uint32_t *d, uint32_t addr, uint32_t nsamp) {
    uint32_t q = (addr - 0x73100000u) >> 3;
    return d[33] == q && d[34] == q && (d[35] & 0x3ffffu) == nsamp &&
           ((d[1] >> 14) & 0x3ffu) == nsamp / 1024u;
}

#endif
