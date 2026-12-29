/*
 * fpvos_rx.h — Continuous 1 kHz FIQ1 streaming receiver & AR8030 burst decoder.
 *
 * Consumes consecutive 65,536-byte FIQ1 slots (1.000 ms @ 15.36 MS/s stamped
 * with Sparrow2's 122.88 MHz bb28 timer) from either live async USB3 DMA
 * (`s2_bridge_stream_fiq_cb`) or offline `.fiq` recordings, detects TDD bursts
 * across 1 ms slot boundaries, tracks rhythm lock, demodulates AR8030L1/W2
 * frames, parses 0x58 Open8030 MAC packets, and feeds H.265 Access Units and
 * OSD telemetry to downstream callbacks (e.g. VC8000D `video_out.c`).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_RX_H
#define FPVOS_RX_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "ar8030_dsp_rx.h"
#include "ar8030_osd.h"
#include "ar8030_stream.h"
#include "ar8030_tx.h"
#include "fpvos_rate.h"
#include "open8030_mac.h"
#include "s2_loader.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t seq;           /* latest FIQ1 sequence number */
    uint32_t bb28;          /* bb28 at burst onset */
    int64_t  onset_tick64;  /* linearized 122.88 MHz onset tick */
    float    cp_coh;        /* cyclic-prefix correlation [0..1] */
    float    pcoh;          /* universal pilot lock coherence [0..1] */
    float    eps;           /* fractional CFO (subcarriers) */
    int      k_cfo;         /* integer CFO (-1, 0, +1) */
    int      ds_off;        /* data-symbol index of first extracted symbol */
    int      n_syms;        /* equalized data symbols (0..24) */
    int      rhythm_locked; /* nonzero once TDD rhythm tracker is locked */
    double   cycle_us;      /* regressed TDD cycle period (us) */
    double   rms_us;        /* rhythm lock residual RMS (us) */
    int      beacon_ok;     /* nonzero if a base-rate block was right */
    int      mac_pkts;      /* valid 0x58 MAC packets parsed in this burst */
    int      mcs;           /* decoded MCS (0, 3, 5, 6), or -1 if none / unread */
} fpvos_rx_burst_info;

typedef void (*fpvos_rx_burst_cb)(const fpvos_rx_burst_info *info, void *ctx);
typedef void (*fpvos_rx_beacon_cb)(int half, const uint8_t *payload, size_t len, void *ctx);
typedef void (*fpvos_rx_mac_cb)(const open8030_mac_packet *pkt, void *ctx);
typedef void (*fpvos_rx_osd_cb)(const ar8030_osd_screen *screen, void *ctx);

typedef struct {
    int workers;             /* demodulator threads for bursts on a locked rhythm; 0: on the caller's */
    int worker_nice;         /* their priority (0: as the caller's) */
    int                mode_2m5;        /* 0 = 5 MHz (5.6 MS/s), 1 = 2.5 MHz bind (2.8 MS/s) */
    int                offset_override; /* nonzero: use offset_hz instead of mode default */
    double             offset_hz;       /* custom RX NCO shift in Hz */
    ar8030_au_cb       on_au;           /* optional H.265 Annex-B Access Unit callback */
    FILE              *video_save;      /* optional: the video bytes as they leave the link layer (bench) */
    ar8030_damage_cb   on_damage;       /* optional H.265 stream damage callback */
    ar8030_strip_cb    on_strip;        /* optional: a strip of a picture that comes in strips */
    fpvos_rx_burst_cb  on_burst;        /* optional decoded burst telemetry callback */
    fpvos_rx_beacon_cb on_beacon;       /* optional: the base rate's idle beacons */
    fpvos_rx_mac_cb    on_mac;          /* optional decoded 0x58 MAC packet callback */
    fpvos_rx_osd_cb    on_osd;          /* optional complete OSD screen callback */
    ar8030_msp_cb      on_msp;          /* optional: each of the flight controller's messages */
    void              *cb_ctx;          /* opaque user pointer passed to callbacks */
} fpvos_rx_config;

typedef struct {
    uint64_t slots_ok;
    uint64_t slots_fresh;
    uint64_t slots_bad;
    uint64_t slots_dropped;
    uint64_t slots_bins;     /* came as symbols (fpvos_rx_use_bins) */
    uint64_t slots_words;    /* came as data bits */
    uint64_t slots_seek;     /* the modem was looking for the air unit */
    uint64_t slots_wide;     /* came from a wide link */
    uint64_t halves_wide;    /* with half a burst in them */
    uint64_t bursts_detected;
    uint64_t bursts_locked;
    uint64_t peak_sum;       /* of every locked burst's largest sample, middle half (full scale 2047) */
    uint64_t halves, passes; /* half bursts the DSP has corrected, and the passes it took for all of them */
    uint64_t coded_blocks[FPVOS_RATE_STATS], coded_bad[FPVOS_RATE_STATS]; /* at MCS 3, 5, 6, 8, 10, 0 and -1: all, and those not verified by the error correction */
    uint64_t bursts_clipped; /* locked bursts that hit the converter's limit: another antenna or less gain */
    uint64_t bursts_missing;  /* due while locked, but the radio did not deliver enough of the slot */
    uint64_t beacons_ok;
    uint64_t mac_pkts;
    uint64_t mac_missing, mac_late, mac_resent; /* by sequence number: skipped (also with every burst received and no
                                                   video missing), came after a newer one was used, came again for nothing */
    uint64_t mac_mended;        /* sent again after a damaged or lost one, and used in its place */
    uint64_t video_bytes;
    uint64_t video_frames;
    uint64_t osd_screens;
    ar8030_air_report air;      /* the air unit's last report: temperature, power, low power; count 0: none yet */
    double   bb_dt_min_us;
    double   bb_dt_max_us;
    double   bb_dt_sum_us;
    uint64_t bb_dt_count;
    int32_t  peak_iq;
    double   noise_pwr;
    int      rhythm_locked;
    double   cycle_us;
    double   rms_us;
} fpvos_rx_stats;

typedef struct fpvos_rx fpvos_rx;

/* Create and initialize a continuous FIQ1 streaming RX pipeline. */
fpvos_rx *fpvos_rx_create(const fpvos_rx_config *cfg);
void      fpvos_rx_destroy(fpvos_rx *rx);

/* Feed one 65,536-byte FIQ1 slot (1.000 ms @ 15.36 MS/s).
 * Returns 0 if slot header/seqlock is valid, negative if corrupt. */
int  fpvos_rx_push_slot(fpvos_rx *rx, const uint8_t slot[S2_FIQ_SLOT_BYTES]);
/* Same, for a slot that waited in a queue: arrival_ns is fpvos_rx_host_ns() when it arrived. Timer wraps
 * (1.024 s) are counted on this clock, so a late stamp would shift the predicted reply by whole wraps. */
int     fpvos_rx_push_slot_at(fpvos_rx *rx, const uint8_t slot[S2_FIQ_SLOT_BYTES], int64_t arrival_ns);
int64_t fpvos_rx_host_ns(void);

/* Flush any trailing in-progress burst at end of stream / file. */
void fpvos_rx_flush(fpvos_rx *rx);

/* Query cumulative RX pipeline statistics and latest OSD/air telemetry. */
void fpvos_rx_get_stats(const fpvos_rx *rx, fpvos_rx_stats *out);
/* What fpvos_order.h noted of damaged blocks and copies since *said, as text for the log; returns its length, 0: nothing */
size_t fpvos_rx_order_notes(const fpvos_rx *rx, uint32_t *said, char *out, size_t size);
/* Whether slots may come resampled (S2_FIQ_DDC_BYTES): the DSP's mixer is fixed at the usual 480 kHz. */
int fpvos_rx_takes_resampled(const fpvos_rx *rx);
/* Let the DSP transform the symbols once the rhythm is locked. What it has to be told comes from fpvos_rx_next_order(), to
 * be sent in this order: op, a0, a1 (S2_DUPLEX_OP_TURN, _BINS) and len bytes. Returns 0 if there is nothing to send. */
typedef struct {
    uint32_t op, a0, a1, len;
    uint32_t data[FPVOS_ORDER_WORDS];
} fpvos_rx_order;
enum { FPVOS_RX_SAMPLES = 0, FPVOS_RX_BINS, FPVOS_RX_WORDS }; /* how far the DSP may go; the last needs symbol 0 to be known */
void fpvos_rx_use_bins(fpvos_rx *rx, int how);
/* From now on the modem finds the bursts, and finds them again, by itself (fpvos_search.h). It needs FPVOS_RX_WORDS and both of the
 * air unit's symbols 0, from fpvos_rx_use_air() or once both were seen. Returns nonzero if they are known. */
int  fpvos_rx_use_search(fpvos_rx *rx, int on);
int  fpvos_rx_searches(const fpvos_rx *rx);
/* The air unit's symbols 0, with a link and without: `id` is the XOR of its 4 address bytes (fpvos_reply_identity()). Without this they
 * are learnt, and at the login, when the symbol changes, that costs 8 bursts. May be called from on_mac. */
void fpvos_rx_use_air(fpvos_rx *rx, uint8_t id);
/* FPVOS_RX_WORDS: the DSP goes on to the corrected data bits, and nothing here does it for it. It needs the code words' tables,
 * for the host to put where the DSP finds them (s2_bridge_dsp_maps()). `at`: that address; without
 * it (0) the DSP stops at the symbols, as with FPVOS_RX_BINS. */
void fpvos_rx_maps(const fpvos_rx *rx, uint32_t out[FPVOS_MAPS_WORDS]);
void fpvos_rx_use_maps(fpvos_rx *rx, uint32_t at);
int  fpvos_rx_next_order(fpvos_rx *rx, fpvos_rx_order *o);
const ar8030_rhythm_tracker *fpvos_rx_rhythm(const fpvos_rx *rx);
/* Unwrap a linear baseband tick close to now (+-0.5 s) into the rhythm tracker's 64-bit time line,
 * also after a pause longer than the timer's 1.024 s wrap. Returns 0, or -1 before the first slot. */
int fpvos_rx_unwrap_now(const fpvos_rx *rx, uint32_t lin, int64_t *tick64);
const ar8030_osd_parser     *fpvos_rx_osd(const fpvos_rx *rx);
/* Latest flight-controller telemetry heard over MSP, clearing its `heard` mask. */
ar8030_fc                    fpvos_rx_take_fc(fpvos_rx *rx);
/* In on_au: when the air unit captured and sent that picture. NULL if it does not say. */
const ar8030_air_times      *fpvos_rx_air_times(const fpvos_rx *rx);
/* In on_au: that picture's size and rate, zeros if not known */
ar8030_picture_mode          fpvos_rx_picture_mode(const fpvos_rx *rx);

/* Pack 15,360 complex int16 samples (1.000 ms @ 15.36 MS/s) into a valid 65,536-byte
 * FIQ1 slot (useful for offline test synthesis and `.fiq` generators). */
void fpvos_rx_pack_slot(uint8_t slot_out[S2_FIQ_SLOT_BYTES],
                        uint32_t seq, uint32_t bb28, uint32_t ant,
                        const ar8030_ci16 samples[S2_FIQ_PAYLOAD_BYTES / 4u]);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_RX_H */
