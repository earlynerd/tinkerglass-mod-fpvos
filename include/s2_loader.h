/*
 * s2_loader.h — Volatile Sparrow2 (C5) bootloader/LK staging and stock O4 recovery.
 *
 * Loads optional volatile Cortex-M7 (AP/CP) hooks and CEVA-XC DSP record-chain
 * appendages into Sparrow2 RAM on DJI Goggles 3 (zv902, fw 01.00.1600) without
 * modifying /system, /vendor, or radio flash. Every error path or exit restores
 * DJI's stock O4 radio via s2_radio_stock().
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_S2_LOADER_H
#define FPVOS_S2_LOADER_H

#include <stddef.h>
#include <stdint.h>

#include "fpvos_bins_sched.h"

#ifdef __cplusplus
extern "C" {
#endif

/* CEVA-XC DSP boot-stub (0x73340000) record types in the 0x73200000 chain */
#define S2_DSP_REC_END   0u
#define S2_DSP_REC_PMEM  1u
#define S2_DSP_REC_DMEM  2u

/* 32-byte little-endian record header walked by the CEVA-XC boot stub. */
typedef struct {
    uint32_t type;   /* S2_DSP_REC_PMEM (1) or S2_DSP_REC_DMEM (2); 0 terminates */
    uint32_t length; /* payload bytes (multiple of 4) */
    uint32_t dst;    /* target PMEM/DMEM/SHARERAM address */
    uint32_t reserved[5];
} s2_dsp_record_hdr;

typedef struct {
    const uint8_t *ap_hook;           /* optional AP M7 volatile hook (NULL to skip) */
    size_t         ap_hook_len;
    const uint8_t *l1c_hook;          /* optional L1C M7 volatile hook @ 0x73069000 (NULL to skip) */
    size_t         l1c_hook_len;
    const uint8_t *dsp_payload;       /* optional CEVA-XC DSP PMEM/DMEM payload (NULL to skip) */
    size_t         dsp_payload_len;
    uint32_t       dsp_rec_type;      /* S2_DSP_REC_PMEM or S2_DSP_REC_DMEM */
    uint32_t       dsp_dst_addr;      /* destination address in DSP PMEM/DMEM */
    uint32_t       dsp_shm_patch_addr;/* optional 4-byte patch inside a stock type=2 SHARERAM record */
    uint32_t       dsp_shm_patch_old; /* expected stock word (verified before patching) */
    uint32_t       dsp_shm_patch_new; /* replacement word */
    int            widen_5g_band;     /* nonzero: widen 5 GHz RFIC table to 5470..5970 MHz */
} s2_load_plan;

typedef struct {
    uint32_t cur_nf;        /* L1C_RF_CUR_NF (low 16 bits = freq_mhz - 3186) */
    uint32_t meta;          /* settle_ms (from tune) or ap_tick (from rx_stats) */
    uint32_t rx_power[4];   /* RXDFE_POWER(0..3): mean I^2+Q^2 over last 1 ms */
    uint32_t rx_ticks[4];   /* RXDFE_TICKS(0..3): active 1 ms window counters */
    uint32_t search_br;     /* L1C_SEARCH_BR (0xe11ae11b when held) */
    uint32_t dsp_heartbeat; /* CEVA-XC persistent worker poll counter */
} s2_rx_stats;

#define S2_TX_MAX_SAMPLES   25600u      /* 1.6667 ms @ 15.36 MS/s hard safety cap (102,400 B) */
/* Two TX slots inside stock's own 2-slot TX SHARERAM DMA buffer (0x73100000..0x7313c307, 240 KiB,
 * zero-initialized BSS; TXDFE2 hardware DMA only addresses the 0x73100000..0x731fffff 1 MiB bank).
 * Slot 0 = 0x73100000..0x73118fff (100 KiB), Slot 1 = 0x7311e000..0x73136fff (100 KiB). */
#if defined(__has_include)
#if __has_include("tg_fpvos_contract.h")
#include "tg_fpvos_contract.h"
#endif
#endif
#ifdef TG_S2DSP_TX_BUF_BASE
#define S2_TX_BUF_BASE      ((uint32_t)TG_S2DSP_TX_BUF_BASE)
#else
#define S2_TX_BUF_BASE      0x73100000u
#endif
#ifdef TG_S2DSP_TX_SLOT0_BASE
#define S2_TX_SLOT0         ((uint32_t)TG_S2DSP_TX_SLOT0_BASE)
#define S2_TX_SLOT1         ((uint32_t)TG_S2DSP_TX_SLOT1_BASE)
#else
#define S2_TX_SLOT0         0x73100000u
#define S2_TX_SLOT1         0x7311e000u
#endif
#define S2_TXDFE_WIN_MIN    0x73100000u
#define S2_TXDFE_WIN_END    0x731ffff8u

typedef struct {
    uint32_t tx_buf_base;
    uint32_t tx_buf_max_bytes;
    uint32_t dwt_now;
    uint32_t ap_tick;
    uint32_t bb_now;           /* 122.88 MHz BB timer 0x52000028 ([31:20]=sf, [19:0]=tick) */
    uint32_t bb_cycle;         /* 122.88 MHz BB cycle 0x5200002c */
    uint32_t band4_tx_gain[4]; /* lowest-power 4 Band 4 TX gain codes (0x80..0x82) */
    uint32_t staged_samples;
} s2_tx_info;

/* Query our volatile AP bridge on 2ca3:1020 interface 10 (usb0bulk10). */
int s2_bridge_read_shm(uint32_t addr, void *out, size_t len, int timeout_ms);
int s2_bridge_write_shm(uint32_t addr, const void *data, size_t len, int timeout_ms);
int s2_bridge_tune_5g(uint32_t freq_mhz, uint32_t bw_code, s2_rx_stats *out, int timeout_ms);
int s2_bridge_capture_iq(uint32_t ant_mask, void *out, size_t len, size_t *out_got, int timeout_ms);
/* Our own DSP image: stage loader + sections and arm the swap (done in the next ring stream, once the search is held) */
int s2_bridge_dsp_image(const uint8_t *boot, size_t boot_len, const uint8_t *image, size_t image_len);
int s2_bridge_dsp_status(uint32_t out[16], int timeout_ms);
/* The code words' tables for our DSP image (fpvos_rx_maps()). Returns where it finds them, 0 on error. */
uint32_t s2_bridge_dsp_maps(const uint32_t *maps, size_t words);
void s2_dsp_image_report(void);
int s2_bridge_tx_info(s2_tx_info *out, int timeout_ms);
int s2_bridge_tx_stage(const void *iq_ci16, size_t n_samples, int timeout_ms);

#define S2_STREAM_F_DDC      0x800u      /* with RING: our DSP image resamples to 5.6 MS/s (S2_FIQ_DDC_BYTES). A slot it has
                                          * missed still comes as raw samples */
#define S2_FIQ_MAGIC         0x31514946u /* 'FIQ1' */
#define S2_L1C_STAT_MAGIC    0x43314c46u /* 'FL1C' */
/* Added to the antenna of a stream: */
#define S2_STREAM_F_RING     0x100u      /* take the samples from the radio's IQ dump ring (6 ms), not the L1C's copy */
#define S2_STREAM_F_HOLD     0x200u      /* with it: stop the stock search, which pauses the receiver for 8 ms at a time */
#define S2_STREAM_F_BOTH     0x1000u     /* with RING and DDC, once our DSP image runs: antennas 0 and 1 combined (16-bit);
                                          * the antenna is then the one for samples as they are */
#define S2_STREAM_F_QUAD     0x2000u     /* with RING and DDC, once our DSP image runs: all 4 antennas combined (native 4x8-bit) */
#define S2_STREAM_F_CAL      0x400u      /* bench: header words 8..15 compare the ring with the L1C's copy */
#define S2_FIQ_SLOT_BYTES    65536u      /* 64 B hdr + 61,440 B IQ + pad + seq_tail @ 0xfffc */
#define S2_FIQ_PAYLOAD_BYTES 61440u      /* 15,360 complex int16 = 1.000 ms @ 15.36 MS/s */
#define S2_FIQ_BINS_BYTES    22528u      /* payload of a slot with symbols our DSP image has transformed: up to 11 x 512 bins */
#define S2_FIQ_BINS_OFF      (64u + S2_FIQ_BINS_BYTES) /* 4 words: symbol 0's window (samples, signed), first symbol |
                                                        * count << 8 | burst << 16, the carrier offset in the DSP's table
                                                        * (fpvos_track.h), S2_FIQ_TRACK_* */
#define S2_FIQ_WORDS_BYTES   ((uint32_t)FPVOS_WORDS_END) /* payload of a slot with what the DSP found in the symbols: numbers, data bits */
#define S2_FIQ_WORDS_OFF     (64u + S2_FIQ_WORDS_BYTES)  /* the same 4 words */
#define S2_FIQ_TRACK_REPLIES 0x80000000u /* the bridge times the replies; below: bursts it has followed */
#define S2_FIQ_SEEK_BYTES    256u        /* payload while the modem looks for the air unit: FPVOS_SEEK_* (fpvos_search.h) */
/* On USB such a slot is short: up to these words, then the telemetry and the last word */
#define S2_WIRE_WORDS        3072u
#define S2_WIRE_WORDS_TLM    2752u
#define S2_WIRE_TLM_BYTES    128u
#define S2_FIQ_RAW2_BYTES    44800u      /* payload of a slot at 11.2 MS/s: the radio's rate once our DSP image runs */
#define S2_FIQ_DDC_BYTES     22400u      /* payload of a slot our DSP image has resampled (ar8030_slot_ddc) */
#define S2_FIQ_MAX_FRAMES    4096u       /* max continuous frames per CMD_STREAM_FIQ call */

typedef struct {
    uint32_t magic;
    uint32_t ipc_calls;
    uint32_t c44b_calls;
    uint32_t iq_frames;
    uint32_t last_seq;
    uint32_t last_bb28;
    uint32_t last_msg_id;
    uint32_t last_src;
    uint32_t last_banks[4];
    uint32_t last_ant;
    uint32_t bad_banks;
    uint32_t rfc_calls;
    uint32_t rfc_idle_slots;
    uint32_t rfc_splices_ok;
    uint32_t rfc_splices_err;
    uint32_t rfc_last_bb28;
    uint32_t rfc_last_dcnt;
    uint32_t rfc_sample[6];
    uint32_t rxdfe_calls;
    uint32_t rxdfe_cfg0;
    uint32_t rxdfe_desc1c;
    uint32_t rxdfe_forced;
    uint32_t ap_tx_ok;
    uint32_t ap_tx_err;
} s2_l1c_stat;

typedef struct {
    uint32_t status;
    uint32_t exec_bb28;
    uint32_t rfc_calls;
    uint32_t rfc_idle_slots;
    uint32_t rfc_splices_ok;
    uint32_t rfc_splices_err;
} s2_rfc_splice_res;

typedef int (*s2_fiq_slot_cb)(const uint8_t slot[S2_FIQ_SLOT_BYTES], void *ctx);

int s2_bridge_l1c_stat(s2_l1c_stat *out, int timeout_ms);
/* Submit a one-shot slot-synchronous RFC timed-sequencer SPI program via L1C's RFC hook.
 * `target_sf`: 0 = fire on next idle 1 ms slot; `0x80000000 | sf` = fire on exact bb28 subframe. */
int s2_bridge_rfc_splice(uint32_t target_sf,
                         const uint32_t *spi_words, size_t spi_cnt,
                         const uint32_t *desc_words, size_t desc_cnt,
                         s2_rfc_splice_res *out, int timeout_ms);
/* Same as s2_bridge_rfc_splice, plus optional synchronized 144 B (36-word) TXDFE CFG submission. */
int s2_bridge_rfc_txdfe_splice(uint32_t target_sf,
                               const uint32_t *spi_words, size_t spi_cnt,
                               const uint32_t *desc_words, size_t desc_cnt,
                               const uint32_t txdfe_desc[36], /* NULL = RFC-only */
                               s2_rfc_splice_res *out, int timeout_ms);
/* Stream `n_frames` (1..S2_FIQ_MAX_FRAMES) consecutive 1.000 ms FIQ1 slots over async USB3,
 * invoking `cb(slot, ctx)` for each complete 65,536-byte slot as it arrives.
 * Returning nonzero from `cb` or setting `*stop != 0` aborts early. Returns 0 if all
 * `n_frames` were delivered cleanly. */
int s2_bridge_stream_fiq_cb(uint32_t ant_select, uint32_t n_frames,
                            s2_fiq_slot_cb cb, void *ctx,
                            const volatile int *stop,
                            uint32_t *out_frames, int timeout_ms);
/* Convenience wrapper collecting `n_frames` slots into a contiguous buffer. */
int s2_bridge_stream_fiq(uint32_t ant_select, uint32_t n_frames,
                         uint8_t *out_buf, size_t out_cap,
                         uint32_t *out_frames, int timeout_ms);

/* ---- Autonomous L1C one-reply-per-cycle TX scheduler (include/fpvos_tx_sched.h) ---- */
#define S2_SCHED_F_LIVE      0x1u /* TXDFE + AFE_TX per fire (program must pass the AP gain/RX-restore gate) */
#define S2_SCHED_F_WAIT      0x2u /* L1C patches desc_words[2..3] with the computed wait */
#define S2_SLOT_FREE         0u
#define S2_SLOT_READY        1u
#define S2_SLOT_PLAYING      2u
#define S2_FIQ_TLM_OFF       61504u /* 16 scheduler telemetry words inside each CMD_STREAM_DUPLEX slot */
#define S2_FIQ_RXGAIN_OFF    61600u /* 2 words, antennas 0 and 1: 0 = never set, else 1<<31 | 2 dB steps down<<24 | bus errors<<16 | table index<<8 | gain byte */
#define S2_FIQ_COMB_OFF      61608u /* 1 word: 0 = one antenna, else how much of 0 and (<<16) of 1 was in the last burst's sum; 2^15 = 1 */
#define S2_FIQ_SAY_OFF       61612u /* 1 word: FPVOS_SAY_REPORT */
#define S2_FIQ_RXGAIN2_OFF   61616u /* 2 words, antennas 2 and 3 (same format as S2_FIQ_RXGAIN_OFF) */
#define S2_FIQ_COMB2_OFF     61624u /* 1 word: how much of ant 2 and (<<16) of ant 3 was in the last burst's sum; 2^15 = 1 */
#define S2_FIQ_COMB_EXCL_OFF 61628u /* 1 word: 4-bit clipping-excluded antenna mask */
#define S2_FIQ_DXPROF_OFF    61568u /* 8 AP duplex profiling words (empty DEV_READs, idle ms, frames) */
#define S2_DUPLEX_MAX_FRAMES 65535u
#define S2_DUPLEX_MAX_CHUNK  16384u

typedef struct {
    uint32_t        flags;          /* S2_SCHED_F_* */
    uint32_t        period_q8;      /* TDD cycle in Q8 122.88 MHz ticks */
    uint32_t        lat_total;      /* RFC start latency + AR8030_S2_PRE_SLOT_ADVANCE (ticks) */
    uint32_t        burst_ticks;    /* TX-on -> burst end (ticks), <= 2.0 ms */
    const uint32_t *spi_words;
    size_t          spi_cnt;        /* 2..64 (16-bit SPI or 32-bit RFFE FIFO words) */
    const uint32_t *desc_words;
    size_t          desc_cnt;       /* 5..32; with F_WAIT desc_words[2..3] are WAIT words */
    uint32_t        slot_addr[2];   /* S2_TX_SLOT0/1 */
    uint32_t        slot_nsamp[2];  /* multiple of 1024, <= S2_TX_MAX_SAMPLES */
    const uint32_t *txdfe[2];       /* LIVE: 36-word TXDFE desc per slot (ar8030_s2_build_txdfe_desc) */
} s2_sched_cfg;

typedef struct {
    uint32_t cur_gen, next_tx, next_frac, consume_seq;
    uint32_t fires, misses, late;
    uint32_t last_bb28, last_wait, last_slot;
    uint32_t hb_seen, hb_age, wd_trips, done;
    uint32_t enabled;
    uint32_t slot_state[2];
    uint32_t slot_seq_lo[2];        /* low 14 / 10 bits of each slot's seq */
    /* only from s2_bridge_sched_* (not from streamed slots): */
    uint32_t duplex_writes, duplex_rejects, txdfe_hold, heartbeat;
} s2_sched_tlm;

int s2_bridge_sched_config(const s2_sched_cfg *cfg, s2_sched_tlm *out, int timeout_ms);
/* Enable: next fire at on-air linear tick anchor_tx (+frac/256), first reply sequence first_seq. */
int s2_bridge_sched_start(uint32_t anchor_tx, uint32_t anchor_frac, uint32_t first_seq,
                          s2_sched_tlm *out, int timeout_ms);
int s2_bridge_sched_stop(s2_sched_tlm *out, int timeout_ms);
int s2_bridge_sched_ready(uint32_t slot, uint32_t seq, s2_sched_tlm *out, int timeout_ms);
/* Write IQ into a configured TX slot (any length, chunked; slot must not be PLAYING). */
int s2_bridge_tx_stage_at(uint32_t addr, const void *data, size_t len, int timeout_ms);
/* Parse the telemetry the AP stamps into each CMD_STREAM_DUPLEX slot. */
/* A slot without the unused part of a resampled one */
void s2_fiq_slot_copy(uint8_t dst[S2_FIQ_SLOT_BYTES], const uint8_t src[S2_FIQ_SLOT_BYTES]);
void s2_sched_tlm_from_slot(const uint8_t slot[S2_FIQ_SLOT_BYTES], s2_sched_tlm *out);

#define S2_DUPLEX_OP_WRITE   1u /* a0 = slot addr, a1 = len (<= S2_DUPLEX_MAX_CHUNK), data */
#define S2_DUPLEX_OP_READY   2u /* a0 = slot (0/1), a1 = seq */
#define S2_DUPLEX_OP_SAY     9u /* what the modem's replies say: fpvos_reply_loop.h */
#define S2_DUPLEX_OP_HB      3u /* keep the L1C heartbeat watchdog fed (send >= every 50 ms) */
#define S2_DUPLEX_OP_ANCHOR  4u /* a0 = anchor_tx, a1 = anchor_frac */
#define S2_DUPLEX_OP_RXGAIN  6u /* a1 = S2_RXGAIN_AUTO: the bridge controls antennas 0 and 1 (fpvos_rx_gain.h); else (bench) so many 2 dB steps down */
#define S2_RXGAIN_AUTO       0xffffffffu
#define S2_DUPLEX_OP_TURN    7u /* a1 = len: what the DSP is to do and its table (FPVOS_ORDER_*) */
#define S2_DUPLEX_OP_BINS    8u /* a0 = block, a1 = where in it symbol 0's window lies (samples / 4096, signed); a0 = 0: samples */
#define S2_DUPLEX_OP_END     5u /* sent by s2_bridge_stream_duplex on stop: AP leaves the stream */

typedef struct {
    uint32_t    op, a0, a1;
    const void *data;   /* OP_WRITE payload; copied before the callback's next invocation */
    size_t      len;
} s2_duplex_pkt;

/* Return 1 with *pkt filled to send one host packet now, 0 if nothing to send. */
typedef int (*s2_duplex_pull_cb)(void *ctx, s2_duplex_pkt *pkt);

/* Like s2_bridge_stream_fiq_cb (n_frames <= S2_DUPLEX_MAX_FRAMES), while sending host packets
 * from `pull` on bulk-OUT (one in flight at a time) for the AP to apply between frames. */
int s2_bridge_stream_duplex(uint32_t ant_select, uint32_t n_frames,
                            s2_fiq_slot_cb cb, void *ctx,
                            s2_duplex_pull_cb pull, void *pull_ctx,
                            const volatile int *stop,
                            uint32_t *out_frames, int timeout_ms);

/* Build a 32-byte CEVA-XC record header + payload + 32-byte zero terminator into `out`.
 * Returns total bytes written, or negative on error. */
int s2_dsp_record_build(uint32_t type, uint32_t dst_addr,
                        const uint8_t *payload, size_t payload_len,
                        uint8_t *out, size_t out_cap);

/* Locate the byte offset of the 32-byte zero terminator in a CEVA-XC record chain image.
 * Returns offset (>= 0) on success, negative if malformed or unterminated. */
int s2_dsp_chain_find_end(const uint8_t *chain, size_t chain_len, int *out_records);

/* Stop dji_sdrs_agent, reset Sparrow2, stage stock firmware + volatile plan, and start.
 * Refuses to patch if expected fw 01.00.1600 words do not match. Returns 0 on success. */
int s2_radio_load_volatile(const s2_load_plan *plan, const volatile int *stop_flag);

/* Reset Sparrow2 and restart DJI's stock dji_sdrs_agent (restores stock O4).
 * wait != 0 waits for the stock 2ca3:1020 USB device to re-enumerate. */
int s2_radio_stock(int wait);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_S2_LOADER_H */
