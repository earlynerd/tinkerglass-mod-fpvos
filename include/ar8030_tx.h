/*
 * ar8030_tx.h — Sparrow2 122.88 MHz TDD rhythm tracker & direct uplink TX synthesizer.
 *
 * Host and DSP primitives (see docs/architecture.md):
 *   1. Multi-burst OLS rhythm tracker regressing (t_0, T_cycle) against Sparrow2's
 *      122.88 MHz hardware tick clock (with 32-bit wrap unwrapping, missed-burst
 *      bridging, outlier rejection, and deterministic RFC pre-slot / UL TX timing).
 *   2. Burst onset detection from CEVA-XC DSP OP 3 64-byte
 *      reduced energy blocks or fine 5.6 / 2.8 MS/s CP sync offsets.
 *   3. Direct 5 MHz (96/35, -480,062.5 Hz) and 2.5 MHz bind (192/35, -240,000 Hz)
 *      uplink baseband synthesizer to Sparrow2's native 15.36 MS/s DAC rate, plus
 *      pre-conjugated Q15 NCO table generation for CEVA-XC DSP OP 2.
 *   4. Open8030 DEV pairing/keep-alive packet -> WiMAX QC-LDPC -> 14x216 uplink
 *      frame encoder & matching reference demodulator for closed-loop testing.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_AR8030_TX_H
#define FPVOS_AR8030_TX_H

#include <stddef.h>
#include <stdint.h>

#include "ar8030_dsp_rx.h"
#include "open8030_mac.h"

#ifdef __cplusplus
extern "C" {
#endif

#define AR8030_RHYTHM_WINDOW          32
#define AR8030_S2_TICK_HZ             122880000.0
#define AR8030_S2_TICKS_PER_US        122.88
#define AR8030_S2_TICKS_PER_15M36     8u
#define AR8030_TDD_CYCLE_5M_US        5633.9
#define AR8030_UL_OFFSET_5M_US        3298.0
#define AR8030_UL_BURST_5M_US         1675.0
#define AR8030_TX_NCO_5M_HZ           (-480062.5)
#define AR8030_TX_NCO_2M5_HZ          (-240000.0)

/* Hardware turnaround margins on Sparrow2 (za530_pro, 122.88 MHz ticks). */
#define AR8030_S2_PRE_SLOT_ADVANCE    5280u   /* 42.97 us (RFC type=9 RF switch) */
#define AR8030_S2_PRE_SLOT_DUR        2208u   /* 17.97 us */
#define AR8030_S2_TXDFE_ADVANCE       3348u   /* 27.25 us */
#define AR8030_S2_MIN_TURNAROUND      2458u   /* 20.00 us */
#define AR8030_S2_MAX_TX_BURST_US     2000.0  /* safety cap: <= 2.0 ms in 5 MHz */
#define AR8030_S2_MAX_TX_BURST_TICKS  245760u /* 2.000 ms @ 122.88 MHz */

/* Sparrow2 122.88 MHz baseband timer (0x52000028): [31:20]=sf(0..1023), [19:0]=tick(0..122879). */
#define AR8030_BB28_TICKS_PER_SF      122880u
#define AR8030_BB28_SF_MOD            1024u
#define AR8030_BB28_PERIOD_TICKS      (AR8030_BB28_SF_MOD * AR8030_BB28_TICKS_PER_SF)

/* Band-4 5.8 GHz TX gain clamp: RFIC bank-0 TX gain register 0x17 (ch0) / 0x3f (ch1) codes.
 * The live Band-4 TX table (rf_nvram + 0x914 + 4 * 0x13c = 0x73003604, idx = 70 - P[0.5 dB])
 * ends with codes 0x15..0x00 (PA state 1, ~+5.5..+0.5 dBm) and 0x14..0x04 (PA state 2, 0..-4 dBm);
 * its high-power part (PA state 0, idx 0..58) starts at 0x41. The bench clamp stays below that.
 * (0x25/0x2d with the 0x16..0x80 table at rf_nvram + 0x354 are the RX gain, not TX.) */
#define AR8030_S2_TX_GAIN_SAFE_MIN    0x00u
#define AR8030_S2_TX_GAIN_SAFE_MAX    0x15u
#define AR8030_S2_RFC_MAX_SPI_WORDS   64u
#define AR8030_S2_RFC_MAX_DESC_WORDS  32u

/* RFC TX program layout CONTRACT (shared with dsp/m7/l1c/txdfe.c, which may re-patch the
 * wait at fire time):
 *   desc_words[0..1]  stock slot header (0x383c0028, 0x00000027)
 *   desc_words[2..5]  four leading WAIT words, 0x0000NNNN, each 1..0xffff ticks
 *                     (AR8030_S2_RFC_WAIT_IDX, AR8030_S2_RFC_WAIT_WORDS); their sum is the
 *                     delay from RFC program start to the TX-on SPI burst (pre-slot)
 *   desc_words[6..]   TX-on SPI, TXDFE start strobe + gate ON, burst waits, TXDFE stop,
 *                     gate OFF, unconditional RX-restore SPI, stock tail
 * Timing model (122.88 MHz ticks, linear bb28 = sf * 122880 + tick):
 *   on_air_ul = sf_start(splice_sf) + latency + wait + AR8030_S2_PRE_SLOT_ADVANCE
 * where latency (AR8030_S2_RFC_START_LATENCY_TICKS, contract.json
 * s2dsp.rfc_start_latency_ticks) is the measured RFC program start vs the subframe boundary
 * plus any residual of the fixed TX-on -> on-air pipeline (TXDFE_ADVANCE is inside the
 * program and folded into this calibration). Measure it with `fpvos_view tx-cal`. */
#define AR8030_S2_RFC_WAIT_IDX        2u
#define AR8030_S2_RFC_WAIT_WORDS      4u
#define AR8030_S2_RFC_WAIT_MIN        4u                /* 1 + 1 + 1 + 1 tick */
#define AR8030_S2_RFC_WAIT_MAX        (4u * 0xffffu)    /* 262,140 ticks > 2 subframes (bridges any isolated non-idle slot) */

#if defined(__has_include)
#if __has_include("tg_fpvos_contract.h")
#include "tg_fpvos_contract.h"
#endif
#endif
#ifdef TG_S2DSP_RFC_START_LATENCY_TICKS
#define AR8030_S2_RFC_START_LATENCY_TICKS ((int32_t)(TG_S2DSP_RFC_START_LATENCY_TICKS))
#else
#define AR8030_S2_RFC_START_LATENCY_TICKS ((int32_t)0)
#endif
/* RFC SPI master of the RFIC that carries 5.8 GHz TX (board profile B; paired with TXDFE/AFE_TX lane 2). */
#ifdef TG_S2DSP_RFIC_TX_5G_SPI_PORT
#define AR8030_S2_TX_5G_SPI_PORT          ((uint8_t)(TG_S2DSP_RFIC_TX_5G_SPI_PORT))
#else
#define AR8030_S2_TX_5G_SPI_PORT          1u
#endif
/* RFC SPI master of the RFIC whose two 5G RX chains are ant 0 and 1 (not the one that transmits). */
#ifdef TG_S2DSP_RFIC_RX_5G_SPI_PORT
#define AR8030_S2_RX_5G_SPI_PORT          ((uint8_t)(TG_S2DSP_RFIC_RX_5G_SPI_PORT))
#else
#define AR8030_S2_RX_5G_SPI_PORT          0u
#endif
/* The external 5.8 GHz amplifiers (GPIO bank 1) while antenna 0 transmits, and when all four antennas receive. */
#ifdef TG_S2DSP_FEM_5G_TX
#define AR8030_S2_FEM_5G_TX               ((uint8_t)(TG_S2DSP_FEM_5G_TX))
#define AR8030_S2_FEM_5G_RX               ((uint8_t)(TG_S2DSP_FEM_5G_RX))
#else
#define AR8030_S2_FEM_5G_TX               0x57u
#define AR8030_S2_FEM_5G_RX               0x4bu
#endif
/* Wait for an SPI burst to finish before one on the other port: stock leaves 281 ticks after 4 words. */
#define AR8030_S2_RFC_SPI_WORD_TICKS      72u
#ifdef TG_S2DSP_TXDFE_5G_LANE
#define AR8030_S2_TXDFE_5G_LANE           ((uint32_t)(TG_S2DSP_TXDFE_5G_LANE))
#else
#define AR8030_S2_TXDFE_5G_LANE           2u
#endif
#ifdef TG_S2DSP_TXDFE_TAIL_TICKS
#define AR8030_S2_TXDFE_TAIL_TICKS        ((uint32_t)(TG_S2DSP_TXDFE_TAIL_TICKS))
#else
#define AR8030_S2_TXDFE_TAIL_TICKS        8192u
#endif

/* TXDFE playback window: up to 25 x 1024 samples (1.6667 ms @ 15.36 MS/s), enough for a
 * full uplink reply (FPVOS_REPLY_OUT_SAMPLES). */
#define AR8030_S2_TXDFE_MAX_SYMS      25u
#define AR8030_S2_TXDFE_MAX_SAMPLES   (AR8030_S2_TXDFE_MAX_SYMS * 1024u)

typedef enum {
    AR8030_UL_MODE_5M  = 0, /* 5.6 MS/s -> 96/35 -> 15.36 MS/s, NCO -480,062.5 Hz */
    AR8030_UL_MODE_2M5 = 1, /* 2.8 MS/s -> 192/35 -> 15.36 MS/s, NCO -240,000.0 Hz */
} ar8030_ul_mode;

typedef struct {
    int64_t  k_idx;
    double   tick_rel; /* ticks relative to t_anchor */
} ar8030_rhythm_sample;

typedef struct {
    double   nominal_cycle_ticks;
    double   ul_offset_ticks;
    double   burst_dur_ticks;

    int      initialized;
    uint32_t last_tick32;
    int64_t  last_tick64;
    int64_t  t_anchor;
    int64_t  last_k;

    /* Regressed linear model: tick64(k) = t_anchor + intercept + cycle_ticks * k */
    double   intercept;
    double   cycle_ticks;
    double   rms_us;
    double   last_err_us;
    int      locked;
    int      outliers_consec;
    uint32_t accepted;
    uint32_t rejected;

    ar8030_rhythm_sample ring[AR8030_RHYTHM_WINDOW];
    int      ring_count;
    int      ring_head;
} ar8030_rhythm_tracker;

typedef struct {
    int64_t  cycle_k;
    int64_t  dl_tick64;
    int64_t  pre_slot_tick64;
    int64_t  txdfe_tick64;
    int64_t  ul_tick64;
    int64_t  tx_off_tick64;
    uint32_t dl_tick32;
    uint32_t pre_slot_tick32;
    uint32_t txdfe_tick32;
    uint32_t ul_tick32;
    uint32_t tx_off_tick32;
    uint32_t dl_bb28;
    uint32_t pre_slot_bb28;
    uint32_t txdfe_bb28;
    uint32_t ul_bb28;
    uint32_t tx_off_bb28;
} ar8030_ul_slot;

typedef struct {
    uint8_t  fem_bank1_en;     /* nonzero: emit RFC GPIO_BANK 1 (0x5200c814, 5.8G FEM) TX-on & unconditional RX-restore */
    uint8_t  fem_bank1_tx;     /* Bank 1 byte for TX (e.g. G3 Ch0 PA TX = 0x57, keeping Ch1/RX2/3 in RX) */
    uint8_t  fem_bank1_rx;     /* Bank 1 byte for RX restore (e.g. G3 all-RX = 0x4b) */
    uint8_t  fem_bank2_en;     /* nonzero: emit RFC GPIO_BANK 2 (0x5200c818, antenna/aux switch) TX & restore writes */
    uint8_t  fem_bank2_tx;     /* Bank 2 byte during TX */
    uint8_t  fem_bank2_rx;     /* Bank 2 byte restored after TX (G3 idle: 0x02) */
    uint8_t  rx_off;           /* nonzero: 5G RX chain of the transmitting RFIC (ant 2/3) off before TX (0x2000/0x2800),
                                * restore 0x2001,0x217d,0x217c after; ant 0/1 stay on. 1 = the chains that transmit, 2 = both */
    uint8_t  rx_mute;          /* nonzero: both 5G RX chains of the other RFIC (ant 0/1) off during the burst, as stock does
                                * for its own TX (s2-docs 07), to avoid the DC steps in the 1 ms after our reply. Off right
                                * after the TXDFE start strobe (the start time stays), on again after TX off */
    uint8_t  tx_off_first;     /* nonzero (the N3): TX off over SPI, wait AR8030_S2_RFC_SPI_WORD_TICKS a word, and only then
                                * the front-end pins back to RX, as DJI's N3 L1C orders it. 0: pins first, then TX off */
} ar8030_s2_rfc_tx_fe_opts;

typedef struct {
    uint32_t spi_words[AR8030_S2_RFC_MAX_SPI_WORDS]; /* RFC FIFO words: 16-bit SPI words */
    uint32_t desc_words[AR8030_S2_RFC_MAX_DESC_WORDS];
    uint16_t spi_count;
    uint16_t desc_count;
    uint32_t burst_ticks;
    uint8_t  spi_port;
    uint8_t  chain_mask;
    uint8_t  gain_code;
} ar8030_s2_rfc_tx_prog;

/* Initialize rhythm tracker for given nominal TDD cycle, DL->UL offset, and UL burst duration (us).
 * Pass 0 for any parameter to use 5 MHz defaults (5633.9 us, 3298.0 us, 1675.0 us). */
void ar8030_rhythm_init(ar8030_rhythm_tracker *rt,
                        double nominal_cycle_us,
                        double ul_offset_us,
                        double ul_burst_us);

/* Feed a burst onset observation using a 32-bit wrapping Sparrow2 122.88 MHz tick timestamp.
 * Returns 1 if accepted into the regression, 0 if rejected as outlier, -1 on invalid args. */
int ar8030_rhythm_observe_u32(ar8030_rhythm_tracker *rt, uint32_t tick32);

/* Feed a burst onset observation using a monotonic 64-bit Sparrow2 122.88 MHz tick timestamp.
 * Returns 1 if accepted, 0 if rejected as outlier, -1 on invalid args. */
int ar8030_rhythm_observe_u64(ar8030_rhythm_tracker *rt, int64_t tick64);

/* Predict the earliest future UL TX slot whose RFC pre-slot starts at least `min_lead_ticks`
 * after `now_tick64`. Requires `rt->locked != 0`. Returns 0 on success, negative if unlocked/invalid. */
int ar8030_rhythm_next_ul(const ar8030_rhythm_tracker *rt,
                          int64_t now_tick64,
                          uint32_t min_lead_ticks,
                          ar8030_ul_slot *out);

/* Predict next UL slot given a 32-bit wrapping hardware tick `now_tick32` (unwrapped against last_tick). */
int ar8030_rhythm_next_ul_u32(const ar8030_rhythm_tracker *rt,
                              uint32_t now_tick32,
                              uint32_t min_lead_ticks,
                              ar8030_ul_slot *out);

/* Convert Sparrow2 122.88 MHz hardware timer 0x52000028 ([31:20]=sf, [19:0]=tick) <-> linear ticks. */
uint32_t ar8030_bb28_to_ticks(uint32_t bb28);
uint32_t ar8030_ticks_to_bb28(int64_t ticks);
int32_t  ar8030_bb28_diff_ticks(uint32_t newer_bb28, uint32_t older_bb28);
/* The baseband timer wraps every 1.024 s. Unwrap linear tick `lin` to the 64-bit instant congruent to it
 * that is nearest to ref_tick64 + elapsed_ticks (elapsed measured on another clock, good to +-0.5 s). */
int64_t  ar8030_unwrap_lin(uint32_t lin, int64_t ref_tick64, int64_t elapsed_ticks);

/* Feed a burst onset or predict next UL directly using Sparrow2's 0x52000028 baseband timer. */
int ar8030_rhythm_observe_bb28(ar8030_rhythm_tracker *rt, uint32_t bb28);
int ar8030_rhythm_next_ul_bb28(const ar8030_rhythm_tracker *rt,
                               uint32_t now_bb28,
                               uint32_t min_lead_ticks,
                               ar8030_ul_slot *out);

/* Clean-room Band-4 5.8 GHz RFIC TX-on, unconditional TX-off, and RFC timed-sequencer slot program
 * builders. TX on (stock L1C 0x12b28 gain + 0x13304 enable): 0x17/0x3f gain, then
 * 0x16/0x3e = 0x0f, 0x10/0x38 = 0x07, 0x16/0x3e = 0x6b. TX off: 0x10/0x38 = 0x00, 0x16/0x3e = 0x0f
 * (RX-only idle state). RX registers (0x20/0x21/0x25, 0x28/0x29/0x2d) are not written, except for
 * chain off/on with rx_off or rx_mute.
 * Enforces the TX gain clamp (AR8030_S2_TX_GAIN_SAFE_MIN..MAX) and <= 2.000 ms duration. */
int      ar8030_s2_tx_gain_is_safe(uint8_t gain_code);
size_t   ar8030_s2_build_tx_on_spi(uint8_t chain_mask, uint8_t gain_code, uint8_t tx_lpf_code,
                                   uint16_t *out_words, size_t max_words);
size_t   ar8030_s2_build_tx_off_spi(uint16_t *out_words, size_t max_words);
int      ar8030_s2_build_rfc_tx_prog_ex(uint8_t spi_port, uint8_t chain_mask,
                                        uint8_t gain_code, uint8_t tx_lpf_code,
                                        uint32_t burst_ticks,
                                        const ar8030_s2_rfc_tx_fe_opts *fe,
                                        ar8030_s2_rfc_tx_prog *out);
int      ar8030_s2_build_rfc_tx_prog(uint8_t spi_port, uint8_t chain_mask,
                                     uint8_t gain_code, uint8_t tx_lpf_code,
                                     uint32_t burst_ticks, ar8030_s2_rfc_tx_prog *out);

/* Split a pre-slot delay into the four leading RFC WAIT words (each 1..0xffff).
 * Returns 0, or -1 if wait_ticks is outside AR8030_S2_RFC_WAIT_MIN..AR8030_S2_RFC_WAIT_MAX. */
int    ar8030_s2_rfc_split_wait(uint32_t wait_ticks, uint32_t out_words[AR8030_S2_RFC_WAIT_WORDS]);
/* Patch desc_words[AR8030_S2_RFC_WAIT_IDX..+3] of a built program. Returns 0 or -1. */
int    ar8030_s2_rfc_set_wait(ar8030_s2_rfc_tx_prog *prog, uint32_t wait_ticks);

typedef struct {
    uint32_t splice_sf;      /* subframe whose idle RFC slot carries the program (0..1023) */
    uint32_t target_sf;      /* 0x80000000 | splice_sf, for s2_bridge_rfc_*splice / L1C */
    uint32_t wait_ticks;     /* value for ar8030_s2_rfc_set_wait */
    uint32_t prog_start_bb28;/* expected RFC program start (sf boundary + latency) */
    uint32_t pre_slot_bb28;  /* expected TX-on SPI instant */
    uint32_t ul_bb28;        /* requested on-air UL start (echo) */
} ar8030_s2_rfc_timing;

/* Given the requested on-air UL start (bb28 sf:tick) and the RFC start latency, choose the
 * splice subframe and the leading wait so that the burst starts exactly at ul_bb28.
 * Returns 0, or -1 on invalid bb28 (tick >= 122880). */
int    ar8030_s2_rfc_timing_for_ul(uint32_t ul_bb28, int32_t latency_ticks,
                                   ar8030_s2_rfc_timing *out);
/* Same model, for a program that actually fires in `fire_sf` (e.g. L1C fired one subframe
 * late under its 'diff <= 1' rule): wait needed from that subframe's boundary.
 * Returns 0, or -1 if ul_bb28 is no longer reachable from fire_sf (wait out of range). */
int    ar8030_s2_rfc_wait_in_sf(uint32_t ul_bb28, uint32_t fire_sf, int32_t latency_ticks,
                                uint32_t *wait_ticks);

/* Sparrow2 TXDFE SHARERAM DMA window (18-bit qword offset relative to 0x73100000). */
#define AR8030_S2_TXDFE_DMA_BASE      0x73100000u
#define AR8030_S2_TXDFE_DMA_MAX_END   0x731ffff8u /* TXDFE hardware DMA sees 0x73100000..0x731fffff bank only */
#define AR8030_S2_TXDFE_DESC_WORDS    36u

/* Build a clean-room 144-byte (36-word) TXDFE hardware CFG descriptor for 15.36 MS/s
 * SHARERAM IQ DMA playback (all DPD/CFR/NCO bypassed, unity gain). Rejects any buffer
 * outside 0x73100000..0x732ffff8 or > AR8030_S2_TXDFE_MAX_SAMPLES (25,600 = 1.6667 ms).
 * Returns 0 on success. */
int    ar8030_s2_build_txdfe_desc(uint32_t shareram_addr, uint32_t n_samples,
                                  uint8_t seq_tag, uint32_t desc_out[AR8030_S2_TXDFE_DESC_WORDS]);

/* Minimum safe RFC burst_ticks (between 0x3001xxxx TXDFE START and the post-burst gate wait
 * preceding 0x300001ea TXDFE STOP) for `n_samples` @ 15.36 MS/s: covers ceil(n_samples/1024)
 * padded d0 chunks + the 1-symbol d1 zero-flush descriptor + 8,192-tick (1-symbol) filter/ramp
 * drain tail so TXDFE never raises early-STOP IRQ (0x5208001c -> assert 0x400). Returns 0 on
 * out-of-range n_samples. */
uint32_t ar8030_s2_txdfe_burst_ticks(uint32_t n_samples);

/* The transmitter's own resampler (word 12): play a descriptor's samples at `rate_hz` instead of the converter's 247 MHz / 16.
 * It only goes up, so not above that. The burst then lasts ar8030_s2_txdfe_burst_ticks_at(). */
int      ar8030_s2_txdfe_rate(uint32_t desc[AR8030_S2_TXDFE_DESC_WORDS], double rate_hz);
uint32_t ar8030_s2_txdfe_burst_ticks_at(uint32_t n_samples, double rate_hz);

/* Reduce a 64-byte CEVA-XC DSP OP 3 output (16 packed complex int16 lanes)
 * into a scalar block energy sum. */
int64_t ar8030_iq_dot_block_energy(const uint32_t dot_z[16]);

/* Detect a downlink burst leading edge from block energies (e.g. DSP OP 3 IQ_DOT blocks)
 * and convert to a 64-bit Sparrow2 122.88 MHz hardware tick timestamp.
 * Returns 0 on success, negative if no burst rises cleanly above the noise floor. */
int ar8030_detect_burst_onset_ticks(int64_t cap_arm_tick64,
                                    const int64_t *block_energies,
                                    size_t n_blocks,
                                    size_t samples_per_block,
                                    double sample_rate_hz,
                                    int64_t *out_onset_tick64,
                                    double *out_onset_sample);

/* Convert a fine 5.6 MS/s (5 MHz) or 2.8 MS/s (2.5 MHz bind) CP sync symbol-0 sample offset
 * into a 64-bit Sparrow2 122.88 MHz hardware tick timestamp. */
int64_t ar8030_burst_tick_from_sym0(int64_t cap_arm_tick64, double sym0_offset, ar8030_ul_mode mode);

/* Fill default symmetric 216 uplink subcarrier indices [-108..-1, +1..+108]. */
void ar8030_ul_default_tones(int16_t tone_bins[AR8030_UL_TONES]);

/* Generate a pre-conjugated Q15 NCO table `exp(-j * 2*pi * freq_hz * n / fs_hz)` suitable
 * for CEVA-XC DSP OP 2 (where `Z = X * conj(Y) >> 15` shifts X by +freq_hz). */
void ar8030_ul_gen_nco_q15(ar8030_ci16 *nco_conj_out, size_t len, double freq_hz, double fs_hz);

/* Synthesize a complete 14-symbol uplink OFDM burst at Sparrow2's native 15.36 MS/s DAC rate:
 *   ar8030_synth_uplink_symbols() -> 96/35 (5 MHz) or 192/35 (2.5 MHz) Q15 polyphase upsample
 *   -> peak normalization to `target_peak` (e.g. 12000.0f)
 *   -> optional host NCO shift (-480,062.5 Hz for 5 MHz, -240,000.0 Hz for 2.5 MHz;
 *      set `apply_nco = 0` when offloading NCO to Sparrow2 CEVA-XC DSP OP 2).
 * Returns number of 15.36 MS/s complex int16 samples written, or 0 on error. */
size_t ar8030_ul_synth_to_15m36(const int16_t tone_bins[AR8030_UL_TONES],
                                const ar8030_cf symbols[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES],
                                ar8030_ul_mode mode,
                                float target_peak,
                                int apply_nco,
                                ar8030_ci16 *out,
                                size_t out_cap,
                                int16_t *out_peak);

/* Encode an Open8030 DEV pairing/keep-alive report (+ optional payload) into a 0x58 MAC packet,
 * WiMAX QC-LDPC encode to 2304 bits, and map onto 14x216 BPSK uplink OFDM tones (symbol 0 =
 * known BPSK reference pilot; symbols 1..13 = 2304 coded bits + 504 known pilot/pad tones).
 * Returns MAC wire length (>0) on success, negative on error. */
int ar8030_ul_build_dev_frame(uint8_t seq,
                              const open8030_dev_report *report,
                              uint8_t payload_port,
                              const uint8_t *payload,
                              size_t payload_len,
                              ar8030_cf symbols_out[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES]);

/* Reference demodulator matching ar8030_ul_build_dev_frame(): resolves +/-1 phase from symbol 0
 * pilot reference, extracts soft LLRs for the 2304-bit WiMAX QC-LDPC codeword, decodes, and
 * parses the embedded 0x58 Open8030 MAC packet. Returns 0 on valid LDPC + MAC decode. */
int ar8030_ul_demod_dev_frame(const ar8030_cf symbols_in[AR8030_UL_DATA_SYMBOLS * AR8030_UL_TONES],
                              uint8_t raw_mac_out[AR8030_LDPC_K / 8],
                              open8030_mac_packet *pkt_out,
                              int *ldpc_flips_out);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR8030_TX_H */
