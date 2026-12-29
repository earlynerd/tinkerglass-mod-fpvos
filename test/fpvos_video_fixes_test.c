/*
 * fpvos_video_fixes_test.c — Host unit tests for the four fpvOS video fixes:
 *   1. Burst energy onset timing (preamble + 3 header symbols) in 5 MHz and 2.5 MHz modes.
 *   2. Video routing to on_au, FE A5 routing to OSD/telemetry, MAC routing, and dropping what is sent again.
 *   3. Every rate, told apart by the burst itself, and a burst whose beginning is missing.
 * The bursts are complete: checksums, scrambling, error correction, interleaving.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ar8030_dsp_rx.h"
#include "ar8030_osd.h"
#include "ar8030_phy.h"
#include "ar8030_stream.h"
#include "fpvos_rx.h"
#include "open8030_mac.h"

#define TEST_PI 3.14159265358979323846

enum { D = AR8030_WIDE_DATA_TONES, L = AR8030_LDPC_N, NO_DATA = -2 };

/* The parity bits of a code word: the sum of all rows' checks gives the first block of them, each row then the next one. */
static void encode_word(ar8030_ldpc_rate code, uint8_t word[L]) {
    static uint8_t sum[AR8030_LDPC_CHECKS];
    const int checks = ar8030_ldpc_checks(code), data = L - checks, Z = AR8030_LDPC_Z;
    memset(word + data, 0, (size_t)checks);
    (void)ar8030_ldpc_syndrome_at(code, word, NULL, sum);
    const int turn = code == AR8030_LDPC_R34 ? 80 : 0; /* of the one of its three uses that the other two do not cancel */
    for (int i = 0; i < checks; i++) word[data + (i + turn) % Z] ^= sum[i];
    for (int r = 0; r < checks / Z - 1; r++) {
        (void)ar8030_ldpc_syndrome_at(code, word, NULL, sum);
        memcpy(word + data + (r + 1) * Z, sum + r * Z, (size_t)Z);
    }
    assert(ar8030_ldpc_syndrome_at(code, word, NULL, NULL) == 0);
}

/* A MAC packet as one of a burst's two blocks: the bits on air, a byte each, by tone (the 4 or 6 of a QAM tone in a row). */
static void encode_block(int mcs, int blk, const uint8_t *packet, size_t len, uint8_t air[12 * D * 6]) {
    static uint16_t tones[AR8030_DL_DATA_SYMBOLS * D], map[AR8030_LDPC_MAX_WORDS * L];
    static uint8_t sign[2][AR8030_DL_DATA_SYMBOLS * D], scrambler[AR8030_LDPC_MAX_WORDS * L];
    ar8030_gen_pilots_5m(NULL, NULL, tones);
    ar8030_tone_signs(tones, D, sign[0], sign[1]);
    ar8030_data_scrambler(scrambler, sizeof scrambler);
    const ar8030_ldpc_rate code = mcs == 10 ? AR8030_LDPC_R23 : mcs == 5 || mcs == 8 ? AR8030_LDPC_R34 : AR8030_LDPC_R12;
    const int words = ar8030_interleaver(mcs, map), data = L - ar8030_ldpc_checks(code), per_tone = mcs == 10 ? 6 : mcs == 6 || mcs == 8 ? 4 : mcs > 0 ? 2 : 1;
    const size_t parts = mcs == 10 ? 3u : mcs == 6 ? 2u : 1u, part = (size_t)(words * data) / 8u / parts, body = part - 7u;
    uint8_t raw[2304] = { 0 };
    assert(words > 0 && len <= parts * body);
    for (size_t k = 0u, from = 0u; k < parts; k++, from += body) { /* length and so on, contents, CRC-16 */
        uint8_t *q = raw + k * part;
        q[0] = (uint8_t)(len >> 8);
        q[1] = (uint8_t)len;
        if (from < len) memcpy(q + 5, packet + from, len - from < body ? len - from : body);
        const uint16_t crc = open8030_crc16(q, part - 2u);
        q[part - 2u] = (uint8_t)(crc >> 8);
        q[part - 1u] = (uint8_t)crc;
    }
    for (int w = 0; w < words; w++) {
        uint8_t word[L];
        for (int i = 0; i < data; i++) word[i] = (uint8_t)(raw[(w * data + i) / 8] >> (7 - (w * data + i) % 8) & 1) ^ scrambler[w * data + i];
        encode_word(code, word);
        for (int i = 0; i < L; i++) {
            const int at = map[w * L + i], bit = at % per_tone, half = D / 2;
            const uint8_t v = word[i] ^ (i < data);
            if (mcs == -1) { /* on two tones */
                const int tone = at / half * D + at % half;
                air[tone] = v ^ sign[0][blk * 12 * D + tone];
                air[tone + half] = v ^ sign[0][blk * 12 * D + tone + half];
            } else {
                air[at] = per_tone >= 4 && bit % (per_tone / 2) ? v : v ^ sign[bit > 0][blk * 12 * D + at / per_tone];
            }
        }
    }
}

/* Synthesize one complete downlink burst (1010-sample preamble + 27 OFDM symbols)
 * at 15.36 MS/s ci16. Returns number of 15.36 MS/s samples written. */
static size_t synth_dl_burst_15m(int mode_2m5,
                                 int mcs, /* NO_DATA: noise */
                                 const uint8_t *pay0, size_t len0,
                                 const uint8_t *pay1, size_t len1,
                                 int flip_hdr_marks,
                                 float global_sign,
                                 ar8030_ci16 *out_15m, size_t out_cap) {
    uint16_t pilots[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    int8_t   signs[AR8030_DL_DATA_SYMBOLS * AR8030_WIDE_PILOTS];
    uint16_t tones[AR8030_DL_DATA_SYMBOLS * D];
    ar8030_gen_pilots_5m(pilots, signs, tones);

    static uint8_t bb[2][12 * D * 6];
    const int bits_per_tone = mcs == 10 ? 6 : mcs == 6 || mcs == 8 ? 4 : mcs == 0 || mcs == -1 ? 1 : 2;
    uint32_t rng = 0x12345678u;
    for (size_t i = 0; i < sizeof bb; i++) {
        rng = rng * 1664525u + 1013904223u;
        bb[i / sizeof bb[0]][i % sizeof bb[0]] = (uint8_t)(rng >> 31);
    }
    if (mcs != NO_DATA) {
        if (pay0) encode_block(mcs, 0, pay0, len0, bb[0]);
        if (pay1) encode_block(mcs, 1, pay1, len1, bb[1]);
    }

    const size_t n_bb = (size_t)AR8030_DL_PREAMBLE_5M +
                        (size_t)AR8030_DL_SYMBOLS * (size_t)AR8030_SYM_5M;
    ar8030_cf *bb_sig = calloc(n_bb, sizeof(ar8030_cf));
    assert(bb_sig != NULL);

    /* Non-periodic unit-power preamble of length AR8030_DL_PREAMBLE_5M (1010 samples).
     * Chirp-like phase ensures zero spurious 512-sample CP correlation peaks. */
    const float pre_amp = 0.045f;
    for (size_t n = 0; n < AR8030_DL_PREAMBLE_5M; n++) {
        double ph = TEST_PI * 0.37 * (double)n * (double)n / (double)AR8030_DL_PREAMBLE_5M;
        bb_sig[n].re = pre_amp * (float)cos(ph);
        bb_sig[n].im = pre_amp * (float)sin(ph);
    }

    /* Header symbols 1..2 BPSK array (indices 0..863), pseudo-random white for low PAPR */
    float hdr_bpsk[2 * AR8030_TONES_5M];
    uint32_t hrng = 0x243f6a88u;
    for (size_t i = 0; i < 2 * AR8030_TONES_5M; i++) {
        hrng = hrng * 1664525u + 1013904223u;
        hdr_bpsk[i] = ((hrng >> 24) & 1u) ? 1.0f : -1.0f;
    }
    for (int k = 0; k < FPVOS_MARKS && mcs > 0; k++) {
        const float v = ar8030_rate_marks[k].positive >> (mcs == 3 ? 0 : mcs == 5 ? 1 : mcs == 6 ? 2 : mcs == 8 ? 3 : 4) & 1 ? 1.0f : -1.0f;
        hdr_bpsk[ar8030_rate_marks[k].at] = k < flip_hdr_marks ? -v : v;
    }

    /* Build 27 OFDM symbols in W2 coordinates */
    const float qpsk_v = (float)(1.0 / sqrt(2.0));
    const float qam16_in = (float)(1.0 / sqrt(10.0));
    const float qam16_out = (float)(3.0 / sqrt(10.0));
    for (int s = 0; s < (int)AR8030_DL_SYMBOLS; s++) {
        ar8030_cf X[AR8030_FFT_5M];
        memset(X, 0, sizeof X);
        if (s == 0) {
            uint32_t s0rng = 0x85a308d3u;
            for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
                int bin = (ar8030_tone_5m(i) + (int)AR8030_FFT_5M) & 511;
                s0rng = s0rng * 1664525u + 1013904223u;
                X[bin].re = global_sign * (((s0rng >> 24) & 1u) ? 1.0f : -1.0f);
                X[bin].im = 0.0f;
            }
        } else if (s == 1 || s == 2) {
            for (int i = 0; i < (int)AR8030_TONES_5M; i++) {
                int bin = (ar8030_tone_5m(i) + (int)AR8030_FFT_5M) & 511;
                X[bin].re = global_sign * hdr_bpsk[(s - 1) * (int)AR8030_TONES_5M + i];
                X[bin].im = 0.0f;
            }
        } else {
            int ds = s - (int)AR8030_DL_HDR_SYMBOLS;
            int h = ds / 12;
            int ds_in_h = ds % 12;
            for (int j = 0; j < AR8030_WIDE_PILOTS; j++) {
                uint16_t ti = pilots[ds * AR8030_WIDE_PILOTS + j];
                int bin = (ar8030_tone_5m((int)ti) + (int)AR8030_FFT_5M) & 511;
                X[bin].re = global_sign * (float)signs[ds * AR8030_WIDE_PILOTS + j];
                X[bin].im = 0.0f;
            }
            for (int j = 0; j < AR8030_WIDE_DATA_TONES; j++) {
                uint16_t ti = tones[ds * AR8030_WIDE_DATA_TONES + j];
                int bin = (ar8030_tone_5m((int)ti) + (int)AR8030_FFT_5M) & 511;
                const uint8_t *b = &bb[h][(ds_in_h * D + j) * bits_per_tone];
                float re, im = 0.0f;
                if (bits_per_tone == 1) {
                    re = b[0] ? 1.0f : -1.0f;
                } else if (bits_per_tone == 2) {
                    re = b[0] ? qpsk_v : -qpsk_v;
                    im = b[1] ? qpsk_v : -qpsk_v;
                } else if (bits_per_tone == 6) { /* a sign, then 7: 00, 5: 01, 3: 11, 1: 10 */
                    re = (b[0] ? 1.0f : -1.0f) * (float)(b[1] ? b[2] ? 3 : 1 : b[2] ? 5 : 7) / (float)sqrt(42.0);
                    im = (b[3] ? 1.0f : -1.0f) * (float)(b[4] ? b[5] ? 3 : 1 : b[5] ? 5 : 7) / (float)sqrt(42.0);
                } else {
                    re = (b[0] ? 1.0f : -1.0f) * (b[1] ? qam16_in : qam16_out);
                    im = (b[2] ? 1.0f : -1.0f) * (b[3] ? qam16_in : qam16_out);
                }
                X[bin].re = global_sign * re;
                X[bin].im = global_sign * im;
            }
        }
        ar8030_ifft(X, (int)AR8030_FFT_5M);
        ar8030_cf *dst = bb_sig + AR8030_DL_PREAMBLE_5M + (size_t)s * AR8030_SYM_5M;
        memcpy(dst, X + (AR8030_FFT_5M - AR8030_CP_5M), AR8030_CP_5M * sizeof(ar8030_cf));
        memcpy(dst + AR8030_CP_5M, X, AR8030_FFT_5M * sizeof(ar8030_cf));
    }

    /* Upsample to 15.36 MS/s and shift by -RX_OFFSET so fpvos_rx's NCO brings it to baseband. */
    ar8030_resampler up;
    assert(ar8030_resampler_init(&up, mode_2m5 ? 192 : 96, 35, 16) == 0);
    size_t got = ar8030_resample_cf_to_ci16(&up, bb_sig, n_bb, out_15m, out_cap, 24000.0f);
    ar8030_resampler_free(&up);
    ar8030_nco_shift_ci16(out_15m, got, mode_2m5 ? -240000.0 : -480062.5, 15.36e6);

    free(bb_sig);
    return got;
}

/* Stream a 15.36 MS/s timeline buffer into fpvos_rx in 1 ms (15,360-sample) FIQ1 slots.
 * Remember L1C stamps bb28 at the END of each 1 ms DMA slot, so slot s covers [s, s+1) ms
 * and gets bb28 = (s + 1) * 122880 ticks. */
static void push_timeline_to_rx(fpvos_rx *rx, const ar8030_ci16 *iq, size_t n_samples,
                                uint32_t *seq_io, uint32_t *slot_idx_io) {
    uint8_t slot[S2_FIQ_SLOT_BYTES];
    size_t nslots = n_samples / 15360u;
    for (size_t s = 0; s < nslots; s++) {
        (*slot_idx_io)++;
        uint32_t bb = ar8030_ticks_to_bb28((int64_t)(*slot_idx_io) * 122880);
        fpvos_rx_pack_slot(slot, (*seq_io)++, bb, 0u, iq + s * 15360u);
        assert(fpvos_rx_push_slot(rx, slot) == 0);
    }
}

/* ===================================================================================== *
 * Test 1: Burst energy onset timing (5 MHz and 2.5 MHz modes, within 10 us)
 * ===================================================================================== */
typedef struct {
    int     count;
    double  onset_us[8];
    int     mcs[8];
} burst_capture;

static void cap_on_burst(const fpvos_rx_burst_info *info, void *ctx) {
    burst_capture *c = (burst_capture *)ctx;
    if (c->count < 8) {
        c->onset_us[c->count] = (double)info->onset_tick64 / AR8030_S2_TICKS_PER_US;
        c->mcs[c->count] = info->mcs;
        c->count++;
    }
}

static void test_burst_energy_onset_mode(int mode_2m5) {
    const double onset_true_us = mode_2m5 ? 4350.0 : 3275.0;
    const size_t onset_samp = (size_t)llround(onset_true_us * 15.36);
    const size_t burst_cap = mode_2m5 ? 100000u : 55000u;
    const size_t total_slots = mode_2m5 ? 14u : 9u;
    const size_t total_samp = total_slots * 15360u;

    ar8030_ci16 *burst = calloc(burst_cap, sizeof(ar8030_ci16));
    ar8030_ci16 *tl = calloc(total_samp, sizeof(ar8030_ci16));
    assert(burst && tl);

    size_t blen = synth_dl_burst_15m(mode_2m5, NO_DATA, NULL, 0, NULL, 0, 0, 1.0f, burst, burst_cap);
    assert(blen > 20000u && onset_samp + blen + 15360u <= total_samp);
    memcpy(tl + onset_samp, burst, blen * sizeof(ar8030_ci16));

    burst_capture cap;
    memset(&cap, 0, sizeof cap);
    fpvos_rx_config cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.mode_2m5 = mode_2m5;
    cfg.on_burst = cap_on_burst;
    cfg.cb_ctx = &cap;

    fpvos_rx *rx = fpvos_rx_create(&cfg);
    assert(rx != NULL);
    uint32_t seq = 1u, slot_idx = 0u;
    push_timeline_to_rx(rx, tl, total_samp, &seq, &slot_idx);
    fpvos_rx_flush(rx);

    assert(cap.count == 1);
    double err_us = fabs(cap.onset_us[0] - onset_true_us);
    printf("fpvos_video_fixes_test: onset (%s) reported=%.2f us true=%.2f us err=%.2f us\n",
           mode_2m5 ? "2.5 MHz" : "5 MHz", cap.onset_us[0], onset_true_us, err_us);
    assert(err_us < 10.0);

    fpvos_rx_destroy(rx);
    free(burst);
    free(tl);
}

/* ===================================================================================== *
 * Test 2: Video -> on_au, FE A5 -> OSD/telemetry, all of it by MAC packets, each taken once
 * ===================================================================================== */
static size_t build_h265_record(uint8_t *dst, uint16_t pic, const uint8_t *pay, size_t pay_len) {
    dst[0] = 0x00; dst[1] = 0x00; dst[2] = 0x01;
    uint8_t *h = dst + 3;
    memset(h, 0, 48);
    h[0] = 0x80;
    uint32_t pl = (uint32_t)pay_len;
    h[4] = (uint8_t)(pl & 0xffu);
    h[5] = (uint8_t)((pl >> 8) & 0xffu);
    h[6] = (uint8_t)((pl >> 16) & 0xffu);
    h[7] = (uint8_t)((pl >> 24) & 0xffu);
    h[12] = (uint8_t)(pic & 0xffu);
    h[13] = (uint8_t)(pic >> 8);
    h[31] = 6;
    h[42] = 6;
    h[43] = 2;
    uint32_t x = 0;
    size_t full_words = pay_len & ~(size_t)3u;
    for (size_t i = 0; i < pay_len; i++) {
        unsigned shift = (i < full_words) ? (unsigned)(8u * (i & 3u)) : 0u;
        x ^= (uint32_t)pay[i] << shift;
    }
    h[44] = (uint8_t)(x & 0xffu);
    h[45] = (uint8_t)((x >> 8) & 0xffu);
    h[46] = (uint8_t)((x >> 16) & 0xffu);
    h[47] = (uint8_t)((x >> 24) & 0xffu);
    unsigned sum = 0;
    for (int i = 2; i < 42; i++) sum += h[i];
    h[1] = (uint8_t)(sum & 0xffu);
    memcpy(h + 48, pay, pay_len);
    h[48 + pay_len + 0] = 0xee;
    h[48 + pay_len + 1] = 0x29;
    h[48 + pay_len + 2] = 0x55;
    h[48 + pay_len + 3] = 0x9f;
    return 3u + 48u + pay_len + 4u;
}

static uint8_t msp_crc8(const uint8_t *buf, size_t len) {
    uint8_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= buf[i];
        for (int b = 0; b < 8; b++) {
            unsigned v2 = (unsigned)crc << 1;
            crc = (uint8_t)((crc & 0x80u) ? (v2 ^ 0xd5u) : v2);
        }
    }
    return crc;
}

typedef struct {
    int    au_count;
    int    au_keys;
    size_t au_bytes;
    int    mac_count;
    int    burst_count;
    int    last_mcs;
    int    last_syms;
    uint8_t last_seq;
} route_capture;

static void route_on_au(const uint8_t *annexb, size_t len, int is_keyframe, void *ctx) {
    route_capture *c = (route_capture *)ctx;
    (void)annexb;
    c->au_count++;
    if (is_keyframe) c->au_keys++;
    c->au_bytes += len;
}

static void route_on_mac(const open8030_mac_packet *pkt, void *ctx) {
    route_capture *c = (route_capture *)ctx;
    c->last_seq = pkt->seq;
    c->mac_count++;
}

static void route_on_burst(const fpvos_rx_burst_info *info, void *ctx) {
    route_capture *c = (route_capture *)ctx;
    c->burst_count++;
    c->last_mcs = info->mcs;
    c->last_syms = info->n_syms;
}

/* A MAC packet with `n` bytes for a port */
typedef struct {
    uint8_t bytes[512];
    size_t  len;
} packet;

static packet make_packet(uint8_t seq, uint8_t port, const uint8_t *data, size_t n) {
    packet p;
    open8030_dev_report rep;
    memset(&rep, 0, sizeof rep);
    rep.state = 2u;
    rep.slot = 1u;
    rep.rx_channel = 10u;
    const int len = open8030_encode_dev_packet(seq, &rep, port, data, n, p.bytes, sizeof p.bytes);
    assert(len >= 10);
    p.len = (size_t)len;
    return p;
}

/* `late`: so many symbols of it are missing at the beginning */
static void feed_burst(fpvos_rx *rx, int mcs, const packet *p0, const packet *p1, int flip_hdr_marks, float global_sign, int late,
                       uint32_t *seq_io, uint32_t *slot_idx_io) {
    const size_t total_samp = 7u * 15360u;
    const size_t onset_samp = 2u * 15360u;
    ar8030_ci16 *burst = calloc(55000u, sizeof(ar8030_ci16));
    ar8030_ci16 *tl = calloc(total_samp, sizeof(ar8030_ci16));
    assert(burst && tl);
    size_t blen = synth_dl_burst_15m(0, mcs, p0 ? p0->bytes : NULL, p0 ? p0->len : 0u, p1 ? p1->bytes : NULL, p1 ? p1->len : 0u,
                                     flip_hdr_marks, global_sign, burst, 55000u);
    assert(onset_samp + blen + 15360u <= total_samp);
    if (late) memset(burst, 0, (AR8030_DL_PREAMBLE_5M + (size_t)late * AR8030_SYM_5M) * 96u / 35u * sizeof *burst);
    memcpy(tl + onset_samp, burst, blen * sizeof(ar8030_ci16));
    push_timeline_to_rx(rx, tl, total_samp, seq_io, slot_idx_io);
    free(burst);
    free(tl);
}

enum { PORT_OSD = 3, PORT_VIDEO = 4 };

static void test_video_osd_mac_routing_and_dedup(void) {
    uint8_t fea5_air[48];
    memset(fea5_air, 0, sizeof fea5_air);
    fea5_air[0] = 0xfe; fea5_air[1] = 0xa5;
    uint16_t rlen = (uint16_t)(34u << 4);
    fea5_air[4] = (uint8_t)(rlen & 0xffu);
    fea5_air[5] = (uint8_t)(rlen >> 8);
    fea5_air[6] = 5;
    fea5_air[7] = 54;   /* 54 C */
    fea5_air[15] = 100; /* power = 100 */
    fea5_air[35] = 0;   /* normal power */
    fea5_air[36] = 80;  /* 20.0 dBm */

    route_capture cap;
    memset(&cap, 0, sizeof cap);
    fpvos_rx_config cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = route_on_au;
    cfg.on_mac = route_on_mac;
    cfg.on_burst = route_on_burst;
    cfg.cb_ctx = &cap;

    fpvos_rx *rx = fpvos_rx_create(&cfg);
    assert(rx != NULL);
    uint32_t seq = 1u, slot_idx = 0u;

    /* 1. Video: keyframe record (pic=1) in block 0, P-frame record (pic=2) in block 1,
     *    plus pic=3 in next burst to flush pic=1 and pic=2 out to on_au. */
    uint8_t key_nal[40];
    size_t kp = 0;
    key_nal[kp++] = 0; key_nal[kp++] = 0; key_nal[kp++] = 0; key_nal[kp++] = 1;
    key_nal[kp++] = (32u << 1); key_nal[kp++] = 1; key_nal[kp++] = 0x0c;
    key_nal[kp++] = 0; key_nal[kp++] = 0; key_nal[kp++] = 0; key_nal[kp++] = 1;
    key_nal[kp++] = (19u << 1); key_nal[kp++] = 1; key_nal[kp++] = 0x80;
    memset(key_nal + kp, 0xaa, 20); kp += 20;

    uint8_t p_nal[27], p_nal2[27];
    p_nal[0] = 0; p_nal[1] = 0; p_nal[2] = 0; p_nal[3] = 1;
    p_nal[4] = (1u << 1); p_nal[5] = 1; p_nal[6] = 0x80;
    memset(p_nal + 7, 0x55, 20);
    memcpy(p_nal2, p_nal, sizeof p_nal);
    memset(p_nal2 + 7, 0x3c, 20);

    uint8_t rec1[256], rec2[256], rec3[256];
    size_t l1 = build_h265_record(rec1, 1, key_nal, kp);
    size_t l2 = build_h265_record(rec2, 2, p_nal, sizeof p_nal);
    size_t l3 = build_h265_record(rec3, 3, p_nal2, sizeof p_nal2);
    const packet v1 = make_packet(1, PORT_VIDEO, rec1, l1), v2 = make_packet(2, PORT_VIDEO, rec2, l2);

    feed_burst(rx, 3, &v1, &v2, 0, 1.0f, 0, &seq, &slot_idx);
    assert(cap.last_mcs == 3);
    feed_burst(rx, 3, &v1, &v2, 0, 1.0f, 0, &seq, &slot_idx); /* sent again: skipped */

    /* 2. Send FE A5 air report + FE A5 MSP DisplayPort OSD screen ("OK" at row=1, col=3). */
    uint8_t msp[32];
    size_t mp = 0;
    msp[mp++] = '$'; msp[mp++] = 'X'; msp[mp++] = '>';
    msp[mp++] = 0;
    msp[mp++] = 182; msp[mp++] = 0;
    msp[mp++] = 9; msp[mp++] = 0;
    msp[mp++] = 0x35; msp[mp++] = 0; msp[mp++] = 0;
    msp[mp++] = 6; msp[mp++] = 1; msp[mp++] = 3; msp[mp++] = 0;
    msp[mp++] = 'O'; msp[mp++] = 'K';
    msp[mp] = msp_crc8(msp + 3, mp - 3);
    mp++;

    uint8_t fea5_osd[64];
    memset(fea5_osd, 0, sizeof fea5_osd);
    fea5_osd[0] = 0xfe; fea5_osd[1] = 0xa5;
    uint16_t tlen = (uint16_t)((mp + 1u) << 4); /* the type byte counts */
    fea5_osd[4] = (uint8_t)(tlen & 0xffu);
    fea5_osd[5] = (uint8_t)(tlen >> 8);
    fea5_osd[6] = 2;
    memcpy(fea5_osd + 7, msp, mp);

    const packet a3 = make_packet(3, PORT_OSD, fea5_air, sizeof fea5_air), o4 = make_packet(4, PORT_OSD, fea5_osd, 7u + mp + 4u);
    const packet v5 = make_packet(5, PORT_VIDEO, rec3, l3);
    feed_burst(rx, 3, &a3, &o4, 0, 1.0f, 0, &seq, &slot_idx);
    feed_burst(rx, 3, &a3, &v5, 0, 1.0f, 0, &seq, &slot_idx); /* the air report again: counted once */

    /* 3. A packet for another port goes to on_mac only; the other block is noise. */
    const uint8_t body[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    const packet m6 = make_packet(6, 1, body, sizeof body);
    feed_burst(rx, 3, &m6, NULL, 0, 1.0f, 0, &seq, &slot_idx);

    /* 4. That was a picture's packet. It comes again behind the next one, and both pictures come out in order. */
    uint8_t rec4[256], rec5[256];
    size_t l4 = build_h265_record(rec4, 4, p_nal, sizeof p_nal), l5 = build_h265_record(rec5, 5, p_nal2, sizeof p_nal2);
    const packet v7 = make_packet(7, PORT_VIDEO, rec4, l4), v8 = make_packet(8, PORT_VIDEO, rec5, l5);
    feed_burst(rx, 3, &v8, &v7, 0, 1.0f, 0, &seq, &slot_idx);

    fpvos_rx_flush(rx);

    fpvos_rx_stats st;
    fpvos_rx_get_stats(rx, &st);
    const ar8030_osd_parser *osd = fpvos_rx_osd(rx);

    printf("fpvos_video_fixes_test: route au=%d (keys=%d bytes=%zu) mac=%d osd_air=%llu osd_scr=%llu vid_bytes=%llu\n",
           cap.au_count, cap.au_keys, cap.au_bytes, cap.mac_count,
           (unsigned long long)osd->air.count, (unsigned long long)osd->screen.count,
           (unsigned long long)st.video_bytes);

    assert(cap.au_count == 4);
    assert(cap.au_keys == 1);
    assert(st.video_frames == 4u);
    assert(st.video_bytes > 0u);
    assert(osd->air.count == 1u);
    assert(osd->air.temp_c == 54);
    fpvos_rx_get_stats(rx, &st);
    assert(st.air.temp_c == 54 && st.air.count == osd->air.count);
    assert(osd->screen.count == 1u);
    assert(osd->screen.cell[1][3] == 'O' && osd->screen.cell[1][4] == 'K');
    assert(st.osd_screens == 1u);
    assert(cap.mac_count == 11 && st.mac_pkts == 11u);
    assert(st.mac_resent == 3u && st.mac_missing == 0u && st.mac_late == 0u && st.mac_mended == 1u);
    assert(st.coded_blocks[0] == 12u && st.coded_bad[0] == 1u);

    fpvos_rx_destroy(rx);
}

/* ===================================================================================== *
 * Test 3: every rate, and what is left of a burst
 * ===================================================================================== */
static void test_rates(void) {
    /* The header names the rate with one mark wrong, whichever way round it is, but not with two. */
    static ar8030_cf hdr[2 * AR8030_TONES_5M];
    for (int r = 0; r < AR8030_WIDE_RATES; r++) {
        int sign = 0;
        for (int m = 0; m < FPVOS_MARKS; m++) hdr[ar8030_rate_marks[m].at].re = (ar8030_rate_marks[m].positive >> r & 1) ^ (m == 0) ? -1.0f : 1.0f;
        assert(ar8030_header_rate(hdr, 0, &sign) == r && sign == -1);
        hdr[ar8030_rate_marks[1].at].re *= -1.0f;
        assert(ar8030_header_rate(hdr, 0, &sign) == -1);
    }

    route_capture cap;
    memset(&cap, 0, sizeof cap);
    fpvos_rx_config cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_burst = route_on_burst;
    cfg.on_mac = route_on_mac;
    cfg.cb_ctx = &cap;
    fpvos_rx *rx = fpvos_rx_create(&cfg);
    assert(rx != NULL);
    uint32_t seq = 1u, slot_idx = 0u;

    static const struct { int mcs, set, wrong_marks, late; float sign; } k_burst[] = {
        { 3, 0, 0, 0, 1.0f }, { 5, 1, 1, 0, -1.0f }, { 6, 2, 0, 0, 1.0f }, { 8, 3, 0, 0, 1.0f }, { 8, 3, 1, 0, -1.0f },
        { 10, 4, 0, 0, 1.0f }, { 10, 4, 1, 0, -1.0f },
        { 0, 5, 0, 0, 1.0f }, { 0, 5, 0, 0, -1.0f }, { -1, 6, 0, 0, 1.0f }, { -1, 6, 0, 0, -1.0f },
        { 0, 5, 0, 10, 1.0f }, { 0, 5, 0, 10, -1.0f }, { -1, 6, 0, 10, 1.0f }, { 3, 0, 0, 10, 1.0f } };
    int macs = 0;
    fpvos_rx_stats before, st;
    for (int i = 0; i < (int)(sizeof k_burst / sizeof *k_burst); i++) {
        const int late = k_burst[i].late, base = k_burst[i].mcs <= 0;
        const uint8_t body[8] = { (uint8_t)i, 0x31, 0x32, 0x33, 0x34, 0x35, 0x36, 0x37 };
        const packet p0 = make_packet((uint8_t)(2 * i), 1, body, sizeof body), p1 = make_packet((uint8_t)(2 * i + 1), 1, body, sizeof body);
        fpvos_rx_get_stats(rx, &before);
        feed_burst(rx, k_burst[i].mcs, &p0, &p1, k_burst[i].wrong_marks, k_burst[i].sign, late, &seq, &slot_idx);
        fpvos_rx_flush(rx);
        fpvos_rx_get_stats(rx, &st);
        const int blocks = !late ? 2 : base ? 1 : 0; /* of the first half symbols are missing; the faster rates need the header */
        macs += blocks;
        printf("fpvos_video_fixes_test: MCS %d%s%s: reported %d, %d symbols, %d packets\n", k_burst[i].mcs, k_burst[i].sign < 0.0f ? " inverted" : "",
               late ? " cut off" : "", cap.last_mcs, cap.last_syms, cap.mac_count);
        assert(cap.burst_count == i + 1 && cap.mac_count == macs);
        assert(cap.last_mcs == (blocks == 0 ? -1 : base ? 0 : k_burst[i].mcs) && cap.last_syms == (late ? 27 - late : 24));
        assert(blocks == 0 || cap.last_seq == p1.bytes[4]);
        const int set = k_burst[i].set;
        assert(st.coded_blocks[set] - before.coded_blocks[set] == (uint64_t)blocks && st.coded_bad[set] == 0u);
    }
    fpvos_rx_destroy(rx);
}

int main(void) {
    test_burst_energy_onset_mode(0);
    test_burst_energy_onset_mode(1);
    test_video_osd_mac_routing_and_dedup();
    test_rates();
    printf("fpvos_video_fixes_test: all tests passed\n");
    return 0;
}
