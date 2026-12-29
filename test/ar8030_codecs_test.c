/*
 * ar8030_codecs_test.c — host unit tests for IEEE 802.16e QC-LDPC,
 * H.265 0x80 record/AU framing, and FE A5 MSP OSD / air command codecs.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_osd.h"
#include "ar8030_phy.h"
#include "ar8030_stream.h"
#include "fpvos_video.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void test_ldpc_encode_decode_clean_and_scrambled(void) {
    uint8_t info[AR8030_LDPC_K];
    uint8_t cw[AR8030_LDPC_N];
    uint8_t dec[AR8030_LDPC_N];
    int16_t llr[AR8030_LDPC_N];

    for (int i = 0; i < AR8030_LDPC_K; i++) {
        info[i] = (uint8_t)(((i * 73 + 19) ^ (i >> 3)) & 1);
    }
    ar8030_ldpc_encode_word(info, cw);
    assert(ar8030_ldpc_syndrome(cw, NULL, NULL) == 0);

    /* Inject 45 weak bit errors across the 2304-bit codeword. */
    for (int i = 0; i < AR8030_LDPC_N; i++) {
        llr[i] = cw[i] ? (int16_t)-32 : (int16_t)32;
    }
    for (int e = 0; e < 45; e++) {
        int pos = (e * 51 + 7) % AR8030_LDPC_N;
        llr[pos] = cw[pos] ? (int16_t)8 : (int16_t)-8;
    }
    int flips = 0;
    int left = ar8030_ldpc_decode_word(llr, NULL, 12, dec, &flips);
    assert(left == 0);
    assert(flips == 45);
    assert(memcmp(dec, cw, AR8030_LDPC_N) == 0);

    /* Scrambled bits (fixed XOR mask -> nonzero target syndrome, as AR8030 transmits). */
    uint8_t mask[AR8030_LDPC_N];
    uint8_t scrambled[AR8030_LDPC_N];
    uint8_t target[AR8030_LDPC_CHECKS];
    for (int i = 0; i < AR8030_LDPC_N; i++) {
        mask[i] = (uint8_t)(((i * 29 + 5) >> 1) & 1);
        scrambled[i] = (uint8_t)(cw[i] ^ mask[i]);
    }
    (void)ar8030_ldpc_syndrome(mask, NULL, target);
    assert(ar8030_ldpc_syndrome(scrambled, target, NULL) == 0);

    for (int i = 0; i < AR8030_LDPC_N; i++) {
        llr[i] = scrambled[i] ? (int16_t)-28 : (int16_t)28;
    }
    for (int e = 0; e < 30; e++) {
        int pos = (e * 71 + 3) % AR8030_LDPC_N;
        llr[pos] = scrambled[pos] ? (int16_t)6 : (int16_t)-6;
    }
    flips = 0;
    left = ar8030_ldpc_decode_word(llr, target, 12, dec, &flips);
    assert(left == 0);
    assert(flips == 30);
    assert(memcmp(dec, scrambled, AR8030_LDPC_N) == 0);
}

typedef struct {
    int count;
    int keys;
    int damaged;
    size_t last_len;
} stream_sink_ctx;

static void on_au(const uint8_t *annexb, size_t len, int is_key, void *vctx) {
    stream_sink_ctx *c = (stream_sink_ctx *)vctx;
    assert(len >= 7u);
    assert(annexb[0] == 0 && annexb[1] == 0 && annexb[2] == 0 && annexb[3] == 1);
    c->count++;
    if (is_key) c->keys++;
    c->last_len = len;
}

static void on_damage(void *vctx) {
    stream_sink_ctx *c = (stream_sink_ctx *)vctx;
    c->damaged++;
}

static size_t build_record(uint8_t *out, uint16_t pic, const uint8_t *pay, size_t pay_len) {
    uint8_t *h = out + 3;
    out[0] = 0; out[1] = 0; out[2] = 1;
    memset(h, 0x11, 48);
    h[0] = 0x80;
    h[4] = (uint8_t)(pay_len & 0xffu);
    h[5] = (uint8_t)((pay_len >> 8) & 0xffu);
    h[6] = (uint8_t)((pay_len >> 16) & 0xffu);
    h[7] = (uint8_t)((pay_len >> 24) & 0xffu);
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

/* As build_record, with the slice number and flags of an air unit that sends pictures in slices. */
static size_t slice_record(uint8_t *out, unsigned pic, const uint8_t *pay, size_t pay_len, uint8_t slice) {
    size_t n = build_record(out, (uint16_t)pic, pay, pay_len);
    out[3u + AR8030_REC_SLICE] = slice;
    unsigned sum = 0;
    for (int i = 2; i < 42; i++) sum += out[3 + i];
    out[3 + 1] = (uint8_t)sum;
    return n;
}

static void test_video_stream_records_and_framing(void) {
    /* Build keyframe payload: VPS (type 32) + IDR (type 19, first slice) */
    uint8_t key_pay[64];
    size_t kp = 0;
    key_pay[kp++] = 0; key_pay[kp++] = 0; key_pay[kp++] = 0; key_pay[kp++] = 1;
    key_pay[kp++] = (32u << 1); key_pay[kp++] = 1; key_pay[kp++] = 0x0c;
    key_pay[kp++] = 0; key_pay[kp++] = 0; key_pay[kp++] = 0; key_pay[kp++] = 1;
    key_pay[kp++] = (19u << 1); key_pay[kp++] = 1; key_pay[kp++] = 0x80;
    memset(key_pay + kp, 0xa5, 20); kp += 20;

    /* Build P-frame payload (type 1, first slice) */
    uint8_t p_pay[32];
    p_pay[0] = 0; p_pay[1] = 0; p_pay[2] = 0; p_pay[3] = 1;
    p_pay[4] = (1u << 1); p_pay[5] = 1; p_pay[6] = 0x80;
    memset(p_pay + 7, 0x5a, 20);

    uint8_t wire[1024];
    size_t off = 0;
    size_t r1 = build_record(wire + off, 1, key_pay, kp);
    assert(ar8030_record_validate(wire + off + 3, r1 - 3) == 0);
    off += r1;
    off += build_record(wire + off, 2, p_pay, 27);
    off += build_record(wire + off, 3, p_pay, 27);
    off += build_record(wire + off, 4, p_pay, 27);

    /* Push in small 7-byte chunks */
    ar8030_video_stream vs;
    stream_sink_ctx ctx = { 0 };
    assert(ar8030_stream_init(&vs, on_au, on_damage, &ctx) == 0);
    for (size_t i = 0; i < off; i += 7) {
        size_t chunk = (off - i < 7) ? (off - i) : 7;
        ar8030_stream_push(&vs, wire + i, chunk);
    }
    assert(vs.records == 4); /* taken as soon as complete; the last picture is still open */
    assert(vs.bad_records == 0);
    assert(ctx.count == 3);
    assert(ctx.keys == 1);
    assert(ctx.damaged == 0);
    ar8030_stream_free(&vs);

    /* The air unit's times: only with its tag and feature bit, and in on_au they are that picture's */
    assert(!vs.air.known);
    uint8_t *h4 = wire + off - (27u + 3u + 48u + 4u) + 3u;
    assert(h4[0] == 0x80u);
    h4[AR8030_REC_TAG] = 'K';
    h4[AR8030_REC_FEATURES] = AR8030_FEATURE_TIMES;
    memcpy(h4 + AR8030_REC_PTS, "\x40\x42\x0f\0\1\0\0\0", 8);
    memcpy(h4 + AR8030_REC_T_ENCODED, "\x78\x05\x2c\x01", 4); /* 14 ms, 3 ms */
    h4[AR8030_REC_FPS] = 90u;
    memcpy(h4 + AR8030_REC_WIDTH, "\x00\x05", 2);
    memcpy(h4 + AR8030_REC_HEIGHT, "\xd0\x02", 2);
    unsigned sum4 = 0u;
    for (unsigned i = 2u; i < AR8030_REC_HEADER_LEN; i++) sum4 += h4[i];
    h4[1] = (uint8_t)sum4;
    assert(ar8030_stream_init(&vs, on_au, on_damage, &ctx) == 0);
    ar8030_stream_push(&vs, wire, off);
    assert(vs.records == 4 && vs.air.known && vs.air.capture_us == 0x1000f4240ull && vs.air.sent_us == 17000u);
    assert(vs.mode.width == 1280u && vs.mode.height == 720u && vs.mode.fps == 90u);
    ar8030_stream_free(&vs);

    /* Flip one byte inside record 2 payload -> must be flagged as bad_record */
    wire[r1 + 3 + 48 + 10] ^= 0x01u;
    memset(&ctx, 0, sizeof ctx);
    assert(ar8030_stream_init(&vs, on_au, on_damage, &ctx) == 0);
    ar8030_stream_push(&vs, wire, off);
    assert(vs.bad_records == 1);
    assert(ctx.damaged >= 1);
    ar8030_stream_free(&vs);

    /* Slice numbers: a picture is handed over with its last slice, and only an intact keyframe starts. */
    uint8_t key2[32] = { 0, 0, 0, 1, 19u << 1, 1, 0x20 }, p2[32] = { 0, 0, 0, 1, 1u << 1, 1, 0x20 };
    memset(key2 + 7, 0x77, 20);
    memset(p2 + 7, 0x66, 20);
    size_t at[7];
    off = 0;
    for (unsigned pic = 1; pic <= 3; pic++) {
        int key = pic < 3;
        at[pic * 2 - 2] = off;
        off += slice_record(wire + off, pic, key ? key_pay : p_pay, key ? kp : 27, AR8030_SLICE_MORE);
        at[pic * 2 - 1] = off;
        off += slice_record(wire + off, pic, key ? key2 : p2, 27, AR8030_SLICE_LAST | 1u);
    }
    at[6] = off;
    memset(&ctx, 0, sizeof ctx);
    assert(ar8030_stream_init(&vs, on_au, on_damage, &ctx) == 0);
    ar8030_stream_push(&vs, wire, off);
    assert(ctx.count == 3 && ctx.keys == 2 && ctx.damaged == 0);
    ar8030_stream_free(&vs);

    for (int lost = 0; lost < 2; lost++) { /* the first keyframe misses a slice: wait for the second */
        memset(&ctx, 0, sizeof ctx);
        assert(ar8030_stream_init(&vs, on_au, on_damage, &ctx) == 0);
        ar8030_stream_push(&vs, wire, at[lost]);
        ar8030_stream_push(&vs, wire + at[lost + 1], off - at[lost + 1]);
        assert(ctx.count == 2 && ctx.keys == 1 && vs.keys_bad == 1);
        ar8030_stream_free(&vs);
    }

    /* Both keyframes miss their last slice: start on the second all the same, it has its parameter sets. */
    memset(&ctx, 0, sizeof ctx);
    assert(ar8030_stream_init(&vs, on_au, on_damage, &ctx) == 0);
    ar8030_stream_push(&vs, wire, at[1]);
    ar8030_stream_push(&vs, wire + at[2], at[3] - at[2]);
    ar8030_stream_push(&vs, wire + at[4], off - at[4]);
    assert(ctx.count == 2 && ctx.keys == 1 && vs.keys_bad == 1 && ctx.damaged >= 1);
    ar8030_stream_free(&vs);

    /* A record cut short by a loss: only that one is dropped. */
    memset(&ctx, 0, sizeof ctx);
    assert(ar8030_stream_init(&vs, on_au, on_damage, &ctx) == 0);
    ar8030_stream_push(&vs, wire, at[4] + 60u);
    ar8030_stream_push(&vs, wire + at[5], off - at[5]);
    ar8030_stream_push(&vs, wire + at[4], 0);
    assert(vs.bad_records == 1 && vs.records == 6 && ctx.count == 2);
    ar8030_stream_free(&vs);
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

/* One strip of a picture in two, as kestrel-air sends it */
static size_t strip_record(uint8_t *out, unsigned pic, const uint8_t *pay, size_t pay_len, unsigned k, int last) {
    size_t n = build_record(out, (uint16_t)pic, pay, pay_len);
    uint8_t *h = out + 3u;
    h[AR8030_REC_SLICE] = (uint8_t)(AR8030_SLICE_STRIP | k | (last ? AR8030_SLICE_LAST : AR8030_SLICE_MORE));
    h[AR8030_REC_STRIP_OV] = 16u;
    h[AR8030_REC_TAG] = 'K';
    unsigned sum = 0;
    for (unsigned i = 2u; i < AR8030_REC_HEADER_LEN; i++) sum += h[i];
    h[1] = (uint8_t)sum;
    return n;
}

typedef struct { int strips, keys, damaged; uint16_t picture; uint8_t last, index; } strip_sink;

static void on_test_strip(const ar8030_strip *st, const uint8_t *au, size_t len, void *vctx) {
    strip_sink *c = vctx;
    assert(len > 4u && au[2] <= 1u && st->overlap == 16u);
    c->strips++;
    c->keys += st->key;
    c->picture = st->picture;
    c->last = st->last;
    c->index = st->index;
}

static void on_strip_damage(void *vctx) { ((strip_sink *)vctx)->damaged++; }

static void test_video_stream_strips(void) {
    static const uint8_t key[] = { 0, 0, 0, 1, 32u << 1, 1, 0x0c, 0, 0, 0, 1, 19u << 1, 1, 0x80, 0xa5, 0xa5 };
    static const uint8_t p[] = { 0, 0, 0, 1, 1u << 1, 1, 0x80, 0x5a, 0x5a };
    uint8_t wire[1024];
    size_t off = 0;
    off += strip_record(wire + off, 1, p, sizeof p, 0, 0); /* before its strip's keyframe: held back */
    off += strip_record(wire + off, 1, p, sizeof p, 1, 1);
    off += strip_record(wire + off, 2, key, sizeof key, 0, 0);
    off += strip_record(wire + off, 2, key, sizeof key, 1, 1);
    off += strip_record(wire + off, 3, p, sizeof p, 0, 0);
    off += strip_record(wire + off, 3, p, sizeof p, 1, 1);

    ar8030_video_stream vs;
    strip_sink c = { 0 };
    assert(ar8030_stream_init(&vs, on_au, on_strip_damage, &c) == 0);
    vs.on_strip = on_test_strip;
    ar8030_stream_push(&vs, wire, off);
    assert(vs.records == 6 && vs.bad_records == 0);
    assert(c.strips == 4 && c.keys == 2 && c.last == 1u && c.index == 1u && vs.frames_out == 2);
    const int before = c.damaged;

    /* a picture with a strip missing is damage, and a keyframe is wanted */
    off = strip_record(wire, 4, p, sizeof p, 0, 0);
    off += strip_record(wire + off, 5, p, sizeof p, 0, 0);
    ar8030_stream_push(&vs, wire, off);
    assert(c.strips == 6 && c.damaged > before && vs.frames_out == 2);
    ar8030_stream_free(&vs);
}

static void test_osd_and_air_commands(void) {
    ar8030_osd_parser p;
    ar8030_osd_init(&p);

    /* Type 5 air unit report */
    uint8_t rep[50];
    memset(rep, 0, sizeof rep);
    rep[0] = 0xfe; rep[1] = 0xa5;
    uint16_t rlen = (uint16_t)(39u << 4);
    rep[4] = (uint8_t)(rlen & 0xffu);
    rep[5] = (uint8_t)(rlen >> 8);
    rep[6] = 5;
    rep[7] = 52;          /* 52 C */
    rep[15] = 100;        /* power = 100 */
    rep[35] = 1 | 4;      /* low power, the encoder does not run, the video is held back */
    rep[43] = 7;
    rep[44] = 0x53;       /* a counter, 3 packets not sent */
    rep[36] = 84;         /* 84 / 4 = 21.0 dBm */
    assert(ar8030_osd_push(&p, rep, sizeof rep) == 0);
    assert(p.air.count == 1);
    assert(p.air.temp_c == 52);
    assert(p.air.power == 100);
    assert(p.air.low_power == 1 && p.air.encoder == 0 && p.air.paused == 1);
    assert(p.air.no_picture == 7 && p.air.not_sent == 3);
    assert(p.air.dbm > 20.9f && p.air.dbm < 21.1f);

    /* Type 4: the version, its last byte is the low power setting; behind it another report */
    uint8_t ver[24 + sizeof rep] = { 0xfe, 0xa5, 0, 0, 0, 1, 4, 'K', 'A' }; /* 16 << 4 */
    memcpy(ver + 24, rep, sizeof rep);
    assert(p.air.low_setting == -1);
    for (int on = 1; on >= 0; on--) {
        ver[21] = (uint8_t)on;
        assert(ar8030_osd_push(&p, ver, sizeof ver) == 0 && p.air.low_setting == on);
    }
    assert(p.air.count == 3);
    const uint32_t versions = p.air.versions;
    ver[7] = 'K', ver[8] = 'A', ver[10] = 0x80u;     /* kestrel-air with the finer levels of power */
    assert(ar8030_osd_push(&p, ver, sizeof ver) == 0 && p.air.fine_power == 1 && p.air.versions == versions + 1u);
    ver[10] = 0x7fu;
    assert(ar8030_osd_push(&p, ver, sizeof ver) == 0 && p.air.fine_power == 0);
    ver[7] = ver[8] = ver[10] = 0u;
    assert(ar8030_osd_push(&p, ver, 21) == 0 && p.air.low_setting == 0); /* cut short */

    /* Type 0x50: what it is, as kestrel-air's frame_build() makes it. Whole, in pieces of any size, with reports around it */
    static const char k_info[] = "app=kestrel-air\nver=3a84d7e6\nboard=0\nmaxexp=1\nantiflicker=0\ncam_ctrl=rotate,ev,wb,wb_lock,3dnr\nrun=9a0fe001\nmodel=BETAFPV P1 Air\nsensor=sc231ai\nradiofw=open8030\nmodes=1920x1080@60,1280x720@60,1280x720@90\n4x3=1408x1056@60\n50fps=1\nstrips=1/4\ncamlock=100.214\nfov=";
    uint8_t info[1035];
    const size_t body = 1001u, all = body + 11u;
    memset(info, 'x', sizeof info);
    info[0] = 0xfe; info[1] = 0xa5; info[3] = 9;
    info[4] = (uint8_t)(body << 4); info[5] = (uint8_t)(body >> 4);
    info[2] = (uint8_t)(info[3] + info[4] + info[5]);
    info[6] = 0x50;
    memcpy(info + 7, k_info, sizeof k_info - 1u);
    info[6 + body] = 0;
    const uint32_t icrc = ar8030_crc32c_raw(info, 7u + body);
    for (int i = 0; i < 4; i++) info[7u + body + (size_t)i] = (uint8_t)(icrc >> (8 * i));
    assert(!p.air.models && !p.air.model[0]);
    uint32_t said = 0u;
    for (size_t piece = 7u; piece <= all; piece += 83u) {
        const uint64_t reports = p.air.count;
        for (size_t at = 0u; at < all; at += piece) (void)ar8030_osd_push(&p, info + at, all - at < piece ? all - at : piece);
        assert(p.air.models == ++said && !strcmp(p.air.model, "BETAFPV P1 Air"));
        (void)ar8030_osd_push(&p, rep, sizeof rep);
        assert(p.air.count == reports + 1u);
    }
    (void)ar8030_osd_push(&p, info, 600);           /* a piece lost: the report behind it counts, and so does the next one */
    rep[2] = (uint8_t)(rep[3] + rep[4] + rep[5]);
    const uint64_t reports = p.air.count;
    (void)ar8030_osd_push(&p, rep, sizeof rep);
    assert(p.air.count == reports + 1u && p.air.models == said);
    (void)ar8030_osd_push(&p, info, all);
    assert(p.air.models == ++said);
    assert(p.air.infos == said && p.air.run == 0x9a0fe001u);
    static const char k_videos[] = "1920x1080@60,1280x720@60,1280x720@90,1408x1056@60"; /* a list goes before the keys */
    assert(p.air.videos_listed == 1 && p.air.videos == fpvos_video_list(k_videos, k_videos + sizeof k_videos - 1u));
    assert(p.air.strips_now == 1u && p.air.strips == 4u && p.air.camlock > 100.21f && p.air.camlock < 100.22f);
    assert(p.air.has == (AR8030_AIR_MAXEXP | AR8030_CAM_ROTATE | AR8030_CAM_EV | AR8030_CAM_WB | AR8030_CAM_WB_LOCK | AR8030_CAM_3DNR));
    info[60] ^= 1u;                                 /* damaged */
    (void)ar8030_osd_push(&p, info, all);
    assert(p.air.models == said && !strcmp(p.air.model, "BETAFPV P1 Air"));
    info[4] = info[5] = 0xffu;                      /* longer than there can be */
    info[2] = (uint8_t)(info[3] + info[4] + info[5]);
    (void)ar8030_osd_push(&p, info, sizeof info);
    assert(p.air.models == said && !p.info_len);

    /* Type 2 MSP v2 cmd=182 DisplayPort screen writing "FPV" at (row=2, col=5) */
    uint8_t msp[32];
    size_t mp = 0;
    msp[mp++] = '$'; msp[mp++] = 'X'; msp[mp++] = '>';
    msp[mp++] = 0;             /* flag */
    msp[mp++] = 182; msp[mp++] = 0;
    msp[mp++] = 10; msp[mp++] = 0; /* payload size: 3 + (4 + 3) */
    msp[mp++] = 0x35; msp[mp++] = 0; msp[mp++] = 0;
    msp[mp++] = 7; msp[mp++] = 2; msp[mp++] = 5; msp[mp++] = 0;
    msp[mp++] = 'F'; msp[mp++] = 'P'; msp[mp++] = 'V';
    msp[mp] = msp_crc8(msp + 3, mp - 3);
    mp++;

    uint8_t tel[64];
    memset(tel, 0, sizeof tel);
    tel[0] = 0xfe; tel[1] = 0xa5;
    uint16_t tlen = (uint16_t)((mp + 1u) << 4); /* the type byte counts */
    tel[4] = (uint8_t)(tlen & 0xffu);
    tel[5] = (uint8_t)(tlen >> 8);
    tel[6] = 2;
    memcpy(tel + 7, msp, mp);
    assert(ar8030_osd_push(&p, tel, 7 + mp + 4) == 1);
    assert(p.screen.count == 1);
    assert(p.screen.cell[2][5] == 'F');
    assert(p.screen.cell[2][6] == 'P');
    assert(p.screen.cell[2][7] == 'V');

    /* Ground -> air command: width = 10 MHz (0x24, payload [4]) */
    uint8_t cmd[32];
    uint8_t w = 4;
    int cn = ar8030_build_air_cmd(7, AR8030_CMD_WIDTH, &w, 1, cmd, sizeof cmd);
    assert(cn == 13);
    assert(cmd[0] == 0xfe && cmd[1] == 0xa5);
    assert(cmd[3] == 7);
    assert(cmd[4] == 0x20 && cmd[5] == 0x00); /* (1+1)<<4 = 32 */
    assert(cmd[2] == (uint8_t)(7 + 0x20));
    assert(cmd[6] == AR8030_CMD_WIDTH && cmd[7] == 4 && cmd[8] == 0);
    uint32_t crc = ar8030_crc32c_raw(cmd, 9);
    assert(cmd[9] == (uint8_t)(crc & 0xffu));
    assert(cmd[12] == (uint8_t)(crc >> 24));
}

/* Rates 3/4 and 2/3: any word is a code word for the checks it gives itself, as with the scrambled ones on the air */
static void test_ldpc_rate(ar8030_ldpc_rate rate, int checks) {
    uint8_t word[AR8030_LDPC_N], dec[AR8030_LDPC_N], target[AR8030_LDPC_CHECKS];
    int16_t llr[AR8030_LDPC_N];
    uint32_t x = 12345u;
    assert(ar8030_ldpc_checks(rate) == checks && ar8030_ldpc_checks(AR8030_LDPC_R12) == 1152);
    for (int round = 0; round < 20; round++) {
        for (int i = 0; i < AR8030_LDPC_N; i++) {
            x = x * 1664525u + 1013904223u;
            word[i] = (uint8_t)(x >> 31);
        }
        (void)ar8030_ldpc_syndrome_at(rate, word, NULL, target);
        for (int i = 0; i < AR8030_LDPC_N; i++) llr[i] = word[i] ? -50 : 50;
        for (int k = 0; k < 60; k++) { /* 2.6 % wrong, and less sure of themselves */
            x = x * 1664525u + 1013904223u;
            int at = (int)((x >> 8) % AR8030_LDPC_N);
            llr[at] = word[at] ? 15 : -15;
        }
        int flips = 0;
        assert(ar8030_ldpc_decode_word_at(rate, llr, target, 0, dec, &flips) == 0);
        assert(memcmp(dec, word, sizeof word) == 0 && flips > 40 && flips <= 60);
    }
}

/* Both sequences on top of the code words, against values computed apart from the code */
static void test_scrambling(void) {
    static uint16_t tones[24 * 384];
    static uint8_t in_phase[24 * 384], quadrature[24 * 384], data[9216];
    for (int i = 0; i < 24 * 384; i++) tones[i] = (uint16_t)(i % 384 + 24); /* passes DC: 215 -> 216 */
    ar8030_tone_signs(tones, 384, in_phase, quadrature);
    static const int k_at[8] = { 0, 1, 190, 191, 192, 193, 384 + 192, 23 * 384 + 383 };
    static const uint8_t k_in[8] = { 0, 1, 0, 1, 1, 1, 0, 0 }, k_quad[8] = { 1, 0, 1, 0, 0, 0, 0, 0 };
    for (int i = 0; i < 8; i++) assert(in_phase[k_at[i]] == k_in[i] && quadrature[k_at[i]] == k_quad[i]);
    ar8030_data_scrambler(data, sizeof data);
    unsigned ones = 0u, last = 0u;
    for (size_t i = 0; i < sizeof data; i++) ones += data[i];
    for (size_t i = sizeof data - 16u; i < sizeof data; i++) last = last << 1 | data[i];
    assert(ones == 4621u && last == 0xe298u); /* no new start at 4608 */
}

static void test_interleaver(void) {
    /* FNV-1a over the maps taken from recordings */
    static const struct { int mcs, words; uint64_t sum; } k_map[] = {
        { -1, 1, 0x3cb64b7b0d46aa2dull }, { 0, 2, 0x17da08ce9f80e995ull }, { 3, 4, 0xb41f456ff8a23a5dull }, { 5, 4, 0xb41f456ff8a23a5dull }, { 6, 8, 0x72227ce494503d35ull },
        { 8, 8, 0x72227ce494503d35ull }, { 10, 12, 0xf47d36ed678bc04dull },
    };
    static uint16_t at[AR8030_LDPC_MAX_WORDS * AR8030_LDPC_N];
    for (size_t m = 0; m < sizeof k_map / sizeof k_map[0]; m++) {
        static uint8_t seen[AR8030_LDPC_MAX_WORDS * AR8030_LDPC_N];
        const int n = k_map[m].words * AR8030_LDPC_N;
        uint64_t sum = 0xcbf29ce484222325ull;
        memset(seen, 0, sizeof seen);
        assert(ar8030_interleaver(k_map[m].mcs, at) == k_map[m].words);
        for (int i = 0; i < n; i++) {
            assert(at[i] < n && !seen[at[i]]);
            seen[at[i]] = 1u;
            sum = (sum ^ (at[i] & 0xffu)) * 0x100000001b3ull;
            sum = (sum ^ (at[i] >> 8)) * 0x100000001b3ull;
        }
        assert(sum == k_map[m].sum);
    }
    assert(ar8030_interleaver(4, at) == 0);
}

int main(void) {
    test_scrambling();
    test_interleaver();
    test_ldpc_rate(AR8030_LDPC_R34, 576);
    test_ldpc_rate(AR8030_LDPC_R23, 768);
    test_ldpc_encode_decode_clean_and_scrambled();
    test_video_stream_records_and_framing();
    test_video_stream_strips();
    test_osd_and_air_commands();
    printf("ar8030_codecs_test: all tests passed\n");
    return 0;
}
