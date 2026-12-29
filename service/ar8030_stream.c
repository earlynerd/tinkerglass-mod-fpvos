/*
 * ar8030_stream.c — fpvOS / AR8030 H.265 0x80 record validator and AU framer.
 *
 * Derived from apoorv1in/fpvDROID native/ar8030/stream.h (GPL-2.0-or-later).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_stream.h"

#include <stdlib.h>
#include <string.h>

static int buf_reserve(uint8_t **buf, size_t *cap, size_t need) {
    if (need <= *cap) return 0;
    size_t nc = *cap ? *cap : 4096u;
    while (nc < need) nc *= 2u;
    uint8_t *p = realloc(*buf, nc);
    if (!p) return -1;
    *buf = p;
    *cap = nc;
    return 0;
}

static int buf_append(uint8_t **buf, size_t *len, size_t *cap,
                      const uint8_t *src, size_t n) {
    if (!n) return 0;
    if (buf_reserve(buf, cap, *len + n) < 0) return -1;
    memcpy(*buf + *len, src, n);
    *len += n;
    return 0;
}

static size_t find_start_code(const uint8_t *buf, size_t len, size_t from) {
    for (size_t i = from; i + 3u <= len; i++) {
        if (buf[i] == 0u && buf[i + 1u] == 0u && buf[i + 2u] == 1u) return i;
    }
    return (size_t)-1;
}

static int is_record_header(const uint8_t *u, size_t len) {
    if (len < AR8030_REC_HEADER_LEN || u[0] != AR8030_REC_HEADER_MAGIC) return 0;
    unsigned sum = 0u;
    for (size_t i = 2u; i < AR8030_REC_HEADER_LEN; i++) sum += u[i];
    return (uint8_t)(sum & 0xffu) == u[1];
}

int ar8030_record_validate(const uint8_t *rec, size_t len) {
    if (!is_record_header(rec, len)) return -1;
    size_t ext = rec[31];
    size_t pay_len = (size_t)rec[4]
                   | ((size_t)rec[5] << 8)
                   | ((size_t)rec[6] << 16)
                   | ((size_t)rec[7] << 24);
    size_t from = AR8030_REC_HEADER_LEN + ext;
    if (pay_len >= AR8030_STREAM_MAX_BUF) return -2;
    if (len < from + pay_len + 4u) return -3;
    if (memcmp(rec + from + pay_len, "\xee\x29\x55\x9f", 4u) != 0) return -4;

    /* TLV extension scan: kind 2 (len 6) holds 32-bit wordwise XOR of payload. */
    for (size_t at = AR8030_REC_HEADER_LEN; at + 6u <= from && rec[at] >= 2u; at += rec[at]) {
        if (rec[at] != 6u || rec[at + 1u] != 2u) continue;
        uint32_t x = 0u;
        size_t full_words = pay_len & ~(size_t)3u;
        for (size_t i = 0u; i < pay_len; i++) {
            unsigned shift = (i < full_words) ? (unsigned)(8u * (i & 3u)) : 0u;
            x ^= (uint32_t)rec[from + i] << shift;
        }
        uint32_t want = (uint32_t)rec[at + 2u]
                      | ((uint32_t)rec[at + 3u] << 8)
                      | ((uint32_t)rec[at + 4u] << 16)
                      | ((uint32_t)rec[at + 5u] << 24);
        if (x != want) return -5;
    }
    return 0;
}

static void report_damage(ar8030_video_stream *s) {
    if (s->hurt && s->stream_open && s->on_damage) s->on_damage(s->ctx);
    s->hurt = 0u;
}

/* All slices of the picture arrived intact, as far as its records tell. */
static int au_complete(const ar8030_video_stream *s) {
    if (s->hurt) return 0;
    if (s->slice_mask == 0u) return 1; /* the air unit does not number its slices */
    return s->slices_n != 0u && s->slice_mask == (1u << s->slices_n) - 1u;
}

static void flush_au(ar8030_video_stream *s) {
    if (s->has_slice) {
        if (!au_complete(s)) s->hurt = 1u;
        /* Prefer to start on an intact keyframe. After AR8030_KEYS_WAIT damaged ones take the next that has
         * its parameter sets: intra refresh fills in what it lacks. */
        if (s->is_key) {
            if (s->has_vps && (!s->hurt || s->keys_bad >= AR8030_KEYS_WAIT)) s->stream_open = 1u;
            else if (!s->stream_open) s->keys_bad++;
        }
        if (s->stream_open && s->on_au) {
            s->on_au(s->au_buf, s->au_len, s->is_key, s->ctx);
            s->frames_out++;
        }
        s->au_len = 0u;
        s->has_slice = 0u;
        s->is_key = 0u;
        s->has_vps = 0u;
    }
    report_damage(s);
    s->slice_mask = 0u;
    s->slices_n = 0u;
}

static void handle_unit(ar8030_video_stream *s, const uint8_t *u, size_t len) {
    while (len > 0u && u[len - 1u] == 0u) len--;
    if (len < 3u || (u[0] & 0x80u)) return;

    int type = (u[0] >> 1) & 0x3f;
    int is_slice = type < 32;
    int is_first = is_slice && ((u[2] & 0x80u) != 0u);
    if (is_first || (type >= 32 && type <= 35) || type == 39) flush_au(s);

    /* damaged: no picture is that large, and nothing in it would ever end this one */
    if (s->au_len + len > AR8030_STREAM_MAX_BUF) {
        s->au_len = 0u;
        s->has_slice = s->is_key = s->has_vps = 0u;
        s->hurt = 1u;
    }
    static const uint8_t k_start[4] = { 0u, 0u, 0u, 1u };
    (void)buf_append(&s->au_buf, &s->au_len, &s->au_cap, k_start, sizeof k_start);
    (void)buf_append(&s->au_buf, &s->au_len, &s->au_cap, u, len);

    if (is_slice) s->has_slice = 1u;
    if (type >= 16 && type <= 23) s->is_key = 1u;
    if (type == 32) s->has_vps = 1u;
}

/* The picture in strips is over: without all of them it cannot be shown. */
static void close_strips(ar8030_video_stream *s) {
    if (s->strip_got && !(s->strips_n && s->strip_got == (1u << s->strips_n) - 1u) && s->on_damage) s->on_damage(s->ctx);
    s->strip_got = s->strips_n = 0u;
}

/* A record header starts the next picture when its counter moved on. Returns 0 for a stale one. */
static int track_picture(ar8030_video_stream *s, const uint8_t *h) {
    int32_t counter = (int32_t)((uint32_t)h[12] | ((uint32_t)h[13] << 8));
    if (s->pic_counter >= 0) {
        uint32_t diff = (uint32_t)(counter - s->pic_counter) & 0xffffu;
        if (diff > 0x10000u - 64u) return 0;
        if (diff != 0u) {
            close_strips(s);
            flush_au(s);
            if (diff != 1u) {
                if (s->in_strips && s->strip_open && s->on_damage) s->on_damage(s->ctx);
                s->hurt = 1u;
                report_damage(s);
            }
        }
    }
    s->pic_counter = counter;
    return 1;
}

static unsigned le16(const uint8_t *p) { return (unsigned)p[0] | ((unsigned)p[1] << 8); }

/* The last slice's times stay. Call it once the picture before is out. */
static void take_times(ar8030_video_stream *s, const uint8_t *h) {
    s->air.known = h[AR8030_REC_TAG] == 'K' && (h[AR8030_REC_FEATURES] & AR8030_FEATURE_TIMES);
    s->air.capture_us = 0u;
    for (int i = 7; i >= 0; i--) s->air.capture_us = (s->air.capture_us << 8) | h[AR8030_REC_PTS + (unsigned)i];
    s->air.encoded_us = 10u * le16(h + AR8030_REC_T_ENCODED);
    s->air.sent_us = 10u * (le16(h + AR8030_REC_T_ENCODED) + le16(h + AR8030_REC_T_QUEUED));
}

/* A strip is one whole access unit in one record: nothing to put together. */
static void handle_strip(ar8030_video_stream *s, const uint8_t *rec, const uint8_t *pay, size_t len) {
    const uint8_t sl = rec[AR8030_REC_SLICE];
    const unsigned k = sl & AR8030_SLICE_INDEX;
    if (!s->in_strips) { /* what was left of a whole picture goes; going back to whole ones starts at a keyframe */
        s->au_len = 0u;
        s->has_slice = s->is_key = s->has_vps = 0u;
        s->slice_mask = 0u;
        s->slices_n = 0u;
        s->stream_open = s->hurt = 0u;
        s->in_strips = 1u;
        s->strip_open = 0u;
    }
    if (k >= AR8030_STRIPS_MAX || !s->on_strip) return;
    int slice = 0, key = 0, vps = 0;
    for (size_t at = find_start_code(pay, len, 0u); at != (size_t)-1 && at + 3u < len; at = find_start_code(pay, len, at + 3u)) {
        const int type = (pay[at + 3u] >> 1) & 0x3f;
        if (type < 32) slice = 1;
        if (type >= 16 && type <= 23) key = 1;
        if (type == 32) vps = 1;
    }
    if (!slice) return;
    if (key && vps) s->strip_open |= (uint8_t)(1u << k);
    s->strip_got |= (uint8_t)(1u << k);
    if (sl & AR8030_SLICE_LAST) s->strips_n = (uint8_t)(k + 1u);
    if (!(s->strip_open >> k & 1u)) {
        s->strip_got &= (uint8_t)~(1u << k);
        if (s->on_damage) s->on_damage(s->ctx); /* a keyframe, please */
        return;
    }
    if (s->strips_n && s->strip_got == (1u << s->strips_n) - 1u) s->frames_out++;
    const ar8030_strip st = { (uint8_t)k, (uint8_t)((sl & AR8030_SLICE_LAST) != 0u), rec[AR8030_REC_STRIP_OV], (uint8_t)key,
                              (uint16_t)s->pic_counter };
    s->on_strip(&st, pay, len, s->ctx);
}

static void handle_record(ar8030_video_stream *s, const uint8_t *rec) {
    s->records++;
    if (!track_picture(s, rec)) return;
    take_times(s, rec);
    s->mode = (ar8030_picture_mode){ le16(rec + AR8030_REC_WIDTH), le16(rec + AR8030_REC_HEIGHT), rec[AR8030_REC_FPS] };

    const uint8_t *pay = rec + AR8030_REC_HEADER_LEN + rec[31];
    size_t len = (size_t)rec[4] | ((size_t)rec[5] << 8) | ((size_t)rec[6] << 16) | ((size_t)rec[7] << 24);
    const uint8_t strip = rec[AR8030_REC_SLICE];
    if ((strip & (AR8030_SLICE_MORE | AR8030_SLICE_LAST)) && (strip & AR8030_SLICE_STRIP) && rec[AR8030_REC_TAG] == 'K') {
        handle_strip(s, rec, pay, len);
        return;
    }
    if (s->in_strips) {
        s->in_strips = s->strip_open = s->strip_got = s->strips_n = 0u;
    }
    size_t at = find_start_code(pay, len, 0u);
    while (at != (size_t)-1) {
        size_t next = find_start_code(pay, len, at + 3u);
        handle_unit(s, pay + at + 3u, (next == (size_t)-1 ? len : next) - at - 3u);
        at = next;
    }

    /* After the payload: its first unit may just have flushed the previous picture. */
    uint8_t sl = rec[AR8030_REC_SLICE];
    unsigned idx = sl & AR8030_SLICE_INDEX;
    if (sl & (AR8030_SLICE_MORE | AR8030_SLICE_LAST)) {
        s->slice_mask |= 1u << idx;
        if (sl & AR8030_SLICE_LAST) {
            s->slices_n = (uint8_t)(idx + 1u);
            if (au_complete(s)) flush_au(s); /* nothing more to wait for */
        }
    }
}

int ar8030_stream_init(ar8030_video_stream *s, ar8030_au_cb on_au,
                       ar8030_damage_cb on_damage, void *ctx) {
    if (!s) return -1;
    memset(s, 0, sizeof *s);
    s->on_au = on_au;
    s->on_damage = on_damage;
    s->ctx = ctx;
    s->pic_counter = -1;
    return 0;
}

void ar8030_stream_free(ar8030_video_stream *s) {
    if (!s) return;
    free(s->in_buf);
    free(s->au_buf);
    memset(s, 0, sizeof *s);
}

void ar8030_stream_reset(ar8030_video_stream *s) {
    if (!s) return;
    s->in_len = 0u;
    s->au_len = 0u;
    s->scan_from = 0u;
    s->pic_counter = -1;
    s->slice_mask = 0u;
    s->slices_n = 0u;
    s->use_records = 0u;
    s->skipping = 0u;
    s->started = 0u;
    s->has_slice = 0u;
    s->is_key = 0u;
    s->has_vps = 0u;
    s->stream_open = 0u;
    s->hurt = 0u;
    s->in_strips = s->strip_open = s->strip_got = s->strips_n = 0u;
}

void ar8030_stream_push(ar8030_video_stream *s, const uint8_t *data, size_t len) {
    if (!s || !data || !len) return;
    if (buf_append(&s->in_buf, &s->in_len, &s->in_cap, data, len) < 0) return;

    if (!s->started || (s->in_len >= 3u && find_start_code(s->in_buf, 3u, 0u) != 0u)) {
        size_t at = find_start_code(s->in_buf, s->in_len, 0u);
        if (at == (size_t)-1) {
            if (s->in_len > 2u) {
                memmove(s->in_buf, s->in_buf + s->in_len - 2u, 2u);
                s->in_len = 2u;
            }
            return;
        }
        memmove(s->in_buf, s->in_buf + at, s->in_len - at);
        s->in_len -= at;
        s->started = 1u;
        s->scan_from = 0u;
    }

    while (s->in_len > 3u) {
        const uint8_t *u = s->in_buf + 3u;
        size_t ulen = s->in_len - 3u, used = 0u;
        int rec = 0;
        if (u[0] == AR8030_REC_HEADER_MAGIC) {
            if (ulen < AR8030_REC_HEADER_LEN) break;
            rec = is_record_header(u, ulen);
        }
        if (rec) {
            int r = ar8030_record_validate(u, ulen);
            if (r == 0) {
                handle_record(s, u);
                s->use_records = 1u;
                s->skipping = 0u;
                used = 3u + AR8030_REC_HEADER_LEN + u[31] + 4u
                     + ((size_t)u[4] | ((size_t)u[5] << 8) | ((size_t)u[6] << 16) | ((size_t)u[7] << 24));
            }
        }
        if (!used) {
            /* A plain unit ends at the next start code. A record that is not complete (yet) ends at the
             * next record: when that one is here, the rest of this one is lost. */
            size_t from = rec ? 3u + AR8030_REC_HEADER_LEN : 3u;
            size_t at = s->scan_from > from ? s->scan_from : from;
            for (;; at++) {
                at = find_start_code(s->in_buf, s->in_len, at);
                if (at == (size_t)-1 || !rec) break;
                if (s->in_len - at < 3u + AR8030_REC_HEADER_LEN) {
                    if (s->in_len - at > 3u && s->in_buf[at + 3u] != AR8030_REC_HEADER_MAGIC) continue;
                    s->scan_from = at; /* cannot tell yet */
                    at = (size_t)-1;
                    rec = 2;
                    break;
                }
                if (is_record_header(s->in_buf + at + 3u, s->in_len - at - 3u)) break;
            }
            if (at == (size_t)-1) {
                if (rec != 2) s->scan_from = s->in_len > 2u ? s->in_len - 2u : 0u;
                break;
            }
            if (rec) {
                s->records++;
                s->bad_records++;
                if (track_picture(s, u)) s->hurt = 1u;
            } else if (u[0] == AR8030_REC_HEADER_MAGIC) {
                s->hurt = 1u; /* a damaged header: what follows cannot be placed */
                s->skipping = 1u;
            } else if (!s->use_records && !s->skipping) {
                handle_unit(s, u, at - 3u);
            }
            used = at;
        }
        s->in_len -= used;
        memmove(s->in_buf, s->in_buf + used, s->in_len);
        s->scan_from = 0u;
        if (s->in_len >= 3u && find_start_code(s->in_buf, 3u, 0u) != 0u) {
            size_t at = find_start_code(s->in_buf, s->in_len, 0u);
            size_t drop = at != (size_t)-1 ? at : s->in_len - 2u;
            s->in_len -= drop;
            memmove(s->in_buf, s->in_buf + drop, s->in_len);
            if (at == (size_t)-1) break;
        }
    }

    if (s->in_len > AR8030_STREAM_MAX_BUF) ar8030_stream_reset(s);
}
