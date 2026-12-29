/*
 * ar8030_osd.c — fpvOS FE A5 telemetry/OSD parser and CRC-32C air command builder.
 *
 * Derived from apoorv1in/fpvDROID native/ar8030/osd.h & native/fpvos/reply_make.h
 * (GPL-2.0-or-later).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "ar8030_osd.h"
#include "fpvos_video.h"

#include <string.h>

static uint8_t crc8_dvb_s2(uint8_t crc, uint8_t v) {
    crc ^= v;
    for (int i = 0; i < 8; i++) {
        unsigned v2 = (unsigned)crc << 1;
        crc = (uint8_t)((crc & 0x80u) ? (v2 ^ 0xd5u) : v2);
    }
    return crc;
}

static int apply_osd_frame(ar8030_osd_parser *p, const uint8_t *payload, size_t size) {
    if (size < 3u || payload[0] != 0x35u) return 0;
    memset(p->screen.cell, 0, sizeof p->screen.cell);
    memset(p->screen.attr, 0, sizeof p->screen.attr);
    for (size_t i = 3u; i + 4u <= size;) {
        size_t total = payload[i];
        size_t row = payload[i + 1u];
        size_t col = payload[i + 2u];
        if (total < 4u || i + total > size) break;
        for (size_t k = 0u; k + 4u < total; k++) {
            if (row < (size_t)AR8030_OSD_ROWS && col + k < (size_t)AR8030_OSD_COLS) {
                p->screen.cell[row][col + k] = payload[i + 4u + k];
                p->screen.attr[row][col + k] = payload[i + 3u];
            }
        }
        i += total;
    }
    p->screen.count++;
    return 1;
}

static int msp_restart(ar8030_osd_parser *p, uint8_t v) {
    p->msp_len = 0u;
    if (v == '$') p->msp_buf[p->msp_len++] = v;
    return 0;
}

static int le16s(const uint8_t *d) { return (int16_t)(uint16_t)(d[0] | (unsigned)d[1] << 8); }

/* the flight mode from MSP_STATUS's flags, which are bits by position in the list MSP_BOXIDS answers with */
static void fc_mode(ar8030_fc *fc) {
    if (!fc->have_flags || !fc->n_boxes) return;
    int angle = 0, horizon = 0, failsafe = 0, rescue = 0;
    for (int i = 0; i < fc->n_boxes; i++) {
        if (!(fc->flags >> i & 1u)) continue;
        angle |= fc->box[i] == 1, horizon |= fc->box[i] == 2, failsafe |= fc->box[i] == 27, rescue |= fc->box[i] == 46;
    }
    memcpy(fc->mode, rescue ? "RESC" : failsafe ? "FAIL" : angle ? "ANGL" : horizon ? "HOR\0" : "ACRO", 5u);
}

static void take_fc(ar8030_fc *fc, unsigned func, const uint8_t *d, size_t n) {
    if (func == 130u && n >= 11u) { /* MSP_BATTERY_STATE */
        const int cv = d[9] | d[10] << 8;
        fc->cells = d[0];
        fc->pack_mv = cv ? cv * 10 : d[3] * 100;
        fc->amps_ca = le16s(d + 6);
        fc->batt_state = d[8];
        fc->heard |= AR8030_FC_BATT;
    } else if (func == 109u && n >= 4u) { /* MSP_ALTITUDE, cm */
        const int32_t cm = (int32_t)((uint32_t)d[0] | (uint32_t)d[1] << 8 | (uint32_t)d[2] << 16 | (uint32_t)d[3] << 24);
        fc->alt_dm = cm / 10;
        fc->heard |= AR8030_FC_ALT;
    } else if (func == 106u && n >= 14u) { /* MSP_RAW_GPS, speed in cm/s */
        fc->sats = d[1];
        fc->speed_kmh = (d[12] | d[13] << 8) * 36 / 1000;
        fc->heard |= AR8030_FC_GPS;
    } else if (func == 107u && n >= 4u) { /* MSP_COMP_GPS: distance home, m */
        fc->dist_m = d[0] | d[1] << 8;
        fc->heard |= AR8030_FC_HOME;
    } else if (func == 119u && n) { /* MSP_BOXIDS */
        fc->n_boxes = (uint8_t)(n < sizeof fc->box ? n : sizeof fc->box);
        memcpy(fc->box, d, fc->n_boxes);
        fc_mode(fc);
    } else if ((func == 101u || func == 150u) && n >= 10u) { /* MSP_STATUS; the first box is ARM */
        fc->flags = (uint32_t)d[6] | (uint32_t)d[7] << 8 | (uint32_t)d[8] << 16 | (uint32_t)d[9] << 24;
        fc->have_flags = 1;
        fc->armed = (int)(fc->flags & 1u);
        fc->heard |= AR8030_FC_MODE;
        fc_mode(fc);
    }
}

/* MSP v2 ($X) and v1 ($M). Returns 1 when a screen came of it. */
static int msp_feed_byte(ar8030_osd_parser *p, uint8_t v) {
    if (p->msp_len >= sizeof p->msp_buf) return msp_restart(p, v);
    p->msp_buf[p->msp_len++] = v;
    size_t n = p->msp_len;

    if ((n == 1u && v != '$') ||
        (n == 2u && v != 'X' && v != 'M') ||
        (n == 3u && v != '>' && v != '<')) {
        return msp_restart(p, v);
    }
    if (n < 6u) return 0;

    if (p->msp_buf[1] == 'M') { /* size, function, payload, XOR of those */
        const size_t size = p->msp_buf[3];
        if (n < 6u + size) return 0;
        uint8_t sum = 0u;
        for (size_t i = 3u; i + 1u < n; i++) sum ^= p->msp_buf[i];
        if (sum == p->msp_buf[n - 1u] && p->msp_buf[2] == '>') take_fc(&p->fc, p->msp_buf[4], p->msp_buf + 5u, size);
        if (sum == p->msp_buf[n - 1u]) p->air.serial_frames++;
        if (sum == p->msp_buf[n - 1u] && p->on_msp) p->on_msp(p->msp_buf[4], p->msp_buf + 5u, size, p->msp_ctx);
        p->msp_len = 0u;
        return 0;
    }
    if (n < 8u) return 0;

    size_t size = (size_t)p->msp_buf[6] | ((size_t)p->msp_buf[7] << 8);
    if (size > AR8030_MSP_MAX_SIZE) return msp_restart(p, v);
    if (n < 9u + size) return 0;

    uint8_t crc = 0u;
    for (size_t i = 3u; i + 1u < n; i++) crc = crc8_dvb_s2(crc, p->msp_buf[i]);
    uint16_t func = (uint16_t)((uint16_t)p->msp_buf[4] | ((uint16_t)p->msp_buf[5] << 8));
    int ok = 0;
    if (crc == p->msp_buf[n - 1u]) {
        p->air.serial_frames++;
        if (p->on_msp) p->on_msp((uint16_t)func, p->msp_buf + 8u, size, p->msp_ctx);
        if (func == 182u) ok = apply_osd_frame(p, p->msp_buf + 8u, size);
        else if (p->msp_buf[2] == '>') take_fc(&p->fc, func, p->msp_buf + 8u, size);
    } else if (func == 182u) {
        p->bad_screens++;
    } else {
        p->bad_other++;
    }
    p->msp_len = 0u;
    return ok;
}

void ar8030_osd_init(ar8030_osd_parser *p) {
    if (!p) return;
    memset(p, 0, sizeof *p);
    p->air.temp_c = AR8030_NO_TEMP;
    p->air.low_power = p->air.camera_off = p->air.encoder = p->air.paused = -1;
    p->air.low_setting = -1;
}

/* The value of a "key=value" line, if it is this key's */
static const char *value_of(const char *l, const char *e, const char *key) {
    const size_t n = strlen(key);
    return (size_t)(e - l) > n && !memcmp(l, key, n) && l[n] == '=' ? l + n + 1u : NULL;
}

/* printable text of a value, of the allowed characters if given */
static void copy_value(char *out, size_t cap, const char *v, const char *eol, const char *allowed) {
    size_t n = strlen(out);
    for (; v < eol && n + 1u < cap; v++)
        if (*v >= 32 && *v < 127 && (!allowed || strchr(allowed, *v))) out[n++] = *v;
    out[n] = 0;
}

static void add_modes(ar8030_air_report *a, const char *v, const char *eol) {
    const size_t n = strlen(a->modes);
    if (n && n + 1u < sizeof a->modes) {
        a->modes[n] = ',';
        a->modes[n + 1u] = 0;
    }
    copy_value(a->modes, sizeof a->modes, v, eol, "0123456789x@,");
}

/* "rotate,ev,wb,..." */
static uint32_t camera_has(const char *v, const char *e, uint16_t *menu_cam) {
    static const struct { const char *name; uint32_t bit; uint16_t mbit; } k_names[] = {
        { "rotate", AR8030_CAM_ROTATE, AR8030_CAM_ROTATE },
        { "scene", AR8030_CAM_SCENE, AR8030_CAM_SCENE },
        { "ev", AR8030_CAM_EV, AR8030_CAM_EV },
        { "wb", AR8030_CAM_WB, AR8030_CAM_WB | AR8030_CAM_WB_KELVIN },
        { "wb_lock", AR8030_CAM_WB_LOCK, AR8030_CAM_WB | AR8030_CAM_WB_LOCK },
        { "sat", AR8030_CAM_SAT, AR8030_CAM_SAT },
        { "contrast", AR8030_CAM_CONTRAST, AR8030_CAM_CONTRAST },
        { "sharpness", AR8030_CAM_SHARPNESS, AR8030_CAM_SHARPNESS },
        { "3dnr", AR8030_CAM_3DNR, AR8030_CAM_3DNR },
        { "focus", AR8030_CAM_FOCUS, AR8030_CAM_FOCUS },
    };
    uint32_t has = 0u;
    uint16_t cam = 0u;
    while (v < e) {
        const char *to = memchr(v, ',', (size_t)(e - v));
        if (!to) to = e;
        for (size_t i = 0u; i < sizeof k_names / sizeof k_names[0]; i++)
            if (strlen(k_names[i].name) == (size_t)(to - v) && !memcmp(v, k_names[i].name, (size_t)(to - v)))
                has |= k_names[i].bit, cam |= k_names[i].mbit;
        v = to + 1;
    }
    if (menu_cam) *menu_cam = cam;
    return has;
}

/* What the air unit is and has (kestrel-air's KA_MSG_INFO): "key=value" lines. Only a whole one counts, by its CRC */
static void info_read(ar8030_osd_parser *p, size_t body) {
    static const struct { const char *key; uint32_t bit; } k_flags[] = {
        { "maxexp", AR8030_AIR_MAXEXP }, { "antiflicker", AR8030_AIR_FLICKER }, { "pwr400", AR8030_AIR_PWR400 },
    };
    static const struct { const char *key; uint32_t flag; } k_mflags[] = {
        { "864p144", AR8030_AIR_864P144 }, { "1080p120", AR8030_AIR_1080P120 }, { "720p90", AR8030_AIR_720P90 },
        { "50fps", AR8030_AIR_50FPS }, { "pwr400", AR8030_AIR_PWR400 }, { "maxexp", AR8030_AIR_MAXEXP },
        { "antiflicker", AR8030_AIR_ANTIFLICKER },
    };
    ar8030_air_report *a = &p->air;
    const uint8_t *f = p->info, *end = f + 6u + body;
    const uint32_t crc = (uint32_t)end[1] | (uint32_t)end[2] << 8 | (uint32_t)end[3] << 16 | (uint32_t)end[4] << 24;
    if (ar8030_crc32c_raw(f, 7u + body) != crc) return;
    static const struct { const char *key; int need; } k_videos[] = {
        { "50fps", FPVOS_VIDEO_50 }, { "720p90", FPVOS_VIDEO_720P90 }, { "864p144", FPVOS_VIDEO_864P144 }, { "1080p120", FPVOS_VIDEO_1080P120 },
    };
    int listed = 0, named = 0;
    uint32_t wide = 0u, narrow = 0u, keys = 0u; /* 16:9, 4:3 */
    a->have_info = 1;
    a->has = a->flags = a->run = 0u;
    a->camera = 0u;
    a->strips = a->strips_now = 0u;
    a->camlock = 0.0f;
    a->videos_listed = 0;
    a->os[0] = a->version[0] = a->radio_fw[0] = a->sensor[0] = a->radio[0] = a->kernel[0] = a->modes[0] = a->fov[0] = 0;
    for (const char *l = (const char *)f + 7, *stop = (const char *)end; l < stop;) {
        const char *e = memchr(l, '\n', (size_t)(stop - l)), *v;
        if (!e) e = stop;
        if ((v = value_of(l, e, "model"))) {
            const size_t size = (size_t)(e - v) < sizeof a->model ? (size_t)(e - v) : sizeof a->model - 1u;
            for (size_t i = 0u; i < size; i++) a->model[i] = v[i] >= 0x20 && v[i] < 0x7f ? v[i] : '?';
            a->model[size] = 0;
            named = 1;
        } else if ((v = value_of(l, e, "os"))) {
            copy_value(a->os, sizeof a->os, v, e, NULL);
        } else if ((v = value_of(l, e, "ver"))) {
            copy_value(a->version, sizeof a->version, v, e, NULL);
        } else if ((v = value_of(l, e, "radiofw"))) {
            copy_value(a->radio_fw, sizeof a->radio_fw, v, e, NULL);
        } else if ((v = value_of(l, e, "sensor"))) {
            copy_value(a->sensor, sizeof a->sensor, v, e, NULL);
        } else if ((v = value_of(l, e, "radio"))) {
            copy_value(a->radio, sizeof a->radio, v, e, NULL);
        } else if ((v = value_of(l, e, "kernel"))) {
            copy_value(a->kernel, sizeof a->kernel, v, e, NULL);
        } else if ((v = value_of(l, e, "fov"))) {
            copy_value(a->fov, sizeof a->fov, v, e, NULL);
        } else if ((v = value_of(l, e, "board"))) {
            unsigned board = 0u;
            for (; v < e && *v >= '0' && *v <= '9' && board < 6000u; v++) board = board * 10u + (unsigned)(*v - '0');
            a->board = (uint16_t)board;
        } else if ((v = value_of(l, e, "cam_ctrl"))) {
            uint16_t cam = 0u;
            a->has |= camera_has(v, e, &cam);
            a->camera |= cam;
            listed = 1;
        } else if ((v = value_of(l, e, "run"))) {
            for (; v < e; v++) a->run = a->run << 4 | (uint32_t)(*v >= '0' && *v <= '9' ? *v - '0' : *v >= 'a' && *v <= 'f' ? *v - 'a' + 10 : 0);
        } else if ((v = value_of(l, e, "strips"))) { /* "now/most" */
            if (e - v == 3 && v[0] >= '1' && v[0] <= '9' && v[1] == '/' && v[2] >= '1' && v[2] <= '9') {
                a->strips_now = (uint8_t)(v[0] - '0');
                a->strips = (uint8_t)(v[2] - '0');
            }
        } else if ((v = value_of(l, e, "camlock"))) {
            float part = 1.0f;
            int point = 0;
            for (; v < e && (*v == '.' || (*v >= '0' && *v <= '9')); v++) {
                if (*v == '.') point = 1;
                else if (point) a->camlock += (part *= 0.1f) * (float)(*v - '0');
                else if (a->camlock < 1000.0f) a->camlock = a->camlock * 10.0f + (float)(*v - '0');
            }
        } else if ((v = value_of(l, e, "modes"))) {
            wide = fpvos_video_list(v, e);
            add_modes(a, v, e);
            a->videos_listed = 1;
        } else if ((v = value_of(l, e, "4x3"))) {
            narrow = fpvos_video_list(v, e);
            add_modes(a, v, e);
        } else {
            for (size_t i = 0u; i < sizeof k_flags / sizeof k_flags[0]; i++)
                if ((v = value_of(l, e, k_flags[i].key)) && *v == '1') a->has |= k_flags[i].bit;
            for (size_t i = 0u; i < sizeof k_mflags / sizeof k_mflags[0]; i++)
                if ((v = value_of(l, e, k_mflags[i].key)) && *v == '1') a->flags |= k_mflags[i].flag;
            for (size_t i = 0u; i < sizeof k_videos / sizeof k_videos[0]; i++)
                if ((v = value_of(l, e, k_videos[i].key)) && *v == '1') keys |= fpvos_video_need(k_videos[i].need);
        }
        l = e + 1;
    }
    a->videos = narrow | (a->videos_listed ? wide : keys);
    a->models += (uint32_t)named;
    if (!listed && !strstr(a->model, "P1 Air")) {
        a->has |= AR8030_CAM_UNLISTED; /* (a P1 Air that lists none applies none) */
        a->camera |= AR8030_CAM_UNLISTED | AR8030_CAM_WB_KELVIN;
    }
    a->infos++;
}

/* Type 3 settings report from the air unit */
static void take_settings(ar8030_air_report *a, const uint8_t *pl, size_t len) {
    const uint8_t *b = pl + 1;
    a->have_settings = 1;
    a->ev_x10 = (int8_t)b[9];
    a->scene = b[10];
    a->saturation = b[11];
    a->sharpness = b[12];
    a->awb = (int16_t)((uint16_t)b[13] | (uint16_t)b[14] << 8);
    a->angle = b[15];
    a->image_ratio = b[16];
    a->width = (uint16_t)((uint16_t)b[17] | (uint16_t)b[18] << 8);
    a->height = (uint16_t)((uint16_t)b[19] | (uint16_t)b[20] << 8);
    a->fps = b[21];
    a->focus = b[22];
    a->width1 = (uint16_t)((uint16_t)b[23] | (uint16_t)b[24] << 8);
    a->height1 = (uint16_t)((uint16_t)b[25] | (uint16_t)b[26] << 8);
    a->fps1 = b[27];
    a->dnr = b[35];
    a->flicker = b[44];
    a->strategy = (uint8_t)(b[47] & 0x0fu);
    a->contrast = (uint8_t)(b[47] >> 4);
    for (size_t i = 50u; i + 2u < len; i += pl[i]) {
        if (pl[i] < 3u || i + pl[i] > len) break;
        if (pl[i + 1u] == 0x11u) a->have_prj = 1, a->prj = pl[i + 2u];
        if (pl[i + 1u] == 0x11u && pl[i + 2u] == 7u) a->board = 472u;
        if (pl[i + 1u] == 0x14u) a->have_rf_hw = 1, a->rf_hw = pl[i + 2u];
    }
}

/* It is longer than a packet may be: gathered on the side, so that a lost piece costs nothing else. The next one comes 2 s later */
static void info_push(ar8030_osd_parser *p, const uint8_t *d, size_t n) {
    if (n >= 6u && d[0] == 0xfeu && d[1] == 0xa5u && d[2] == (uint8_t)(d[3] + d[4] + d[5])) p->info_len = 0u; /* another message: the rest got lost */
    for (size_t i = 0u; i < n;) {
        if (!p->info_len) {
            while (i + 7u <= n && !(d[i] == 0xfeu && d[i + 1u] == 0xa5u && d[i + 6u] == 0x50u && d[i + 2u] == (uint8_t)(d[i + 3u] + d[i + 4u] + d[i + 5u]))) i++;
            if (i + 7u > n) return;
        }
        const uint8_t *h = p->info_len ? p->info : d + i;
        const size_t body = (size_t)((uint32_t)h[4] | (uint32_t)h[5] << 8) >> 4, all = body + 11u;
        if (all > sizeof p->info) {     /* (only at its beginning) */
            i += 7u;
            continue;
        }
        const size_t left = all - p->info_len, take = left < n - i ? left : n - i;
        memcpy(p->info + p->info_len, d + i, take);
        p->info_len += take;
        i += take;
        if (p->info_len < all) return;
        p->info_len = 0u;
        info_read(p, body);
    }
}

int ar8030_osd_push(ar8030_osd_parser *p, const uint8_t *d, size_t n) {
    if (!p || !d) return 0;
    int fresh = 0;
    info_push(p, d, n);
    for (size_t i = 0u; i + 11u <= n;) {
        if (d[i] != 0xfeu || d[i + 1u] != 0xa5u) {
            i++;
            continue;
        }
        size_t len = (size_t)((uint32_t)d[i + 4u] | ((uint32_t)d[i + 5u] << 8)) >> 4;
        uint8_t type = d[i + 6u];
        if (type == 5u && len >= 34u && i + 21u <= n) {
            int t = (int)(int8_t)d[i + 7u];
            p->air.temp_c = (t == 0 || t == 127) ? AR8030_NO_TEMP : t;
            p->air.power = (uint16_t)((uint16_t)d[i + 15u] | ((uint16_t)d[i + 16u] << 8));
            if (len >= 31u && i + 37u <= n && d[i + 36u] != 0u) {
                float cur = (float)d[i + 36u] / 4.0f;
                p->air.dbm4 = d[i + 36u];
                p->air.dbm = (p->air.dbm != 0.0f) ? (p->air.dbm + (cur - p->air.dbm) / 4.0f) : cur;
            }
            p->air.low_power = (len >= 30u && i + 36u <= n) ? (int8_t)(d[i + 35u] & 1u) : (int8_t)-1;
            p->air.camera_off = (len >= 30u && i + 36u <= n) ? (int8_t)(d[i + 35u] >> 3 & 1u) : (int8_t)-1;
            const int state = len >= 30u && i + 36u <= n;
            p->air.encoder = state ? (int8_t)(d[i + 35u] >> 1 & 1u) : (int8_t)-1;
            p->air.paused = state ? (int8_t)(d[i + 35u] >> 2 & 1u) : (int8_t)-1;
            if (len >= 39u && i + 45u <= n) {
                p->air.no_picture = d[i + 43u];
                p->air.not_sent = d[i + 44u] & 15u;
            }
            p->air.count++;
            i += 7u + len;
        } else if (type == 4u && len >= 16u && i + 22u <= n) {
            p->air.low_setting = (int8_t)(d[i + 21u] & 1u);
            const uint8_t *v = d + i + 6u; /* v[0]: the command */
            const int ka = v[1] == 'K' && v[2] == 'A';
            p->air.features = ka ? v[4] : 0u;
            p->air.have_version = 1;
            p->air.hw = v[5];
            for (size_t k = 0u; k < 3u; k++) p->air.sw[k] = (uint16_t)(v[9u + 2u * k] | v[10u + 2u * k] << 8);
            p->air.chipid = ka ? 0u : (uint32_t)v[1] | (uint32_t)v[2] << 8 | (uint32_t)v[3] << 16 | (uint32_t)v[4] << 24;
            p->air.fine_power = ka && (v[4] & 0x80u);
            p->air.p864 = ka && (v[4] & 0x40u);
            p->air.versions++;
            i += 7u + len;
        } else if (type == 3u && len >= 50u && i + 6u + len <= n) {
            take_settings(&p->air, d + i + 6u, len);
            i += 6u + len;
        } else if (type == 2u && len && i + 7u + len <= n) {
            /* the length counts the type byte: taking one more puts a 0 into every screen longer than one message */
            p->air.serial_bytes += (uint32_t)(len - 1u);
            for (size_t k = 0u; k + 1u < len; k++) fresh |= msp_feed_byte(p, d[i + 7u + k]);
            i += 7u + len;
        } else {
            i += 2u;
        }
    }
    return fresh;
}

uint32_t ar8030_crc32c_raw(const uint8_t *data, size_t len) {
    uint32_t c = 0u;
    for (size_t i = 0u; i < len; i++) {
        c ^= data[i];
        for (int b = 0; b < 8; b++) {
            c = (c & 1u) ? ((c >> 1) ^ 0x82f63b78u) : (c >> 1);
        }
    }
    return c;
}

int ar8030_build_air_cmd(uint8_t seq, uint8_t command,
                         const uint8_t *payload, size_t payload_len,
                         uint8_t *out, size_t out_cap) {
    if (!out || (payload_len > 0u && !payload) || payload_len > 88u) return -1;
    size_t body_len = 7u + payload_len + 1u; /* FE A5 chk seq len_lo len_hi cmd [payload] 0 */
    size_t total = body_len + 4u;            /* + CRC-32C */
    if (out_cap < total) return -2;

    uint32_t n_field = (uint32_t)(payload_len + 1u) << 4;
    out[0] = 0xfeu;
    out[1] = 0xa5u;
    out[2] = (uint8_t)((seq + (n_field & 0xffu) + ((n_field >> 8) & 0xffu)) & 0xffu);
    out[3] = seq;
    out[4] = (uint8_t)(n_field & 0xffu);
    out[5] = (uint8_t)((n_field >> 8) & 0xffu);
    out[6] = command;
    if (payload_len > 0u) memcpy(out + 7u, payload, payload_len);
    out[7u + payload_len] = 0u;

    uint32_t crc = ar8030_crc32c_raw(out, body_len);
    out[body_len + 0u] = (uint8_t)(crc & 0xffu);
    out[body_len + 1u] = (uint8_t)((crc >> 8) & 0xffu);
    out[body_len + 2u] = (uint8_t)((crc >> 16) & 0xffu);
    out[body_len + 3u] = (uint8_t)((crc >> 24) & 0xffu);
    return (int)total;
}

static const uint8_t k_config[AR8030_CONFIG_LEN] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0x80, 0x07, 0x38, 0x04, 120, 0, 0x80, 0x07, 0x38, 0x04, 60, 3, 3,
    1, 0, 0, 0, 0, 1, 0, 0, 5, 5, 0, 5, 1, 0, 0, 0, 0, 0, 1, 3, 0x10, 0, 7, 0x15, 2, 0x30, 0, 0, 0,
};

void ar8030_config_default(ar8030_config *c) {
    memset(c, 0, sizeof *c);
    c->width1 = 1920u;
    c->height1 = 1080u;
    c->fps1 = 60u;
    c->image_ratio = 1u;
}

void ar8030_config_reported(ar8030_config *c, const ar8030_air_report *a) {
    if (!a->have_settings) return;
    c->ev_x10 = a->ev_x10;
    c->scene = a->scene;
    c->saturation = a->saturation;
    c->sharpness = a->sharpness;
    c->contrast = a->contrast;
    c->awb = a->awb;
    c->angle = a->angle;
    c->image_ratio = a->image_ratio;
    c->focus = a->focus;
    c->flicker = a->flicker;
    c->strategy = a->strategy;
    if (a->width1 && a->height1 && a->fps1) c->width1 = a->width1, c->height1 = a->height1, c->fps1 = a->fps1;
}

static void put_le(uint8_t *p, uint32_t v, unsigned n) {
    for (unsigned i = 0u; i < n; i++) p[i] = (uint8_t)(v >> (8u * i));
}

int ar8030_build_config(uint8_t seq, const ar8030_config *c, uint32_t unix_s, uint32_t unix_us, uint8_t *out, size_t out_cap) {
    uint8_t p[AR8030_CONFIG_LEN];
    if (!c || !c->power_mw || !c->width || !c->height || !c->fps) return -3;
    memcpy(p, k_config, sizeof p);
    put_le(p + 1, unix_s, 4u);
    put_le(p + 5, unix_us, 4u);
    p[9] = (uint8_t)c->ev_x10;
    p[10] = c->scene;
    p[11] = c->saturation;
    p[12] = c->sharpness;
    put_le(p + 13, (uint16_t)c->awb, 2u);
    p[15] = c->angle;
    p[16] = c->image_ratio;
    put_le(p + 17, c->width, 2u);
    put_le(p + 19, c->height, 2u);
    p[21] = c->fps;
    p[22] = c->focus;
    put_le(p + 23, c->width1, 2u);
    put_le(p + 25, c->height1, 2u);
    p[27] = c->fps1;
    p[44] = c->flicker;
    put_le(p + 45, c->power_mw, 2u);
    p[47] = (uint8_t)((c->strategy & 0x0fu) | (c->contrast & 0x0fu) << 4);
    return ar8030_build_air_cmd(seq, AR8030_CMD_CONFIG, p, sizeof p, out, out_cap);
}

static int osd_number(const uint8_t *row, int end) {
    int i = end;
    while (i > 0 && ((row[i - 1] >= '0' && row[i - 1] <= '9') || row[i - 1] == '.')) i--;
    int v = 0, places = -1, digits = 0;
    for (; i < end; i++) {
        if (row[i] == '.') places = 0;
        else if (places < 2 && v < 1000000) v = v * 10 + (row[i] - '0'), digits++, places += places >= 0;
    }
    for (int k = places < 0 ? 0 : places; k < 2; k++) v *= 10;
    return digits ? v : -1;
}

ar8030_osd_figures ar8030_osd_read(const ar8030_osd_screen *s) {
    ar8030_osd_figures f = { -1, -1, -1, 0 };
    for (int r = 0; r < AR8030_OSD_ROWS; r++) {
        const uint8_t *row = s->cell[r];
        char line[AR8030_OSD_COLS + 1];
        for (int c = 0; c < AR8030_OSD_COLS; c++) line[c] = row[c] >= 32u && row[c] <= 126u ? (char)row[c] : ' ';
        line[AR8030_OSD_COLS] = 0;
        if (strstr(line, "LAND NOW")) f.warn = 2;
        else if (strstr(line, "LOW BATTERY") && f.warn < 1) f.warn = 1;
        for (int c = 0; c < AR8030_OSD_COLS; c++) {
            if (row[c] == 0x06u) {
                const int v = osd_number(row, c);
                if (v >= 0 && v * 10 > f.volt_mv) f.volt_mv = v * 10;
                if (s->attr[r][c] & 0x40u) {
                    const int w = (s->attr[r][c] & 3u) == 3u ? 2 : 1;
                    if (w > f.warn) f.warn = w;
                }
            } else if (row[c] == 0x9au) {
                const int v = osd_number(row, c);
                if (v >= 0) f.amps_ca = v;
            } else if (row[c] == 0x7bu) {
                int v = -1;
                for (int i = c + 1; i < AR8030_OSD_COLS && ((row[i] >= '0' && row[i] <= '9') || row[i] == ':'); i++)
                    v = row[i] == ':' ? -1 : (v < 0 ? 0 : v < 1000 ? v * 10 : v) + (row[i] - '0');
                if (v >= 0) f.rc_lq = v;
            }
        }
    }
    return f;
}
