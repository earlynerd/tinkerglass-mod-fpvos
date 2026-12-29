/*
 * ar8030_osd.h — fpvOS FE A5 telemetry/OSD parser and CRC-32C air command builder.
 *
 * Telemetry (air -> ground, FE A5 envelope):
 *   - Type 2: Betaflight MSP v2 stream (cmd 182, 0x35 full-screen 53x20 DisplayPort)
 *   - Type 4: Air unit version, and its standby setting
 *   - Type 5: Air unit periodic report (SoC temp, TX power setting, TSSI dBm, standby)
 *   - Type 0x50: what it is and has, "key=value" lines (kestrel-air)
 *
 * Commands (ground -> air, FE A5 + CRC-32C envelope):
 *   - 0x08 video mode, 0x20 keyframe, 0x22 TX power, 0x23 standby, 0x24 width (4=10MHz, 5=20MHz),
 *     0x25 rate strategy, 0x28 start video
 *
 * Derived from apoorv1in/fpvDROID native/ar8030/osd.h & native/fpvos/reply_make.h
 * (GPL-2.0-or-later) and gehee/kestrel-gnd.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_AR8030_OSD_H
#define FPVOS_AR8030_OSD_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define AR8030_OSD_COLS      53
#define AR8030_OSD_ROWS      20
#define AR8030_NO_TEMP       (-1000)
#define AR8030_MSP_MAX_SIZE  8192u
#define AR8030_INFO_MAX      1152u /* kestrel-air sends 1024 at most, and 11 around it */

/* Ground -> air FE A5 command IDs */
#define AR8030_CMD_VIDEO_MODE 0x08u /* payload: channel (0: live view), u16 LE width, height, u8 pictures a second. It is kept there */
#define AR8030_CMD_CONFIG     0x10u /* payload: AR8030_CONFIG_LEN bytes, ar8030_build_config() */
#define AR8030_CMD_KEYFRAME   0x20u
#define AR8030_CMD_MOVE      0x21u /* payload: 1: it hops by itself, else 0; 0; u32 LE kHz. It is not kept over a restart */
#define AR8030_CMD_POWER     0x22u /* payload: u16 LE mW, one of its levels. It is kept there */
#define AR8030_CMD_STANDBY   0x23u /* payload: 1 = low power while disarmed, 0 = not. It is kept there */
#define AR8030_CMD_WIDTH     0x24u /* payload: 4 = 10 MHz, 5 = 20 MHz */
#define AR8030_CMD_STRATEGY  0x25u
#define AR8030_CMD_START_VID 0x28u
#define AR8030_CMD_STRIPS    0x44u /* payload: u8, the strips a picture is sent in, 1: whole. kestrel-air with strips= in its info */
#define AR8030_CMD_CAM_LOCK  0x46u /* payload: u8 on, u32 LE a frame in us x 256, u32 LE the low half of a capture time, both by its clock. With camlock= */
#define AR8030_CMD_CHAN_LIST 0x29u /* payload: u32 LE kHz each, the channels it may move to */
/* the camera's and the encoder's are in fpvos_air_set.h */

/* The camera settings an air unit applies (its info's cam_ctrl=) */
#define AR8030_CAM_ROTATE    0x001u
#define AR8030_CAM_SCENE     0x002u
#define AR8030_CAM_EV        0x004u
#define AR8030_CAM_WB        0x008u /* auto and kelvin */
#define AR8030_CAM_WB_LOCK   0x010u
#define AR8030_CAM_SAT       0x020u
#define AR8030_CAM_CONTRAST  0x040u
#define AR8030_CAM_SHARPNESS 0x080u
#define AR8030_CAM_3DNR      0x100u
#define AR8030_CAM_FOCUS     0x200u
/* and what else its info says it has (key=1) */
#define AR8030_AIR_MAXEXP      0x400u
#define AR8030_AIR_FLICKER     0x800u
#define AR8030_AIR_ANTIFLICKER AR8030_AIR_FLICKER
#define AR8030_AIR_PWR400      0x1000u
#define AR8030_AIR_864P144     0x2000u
#define AR8030_AIR_1080P120    0x4000u
#define AR8030_AIR_720P90      0x8000u
#define AR8030_AIR_50FPS       0x10000u
#define AR8030_CAM_WB_KELVIN   0x2000u
/* one that lists no camera settings has all of them but the lock */
#define AR8030_CAM_UNLISTED  0x3efu

/* Feature bits of its version message */
#define AR8030_FEAT_CAM_IMU    0x04u /* the camera's IMU samples come with the pictures */
#define AR8030_FEAT_864P120    0x40u
#define AR8030_FEAT_PWR_LEVELS 0x80u

typedef struct {
    uint8_t  cell[AR8030_OSD_ROWS][AR8030_OSD_COLS];
    uint8_t  attr[AR8030_OSD_ROWS][AR8030_OSD_COLS]; /* DisplayPort attribute; the low 2 bits are the font page */
    uint64_t count;
} ar8030_osd_screen;

typedef struct {
    int      temp_c;    /* AR8030_NO_TEMP if invalid */
    uint16_t power;     /* configured power setting */
    float    dbm;       /* smoothed TSSI dBm, 0 if unreported */
    uint8_t  dbm4;      /* the last one as it came, 1/4 dBm */
    int8_t   low_power; /* 1 = standby/low-power, 0 = normal, -1 = unknown */
    int8_t   camera_off; /* 1: it has switched its camera off for the heat, 0: not, -1 = unknown */
    int8_t   low_setting; /* 1: its setting is low power while disarmed, 0: not, -1 = unknown (type 4, every 2 s) */
    int8_t   encoder;   /* 1: its video encoder runs, -1 = unknown */
    int8_t   paused;    /* 1: it holds the video back until told to start, -1 = unknown */
    uint8_t  no_picture; /* counts reads of the encoder that brought nothing */
    uint8_t  not_sent;   /* counts packets its radio did not take, 0..15 */
    uint8_t  features;   /* kestrel-air's feature bits, from its version message */
    /* from its version message, as stock shows them */
    uint8_t  have_version;
    uint8_t  hw;        /* board-ID version, 0: not said */
    uint16_t sw[3];     /* the stock firmware's version */
    uint32_t chipid;    /* 0: kestrel-air does not give one */
    /* from its settings report (type 3) */
    uint8_t  have_rf_hw, rf_hw;
    uint8_t  have_prj, prj; /* the model number */
    uint8_t  have_settings;
    int8_t   ev_x10;
    uint8_t  scene, saturation, sharpness, angle, focus, dnr, contrast, fps;
    int16_t  awb;        /* 0: auto, kelvin, -1: locked */
    uint16_t width, height;
    uint8_t  image_ratio, fps1, flicker, strategy;
    uint16_t width1, height1; /* its second channel */
    /* from its info message (type 0x50) */
    uint8_t  have_info;
    uint32_t flags;      /* AR8030_AIR_* */
    uint16_t camera;     /* AR8030_CAM_*: the settings it applies */
    uint16_t board;      /* 482: Lite, 472: Lite+, 4722: Nexus X5, 4861: GT Pro, 0: not said */
    char     model[32], os[24], version[24], radio_fw[16], sensor[24], radio[24], kernel[32];
    char     modes[256]; /* the video modes it runs, "1920x1080@60,...", 4:3 ones too; empty: not said */
    char     fov[192];   /* "1920x1080@60:73,...": the share of the sensor's width each mode takes */
    uint32_t models;     /* so often it said that */
    uint32_t infos;      /* its info messages, the model is in most */
    uint32_t has;        /* AR8030_CAM_*, AR8030_AIR_*: from the last one */
    uint32_t run;        /* new at each of its starts, 0: not said */
    uint32_t versions;   /* its version messages (type 4) */
    int8_t   fine_power; /* 1: it has the levels of 150, 200 and 316 mW, from the last one */
    int8_t   p864;       /* 1: it has 864p at 120, from the last one too */
    uint32_t videos;     /* the video modes its last info lists or has a key for, by the rows of fpvos_video.h */
    uint8_t  strips, strips_now; /* the most strips it can send a picture in, and how many it does; 0: it says nothing of them. From the last info */
    float    camlock;    /* the most pictures a second its camera makes when it is held to a screen, 0: it cannot. From the last info */
    int8_t   videos_listed; /* 1: that is all of its 16:9 ones, 0: it has the usual ones as well */
    /* the flight controller's serial data as the air unit sends it on */
    uint32_t serial_frames, serial_bytes;
    uint8_t  serial_live; /* the reader's: frames came since it last looked */
    uint32_t serial_fps, serial_bps; /* the reader's: frames and bytes in its last second */
    uint64_t count;
} ar8030_air_report;

/* The air unit's project number, as fpvOS has them (kestrel-gnd system/air/power.hpp). The P1 Air has none of its own:
 * its info names it. 0: not said */
enum { AR8030_PRJ_LITE = 4, AR8030_PRJ_GT_PRO = 5, AR8030_PRJ_LITE_PLUS = 7, AR8030_PRJ_NEXUS_X5 = 10, AR8030_PRJ_P1 = 100 };
static inline int ar8030_air_prj(const ar8030_air_report *a) {
    if (strstr(a->model, "P1 Air")) return AR8030_PRJ_P1;
    if (a->have_prj && a->prj) return a->prj;
    switch (a->board) {
    case 482: return AR8030_PRJ_LITE;
    case 472: return AR8030_PRJ_LITE_PLUS;
    case 4722: return AR8030_PRJ_NEXUS_X5;
    case 4861: return AR8030_PRJ_GT_PRO;
    default: return 0;
    }
}

/* A GT Pro's radio levels are 2 dB under the other Ascents' for the same power: what to add to its dBm */
static inline int ar8030_air_scale_db(const ar8030_air_report *a) { return ar8030_air_prj(a) == AR8030_PRJ_GT_PRO ? 2 : 0; }

/* What the flight controller answers to the air unit's MSP polls, where the air unit sends that on. */
#define AR8030_FC_BATT  1u
#define AR8030_FC_ALT   2u
#define AR8030_FC_GPS   4u
#define AR8030_FC_HOME  8u
#define AR8030_FC_MODE  16u /* and whether it is armed */
typedef struct {
    unsigned heard;          /* AR8030_FC_*: came since the reader last cleared this */
    int      cells, pack_mv, amps_ca; /* MSP_BATTERY_STATE; amps in 0.01 A */
    int      alt_dm, speed_kmh, sats, dist_m;
    int      armed;
    char     mode[5];        /* "ACRO", "ANGL", ...; empty: not known yet */
    uint32_t flags;
    uint8_t  have_flags, n_boxes, box[32];
    uint8_t  batt_state;     /* MSP_BATTERY_STATE: 1 warning, 2 critical */
} ar8030_fc;

typedef void (*ar8030_msp_cb)(uint16_t cmd, const uint8_t *payload, size_t len, void *ctx);

typedef struct {
    ar8030_osd_screen screen;
    ar8030_air_report air;
    ar8030_fc         fc;
    uint8_t           msp_buf[9 + AR8030_MSP_MAX_SIZE];
    size_t            msp_len;
    uint8_t           info[AR8030_INFO_MAX]; /* its info message, which may come in pieces */
    size_t            info_len;
    /* every MSP message with a right checksum, as it came; NULL: nobody wants them. Set after ar8030_osd_init(). */
    ar8030_msp_cb     on_msp;
    void             *msp_ctx;
    uint32_t          bad_screens, bad_other; /* MSP messages with a wrong checksum: the OSD's (182), the others */
} ar8030_osd_parser;

/* The figures the flight controller has on its OSD, by the Betaflight symbol next to each: what the HUD shows of them
 * then changes with the OSD, not with the polls of the same values. -1: not on the screen. */
typedef struct {
    int volt_mv; /* the highest voltage shown: the pack's, where that is on screen, else a cell's */
    int amps_ca; /* 0.01 A */
    int rc_lq;   /* the radio control's link quality, percent */
    int warn;    /* the battery warning on screen: 1 low, 2 critical, 0 none */
} ar8030_osd_figures;
ar8030_osd_figures ar8030_osd_read(const ar8030_osd_screen *s);

void     ar8030_osd_init(ar8030_osd_parser *p);
/* Returns 1 if one or more complete 53x20 OSD screens were decoded. */
int      ar8030_osd_push(ar8030_osd_parser *p, const uint8_t *data, size_t len);

/* Castagnoli CRC-32C (poly 0x82F63B78, init 0, no final XOR — matches air_message). */
uint32_t ar8030_crc32c_raw(const uint8_t *data, size_t len);

/* Build FE A5 ground->air command frame into `out`. Returns length or negative on error. */
int      ar8030_build_air_cmd(uint8_t seq, uint8_t command,
                              const uint8_t *payload, size_t payload_len,
                              uint8_t *out, size_t out_cap);

/* The air unit's video configuration, as stock sends it at every link-up (and kestrel-gnd after it): the mode of both
 * channels, the camera's settings and the power. */
#define AR8030_CONFIG_LEN 59u
typedef struct {
    uint16_t width, height, width1, height1;
    uint8_t  fps, fps1;
    int8_t   ev_x10;
    uint8_t  scene, saturation, sharpness, contrast, angle, image_ratio, focus, flicker, strategy;
    int16_t  awb;
    uint16_t power_mw; /* has no default: stock's frame says 500 mW AUTO */
} ar8030_config;

void     ar8030_config_default(ar8030_config *c);
void     ar8030_config_reported(ar8030_config *c, const ar8030_air_report *a);
int      ar8030_build_config(uint8_t seq, const ar8030_config *c, uint32_t unix_s, uint32_t unix_us, uint8_t *out, size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR8030_OSD_H */
