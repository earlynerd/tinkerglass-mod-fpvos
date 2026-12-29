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
#define AR8030_CMD_KEYFRAME  0x20u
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
#define AR8030_AIR_MAXEXP    0x400u
#define AR8030_AIR_FLICKER   0x800u
#define AR8030_AIR_PWR400    0x1000u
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
    int8_t   low_setting; /* 1: its setting is low power while disarmed, 0: not, -1 = unknown (type 4, every 2 s) */
    int8_t   encoder;   /* 1: its video encoder runs, -1 = unknown */
    int8_t   paused;    /* 1: it holds the video back until told to start, -1 = unknown */
    uint8_t  no_picture; /* counts reads of the encoder that brought nothing */
    uint8_t  not_sent;   /* counts packets its radio did not take, 0..15 */
    uint64_t count;
    char     model[32];  /* what it calls itself: "BETAFPV P1 Air" (type 0x50, every 2 s); "": not said */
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
} ar8030_air_report;

typedef struct {
    ar8030_osd_screen screen;
    ar8030_air_report air;
    uint8_t           msp_buf[9 + AR8030_MSP_MAX_SIZE];
    size_t            msp_len;
    uint8_t           info[AR8030_INFO_MAX]; /* its info message, which may come in pieces */
    size_t            info_len;
    uint32_t          bad_screens, bad_other; /* MSP messages with a wrong checksum: the OSD's (182), the others */
} ar8030_osd_parser;

void     ar8030_osd_init(ar8030_osd_parser *p);
/* Returns 1 if one or more complete 53x20 OSD screens were decoded. */
int      ar8030_osd_push(ar8030_osd_parser *p, const uint8_t *data, size_t len);

/* Castagnoli CRC-32C (poly 0x82F63B78, init 0, no final XOR — matches air_message). */
uint32_t ar8030_crc32c_raw(const uint8_t *data, size_t len);

/* Build FE A5 ground->air command frame into `out`. Returns length or negative on error. */
int      ar8030_build_air_cmd(uint8_t seq, uint8_t command,
                              const uint8_t *payload, size_t payload_len,
                              uint8_t *out, size_t out_cap);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_AR8030_OSD_H */
