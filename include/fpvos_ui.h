/*
 * fpvos_ui.h — Native fpvOS in-goggle UI runtime for `fpvos_view join`.
 *
 * Encapsulates the GFX1 HUD overlay, Dynamic HUD mover thread (camera SEI IMU +
 * FC MSP_RAW_IMU), in-goggle fpvOS Menu, Stats page with scaled live video slot,
 * hardware button reader, buzzer alerts, and `hud.conf` persistence. Kept out of
 * `fpvos_join.c` so `fpvos_menu.h` and `fpvos_air_set.h` never share a TU.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_UI_H
#define FPVOS_UI_H

#include <stddef.h>
#include <stdint.h>

#include "ar8030_osd.h"
#include "ar8030_stream.h"
#include "fpvos_latency.h"
#include "fpvos_osd_link.h"
#include "video_out.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct fpvos_ui fpvos_ui;

typedef struct {
    int             session;
    int             live_tx;
    int             pairing;
    uint8_t         channel;
    const char     *data_dir;
    fpvos_osd_link *osd_link;
    int             picture_size; /* 60..100, as opened with fpvos_video_picture_size() */
} fpvos_ui_config;

typedef struct {
    int                 linked;
    uint8_t             channel;
    int                 width_mhz;
    int                 kbps;
    int                 quality;
    int                 fps;
    int                 mcs;        /* -99 if unknown */
    int                 link_kbps;
    float               latency_ms; /* < 0 if unknown */
    ar8030_picture_mode mode_seen;
    ar8030_air_report   air;
    ar8030_fc           fc;
    uint32_t            ap_peer;
    uint64_t            last_video_us;
    int                 width_default;
    uint64_t            osd_screens;
    uint64_t            osd_bad_screens;
    uint64_t            osd_bad_other;
} fpvos_ui_state;

enum {
    FPVOS_UI_ACT_NONE = 0,
    FPVOS_UI_ACT_SEND,    /* send air command (cmd, data, len) */
    FPVOS_UI_ACT_MOVE,    /* move air unit to channel (channel) */
    FPVOS_UI_ACT_BIND,    /* toggle pairing (FPVOS_END_BIND) */
    FPVOS_UI_ACT_SEARCH,  /* Find Air Unit requested */
    FPVOS_UI_ACT_STOP,    /* BACK on closed menu -> stop session */
    FPVOS_UI_ACT_RESTART  /* Picture Size changed -> restart with FPVOS_END_SETTING */
};

typedef struct {
    int     type;
    uint8_t cmd;
    uint8_t len;
    uint8_t data[16];
    int     channel;
} fpvos_ui_action;

/* Create UI state and load `hud.conf` (returns NULL on allocation failure). */
fpvos_ui *fpvos_ui_create(const fpvos_ui_config *cfg);

/* Start GFX1 overlay + HUD + Dynamic HUD threads. Returns 1 if active, 0 if unavailable. */
int fpvos_ui_start(fpvos_ui *u, fpvos_video_out *vout);

/* Nonzero while the native HUD owns the overlay and DJI's UI stays hidden unless busy. */
int fpvos_ui_active(const fpvos_ui *u);

/* Feed an OSD screen from the air unit (drawn on HUD when active, else forwarded to osd_link). */
void fpvos_ui_on_osd(fpvos_ui *u, const ar8030_osd_screen *s);

/* Feed raw MSP messages for Dynamic HUD gyro fallback (MSP_FC_VARIANT / MSP_RAW_IMU). */
void fpvos_ui_on_msp(fpvos_ui *u, uint16_t cmd, const uint8_t *payload, size_t len);

/* Feed an incoming video AU for camera-IMU SEI parsing (Dynamic HUD). */
void fpvos_ui_on_au(fpvos_ui *u, const uint8_t *annexb, size_t len, uint64_t now_us);

/* Record a displayed frame into the Stats screen history. */
void fpvos_ui_on_frame_shown(fpvos_ui *u, uint64_t pts_us, uint32_t dec_us, uint32_t panel_us,
                             const fpvos_lat_one *one, uint32_t lost, uint32_t skipped_total);

/* Push link/air/FC telemetry (4x/s; set tick_1hz=1 once a second for menu tick & air sync). */
void fpvos_ui_update(fpvos_ui *u, const fpvos_ui_state *st, int tick_1hz);

/* Poll next action requested by the user/menu (call every ~50 ms). Returns 1 if `act` is filled. */
int fpvos_ui_poll_action(fpvos_ui *u, fpvos_ui_action *act);

/* Nonzero if the HUD menu has overridden air power (bit 0) or standby (bit 1). */
int fpvos_ui_air_overrides(fpvos_ui *u);

/* Nonzero if Find Air Unit was triggered while unlinked. */
int fpvos_ui_searching(const fpvos_ui *u);
void fpvos_ui_set_searching(fpvos_ui *u, int ch_index);

/* Stop threads, emit pairing-failure tone if `pair_failed`, and free `u`. */
void fpvos_ui_stop(fpvos_ui *u, int pair_failed);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_UI_H */
