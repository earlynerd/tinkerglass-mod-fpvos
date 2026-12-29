/*
 * video_out.h — DJI Goggles 3 VC8000D hardware H.265 decode + zero-copy VIDEO0
 * scan-out + core.display GUI-hide lease.
 *
 * Uses dlopen() on libduml_hal.so and libduml_vcodec.so (same path as
 * tinkerglass mods/pcdisplay/bridge/{hwdec,dispout}.c) so zero vendor headers
 * or binaries are needed at build time.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_VIDEO_OUT_H
#define FPVOS_VIDEO_OUT_H

#include <stddef.h>
#include <stdint.h>

#include "fpvos_layers.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FPVOS_CODEC_H264 0
#define FPVOS_CODEC_HEVC 1

typedef struct fpvos_video_out fpvos_video_out;

#define FPVOS_STRIPS_MAX 4

/* "Picture Size": pictures opened from now on are this many percent of the panel's */
void fpvos_video_picture_size(int percent);

/* Open VC8000D hardware decoder + VIDEO0 display plane (VOP0) and acquire the
 * core.display gui_hide lease so the picture is visible beneath the UI. 1280x720 or 864p is enlarged to the whole panel.
 * strips: how many a picture comes in (2..FPVOS_STRIPS_MAX), else whole ones. Then the decoders open only with the first pictures, of one kind or
 * the other: one that opens beside another that already decodes has restarted the goggles (fpvos_strips_gate.h).
 * hide_gui: 0 no lease. While the UI shows it gets all the buttons.
 * Returns NULL on failure (e.g. non-goggles host or display unavailable). */
fpvos_video_out *fpvos_video_open(int codec, int width, int height, int hide_gui, int strips);

/* DJI's UI over the picture: hidden (no button reaches it), shown, or unseen: invisible, but with the buttons the lease
 * does not keep, so that down still opens its quick bar. */
enum { FPVOS_UI_HIDDEN, FPVOS_UI_SHOWN, FPVOS_UI_UNSEEN };
void fpvos_video_show_ui(fpvos_video_out *v, int ui);

/* The buttons the lease keeps from DJI's UI: none; OK (which opens the menu), back and up; or all six for an open menu, which
 * also hides the UI. */
enum { FPVOS_KEYS_NONE, FPVOS_KEYS_OK, FPVOS_KEYS_MENU };
void fpvos_video_claim_keys(fpvos_video_out *v, int keys);

/* A panel-sized layer over the video, under DJI's UI: open it once, then give it whole pictures of 1920x1080 pixels,
 * 0xAARRGGBB with straight alpha, a few a second at most. -1: not available. One thread only. */
int fpvos_video_overlay_open(fpvos_video_out *v);
int fpvos_video_overlay_show(fpvos_video_out *v, const uint32_t *argb);
/* The same, where argb differs from the picture given last only within `dirty`: only that is copied. */
int fpvos_video_overlay_show_dirty(fpvos_video_out *v, const uint32_t *argb, const fpvos_ink *dirty);

/* Submit one Annex-B Access Unit (H.265/H.264 NAL units with 00 00 00 01). */
int fpvos_video_submit_au(fpvos_video_out *v, const uint8_t *au, size_t len, uint64_t pts_us);

/* Strip k's access unit, for pictures in strips: each strip is an H.265 stream with a decoder of its own, and the 2D engine puts the decoded ones
 * together. overlap: rows coded past each join. pts_us: one value for all strips of a picture, rising. Not 0: not taken */
int fpvos_video_submit_strip(fpvos_video_out *v, unsigned k, unsigned overlap, const uint8_t *au, size_t len, uint64_t pts_us);
/* It does not work: whole pictures then, in another process */
int fpvos_video_strips_failed(const fpvos_video_out *v);
/* Pictures put together so far */
uint32_t fpvos_video_strips_joined(const fpvos_video_out *v);

/* Release GUI lease, display plane, and decoder resources. */
void fpvos_video_close(fpvos_video_out *v);

/* Query counters for status/telemetry reporting. `pushed`: ready to be shown, `skipped`: of those, never on the panel
 * because a newer one was ready before the next refresh. */
void fpvos_video_stats(const fpvos_video_out *v, uint32_t *decoded,
                       uint32_t *pushed, uint32_t *skipped, uint32_t *errors);

/* Locks the panel to a camera with `fps` pictures a second (fpvos_panel.h). It needs fpvos_video_captured() for the pictures.
 * The panel gets its own timing back in fpvos_video_close(), or from the guard process (panel_out.h). -1: not at that rate. */
int fpvos_video_follow(fpvos_video_out *v, unsigned fps);
/* The camera's pictures and the screen's refreshes a second, and over how many seconds they were counted. 0: not yet */
void fpvos_video_rates(fpvos_video_out *v, double *camera_hz, double *camera_s, double *screen_hz, double *screen_s);
/* The camera held to the screen's refresh (fpvos_lead.h) while the panel does not follow the camera instead. fastest_hz: the most pictures a second
 * the camera makes then (`camlock=`), 0: it is let be */
void fpvos_video_lead_camera(fpvos_video_out *v, double fastest_hz, int tight);
/* What to tell the air unit's camera: a frame in us x 256 (0: let go) and the low half of a capture time. Returns the number of this request, a new
 * one when there is something to say */
uint32_t fpvos_video_lead(fpvos_video_out *v, uint32_t *period_q8, uint32_t *anchor);
/* The picture in a box of the panel instead of its usual place: every picture scaled into FPVOS_SLOT_W x FPVOS_SLOT_H
 * at x, y (even) by the goggles' 2D engine, at the camera's rate. on 0: back to the usual place. Returns 0 while the
 * engine cannot do it. */
#define FPVOS_SLOT_W 586
#define FPVOS_SLOT_H 330
int fpvos_video_slot(fpvos_video_out *v, int on, int x, int y);
/* Before it is submitted: the picture with this pts_us was captured then, by the air unit's clock */
void fpvos_video_captured(fpvos_video_out *v, uint64_t pts_us, uint64_t capture_us);
/* `fpvos_view panel-guard`: the panel's own timing again */
int fpvos_video_panel_reset(void);

/* One picture that reached the panel since the last call, oldest first: its pts_us, which must be CLOCK_MONOTONIC then,
 * the time from that until it was decoded (and enlarged), and from there until the display took it. Returns 0 if there is none. */
int fpvos_video_timing(fpvos_video_out *v, uint64_t *pts_us, uint32_t *decoder_us, uint32_t *panel_us);

#ifdef __cplusplus
}
#endif

#endif /* FPVOS_VIDEO_OUT_H */
