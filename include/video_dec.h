/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* The hardware video decoders, in a program of their own (`fpvos_view decoder`). A decoder cannot be closed and opened again
 * within one program; its own program can end and start while the screen, the HUD and the radio go on. The buffers belong to
 * the program with the screen, which hands them over as file descriptors.
 *
 * DJI's driver takes the goggles down when a decoder begins while another one decodes: a new program is started only once the
 * one before has gone (video_dec_stop waits for that).
 *
 * The callbacks come from a thread of their own (in-process: from the library's). Everything else: one thread at a time,
 * but for video_dec_give, which may run beside video_dec_submit. */
#ifndef FPVOS_VIDEO_DEC_H
#define FPVOS_VIDEO_DEC_H

#include <stddef.h>
#include <stdint.h>

#define VIDEO_DEC_MAX     5   /* 0: whole pictures, 1 to 4: strips */
#define VIDEO_DEC_FRAMES  12  /* at most, of each */
#define VIDEO_DEC_STRMS   8
#define VIDEO_DEC_ENV     "FPVOS_DECODER" /* "child": out-of-process decoder; default runs in-process to save RAM */

typedef struct {
    void (*empty)(void *user, int which, int idx); /* the stream buffer is free again */
    void (*frame)(void *user, int which, int idx); /* the picture's descriptor is filled in */
    void (*error)(void *user, int which);
    void (*gone)(void *user);                      /* the program ended without being asked */
} video_dec_calls;

typedef struct video_dec video_dec;

/* The names of the decoders for the library's device table; attach and detach are in `vcodec` */
extern const char *const g_video_dec_names[VIDEO_DEC_MAX];

/* From the opened libraries. -1: symbols missing. */
int video_dec_symbols(void *hal, void *vcodec);
/* The decoders run in this program: asked for, or the library cannot share memory */
int video_dec_here(void);

/* Starts the program, which gets ready while the stream is waited for. NULL: not started. */
video_dec *video_dec_start(const video_dec_calls *calls, void *user);
/* Decoder `which`, with these descriptors as its buffers; it gets all pictures. `strms` have their memory set. 0: runs. */
int video_dec_open(video_dec *d, int which, int hevc, int w, int h, int stride, void **frames, int nframes, void **strms, int nstrm);
/* The stream buffer's memory is filled already. 0: `empty` will come for it. */
int video_dec_submit(video_dec *d, int which, int idx, uint32_t len, uint64_t pts);
int video_dec_give(video_dec *d, int which, int idx);
int video_dec_is_gone(video_dec *d);
/* Ends the program and waits until it is gone; no callback comes after that. 0: `d` is freed.
 * -1: it does not end, or the decoders are in this program: they stay until that ends, and `d` with them. */
int video_dec_stop(video_dec *d);

/* `fpvos_view decoder FD PARENT` */
int video_dec_main(int fd, int parent);

#endif
