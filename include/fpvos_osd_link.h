/*
 * fpvos_osd_link.h — OSD screens from fpvos_view to the preload in dji_glasses.
 *
 * One datagram is one whole screen, or only the header. The preload owns the socket
 * ($TG_RUN_ROOT/fpvos/osd.sock); without it, or with nobody reading, screens are dropped.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_OSD_LINK_H
#define FPVOS_OSD_LINK_H

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/socket.h>
#include <sys/un.h>

#include "ar8030_osd.h"

#define FPVOS_OSD_MAGIC    0x32534f46u /* "FOS2" */
#define FPVOS_OSD_LOST_MS  3000        /* the preload gives the UI back after this long without a message */

enum { FPVOS_OSD_SCREEN = 1, FPVOS_OSD_ALIVE = 2, FPVOS_OSD_BYE = 3, FPVOS_OSD_SAY = 4, FPVOS_OSD_ARMED = 5, FPVOS_OSD_BEEP = 6 };

typedef struct {
    uint32_t magic;
    uint32_t type;
    int32_t  kbps, quality;  /* only with FPVOS_OSD_ALIVE: video rate, 0..100 for the signal bars. With FPVOS_OSD_SAY: a
                              * FPVOS_AIR_SAY_* and its value (fpvos_air.h). With FPVOS_OSD_ARMED: a FPVOS_ARMED_* (fpvos_rec.h) */
    uint8_t  cell[AR8030_OSD_ROWS][AR8030_OSD_COLS]; /* only with FPVOS_OSD_SCREEN */
    uint8_t  page[AR8030_OSD_ROWS][AR8030_OSD_COLS]; /* font page, 0..3 */
} fpvos_osd_msg;

#define FPVOS_OSD_HEADER offsetof(fpvos_osd_msg, cell)

typedef struct {
    int                fd;
    struct sockaddr_un to;
    pthread_mutex_t    mu;
    fpvos_osd_msg      last;     /* the last screen that was taken */
    int64_t            last_ms;  /* when; 0: none yet */
} fpvos_osd_link;

/* run_root: tinkerglass's run directory. Returns 0, or -1 (the other calls then do nothing). */
int  fpvos_osd_link_open(fpvos_osd_link *l, const char *run_root);
/* A new screen; never blocks. The same one again is sent once a second only. */
void fpvos_osd_link_screen(fpvos_osd_link *l, const ar8030_osd_screen *s);
/* Call about once a second, with the values for DJI's own bitrate and signal display. Returns 1 while the preload listens and has had a screen: the UI is to be shown. */
int  fpvos_osd_link_tick(fpvos_osd_link *l, int kbps, int quality);
/* A message in DJI's own box for some seconds, during a session. Needs no screen before. Returns 1 if the preload has it. */
int  fpvos_osd_link_say(fpvos_osd_link *l, int what, int value);
/* Whether the aircraft is armed, FPVOS_ARMED_*; some times a second while there is a link. Needs no screen before either. */
int  fpvos_osd_link_armed(fpvos_osd_link *l, int armed);
/* A tone for the goggles' buzzer (fpvos_beep.h); never blocks, dropped with nobody listening. */
void fpvos_osd_link_beep(fpvos_osd_link *l, int tone);
void fpvos_osd_link_close(fpvos_osd_link *l);

#endif /* FPVOS_OSD_LINK_H */
