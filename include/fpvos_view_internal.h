/*
 * fpvos_view_internal.h — helpers shared between fpvos_view.c and its sub-command files.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_VIEW_INTERNAL_H
#define FPVOS_VIEW_INTERNAL_H

#include <signal.h>
#include <stddef.h>
#include <stdint.h>

extern volatile sig_atomic_t g_stop;

/* Load an asset (TG mod assets dir) into a malloc'd buffer; NULL on failure. */
uint8_t *load_asset_file(const char *rel_name, size_t max_len, size_t *out_len);
/* Directory containing an asset (e.g. "hud_small.tgf"); 0 on success. */
int fpvos_asset_dir(const char *rel_name, char *dir, size_t cap);
/* Our M7 firmware images, malloc'd; NULL on failure. */
uint8_t *fpvos_load_ap_image(size_t *out_len);
uint8_t *fpvos_load_l1c_image(size_t *out_len);
uint8_t *fpvos_load_cp_image(size_t *out_len);
/* Stage our own DSP image after the tune; the ring stream starts it once the search is held. 0 = staged. */
int fpvos_dsp_image_load(void);
int fpvos_burst_image_load(int m); /* its other part, for wide links: 5 m MHz (m = 4 for 40 too) */

int cmd_tx_cal(int argc, char **argv);    /* service/fpvos_cmd_txcal.c */
int cmd_tx_safe(int argc, char **argv);   /* service/fpvos_tx_cal.c */
int cmd_join(int argc, char **argv);      /* service/fpvos_join.c */
const char *fpvos_run_root(void);         /* tinkerglass's run directory */

#endif
