/*
 * fpvos_sym.h — finding DJI's functions from the preload.
 *
 * On the Goggles N3 dji_glasses loads libew_gls.so and others with RTLD_LOCAL, where dlsym(RTLD_DEFAULT / RTLD_NEXT)
 * finds nothing; the SDK's tg_sym.h does, and is plain dlsym wherever that succeeds. An SDK without the header builds
 * for the Goggles 3 only.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_SYM_H
#define FPVOS_SYM_H

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>

#include "tg_fpvos_contract.h"

#if defined(__has_include)
#if __has_include("tg_sym.h")
#include "tg_sym.h"
#endif
#endif

#ifndef TG_SYM_H
#if TG_S2DSP_BOARD_N3
#error "the N3 build needs a tinkerglass SDK with tg_sym.h"
#endif
static inline void *tg_sym(const char *name) { return dlsym(RTLD_DEFAULT, name); }
/* inline: RTLD_NEXT is relative to the object this is compiled into, the preload */
static inline void *tg_sym_next(const char *name, const void *self_addr)
{
    (void)self_addr;
    return dlsym(RTLD_NEXT, name);
}
#endif

#endif
