/*
 * record.c — the goggles' recorder during a session (Goggles 3, fw 01.00.1600).
 *
 * DJI's media service encodes what the display shows and writes the usual DJI_nnnn.MOV; only the ways to it ask for an
 * aircraft: the shortcut bar's Record and the handler of the buttons. During a session both lead here. The recording ends
 * with the session. From OpenOFDM (record.c), which has the way to the recorder from the Analog mod.
 *
 * DJI's setting to record from motors on to motors off counts here too: fpvos_view says whether the aircraft is armed.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdint.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>

#include "fpvos_rec.h"
#include "fpvos_sym.h"
#include "osd.h"
#include "tg_fpvos_contract.h"

enum { BY_QUICK_BAR = 1, BY_MOTOR_UP = 5, BY_MOTOR_OFF = 6, BY_SESSION_END = 100, BY_LINK_LOST }; /* DJI's: TRIGGER_BY_*, 4 is the RC */
enum { SET_MOTOR_UP = 5 };              /* enum_us_type_kv_t: wm169_record_on_motor_up and the like, one for each kind of aircraft */
#define TRIES 20                        /* rounds, 5 s: one that is still being closed comes first */
enum { IDLE = 1, STARTING, RECORDING, STOPPING };       /* media_rec_record_status_e */

static const tg_host *H;
static struct { void *(*get)(void); int (*start)(void *), (*stop)(void *), (*state)(void *); } R;
static int (*g_setting)(int item, int *value); /* bit 0: there is one */
static volatile int g_ours;     /* started during the session */
static int g_failed;            /* atomic: a start failed since last checked */
static int g_armed = FPVOS_ARMED_LOST;  /* atomic, and */
static int64_t g_armed_ms;              /* when that came */

static int state(void) { return R.get ? R.state(R.get()) : IDLE; }
int record_runs(void) { const int s = state(); return s == STARTING || s == RECORDING; }

static int go(int want, int by)
{
    const int s = state();
    if (s == STOPPING) return -1;
    const int r = want ? R.start(R.get()) : R.stop(R.get());
    if (r == 0) g_ours = want;
    else if (want) __atomic_store_n(&g_failed, 1, __ATOMIC_RELAXED);
    TG_LOG(H, r ? TG_WARN : TG_INFO, "recording: %s (by %d, was %d): %d", want ? "start" : "stop", by, s, r);
    return r;
}

void record_toggle(void)
{
    if (!R.get || !stock_osd_in_session()) return;
    (void)go(!record_runs(), BY_QUICK_BAR);
}

int record_failed(void)
{
    return __atomic_exchange_n(&g_failed, 0, __ATOMIC_RELAXED);
}

static int record_press(int trigger, int long_press)
{
    if (!R.get || !stock_osd_in_session()) return 0;
    if (!long_press && trigger != BY_MOTOR_UP && trigger != BY_MOTOR_OFF) go(!record_runs(), trigger);
    return 1;
}

/* GlassCoolie::handleRecordCaptureKeyEvent(bool, unsigned char) */
__attribute__((visibility("default")))
void _ZN11GlassCoolie27handleRecordCaptureKeyEventEbh(void *self, _Bool long_press, unsigned char trigger)
{
    static void (*real)(void *, _Bool, unsigned char);
    if (!real) real = (void (*)(void *, _Bool, unsigned char))tg_sym_next("_ZN11GlassCoolie27handleRecordCaptureKeyEventEbh", NULL);
    if (!record_press(trigger, long_press) && real) real(self, long_press, trigger);
}

/* Record in the shortcut bar: grey and dead without an aircraft */
__attribute__((visibility("default"))) int DuQuickBarRecordCaptureItem_configFrameNumber(void *self)
{
    static int (*real)(void *);
    if (!real) *(void **)&real = tg_sym_next("DuQuickBarRecordCaptureItem_configFrameNumber", NULL);
    return (R.get && stock_osd_in_session()) || !real ? 0 : real(self);    /* 0: white */
}

__attribute__((visibility("default"))) void DuQuickBarRecordCaptureItem_OnSetActive(void *self, unsigned char active)
{
    static void (*real)(void *, unsigned char);
    if (!real) *(void **)&real = tg_sym_next("DuQuickBarRecordCaptureItem_OnSetActive", NULL);
    if (real) real(self, R.get && stock_osd_in_session() ? (unsigned char)record_runs() : active);
}

__attribute__((visibility("default"))) void DuQuickBarRecordCaptureItem_onTap(void *self, void *sender)
{
    static void (*real)(void *, void *);
    if (!real) *(void **)&real = tg_sym_next("DuQuickBarRecordCaptureItem_onTap", NULL);
    if (record_press(BY_QUICK_BAR, 0)) DuQuickBarRecordCaptureItem_OnSetActive(self, 0);
    else if (real) real(self, sender);
}

static int64_t mono_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

void record_armed(int armed)
{
    __atomic_store_n(&g_armed_ms, mono_ms(), __ATOMIC_RELAXED);
    __atomic_store_n(&g_armed, armed, __ATOMIC_RELEASE);
}

static int by_itself(void)
{
    int v = 0;
    if (g_setting && (g_setting(SET_MOTOR_UP, &v) & 1) && v == 1) return 1;
    if (H && H->path) {
        char dir[200], path[320];
        if (H->path(TG_PATH_KIND_RUN, NULL, dir, sizeof dir) > 0 &&
            snprintf(path, sizeof path, "%s/%s", dir, TG_FPVOS_ARMED_FILE) < (int)sizeof path &&
            access(path, F_OK) == 0) return 1;
    }
    return 0;
}

static void armed_step(int on)
{
    static int was = FPVOS_ARMED_LOST, want = -1, by, tries;
    int is = __atomic_load_n(&g_armed, __ATOMIC_ACQUIRE);
    if (!on || mono_ms() - __atomic_load_n(&g_armed_ms, __ATOMIC_RELAXED) > FPVOS_ARMED_QUIET_MS) is = FPVOS_ARMED_LOST;
    if (is != was) {
        const int set = is == FPVOS_ARMED_LOST || by_itself();
        const int what = on ? fpvos_rec_change(was, is, set) : -1;     /* the end of the session: below */
        TG_LOG(H, TG_INFO, "recording: armed %d, was %d, by itself %s", is, was, is == FPVOS_ARMED_LOST ? "-" : set ? "on" : "off");
        was = is;
        want = what;
        by = is == FPVOS_ARMED_YES ? BY_MOTOR_UP : is == FPVOS_ARMED_NO ? BY_MOTOR_OFF : BY_LINK_LOST;
        tries = 0;
    }
    if (want < 0) return;
    if (want == record_runs() || (!want && state() == STOPPING) || go(want, by) == 0 || ++tries >= TRIES) want = -1;
}

void record_step(int on)
{
    if (R.get) armed_step(on);
    if (on || !R.get || !g_ours) return;
    if (!record_runs() || go(0, BY_SESSION_END) == 0) g_ours = 0;     /* else again next round */
}

void record_start(const tg_host *host)
{
    H = host;
    void *get = tg_sym("_ZN13RecordManager11getInstanceEv");
    *(void **)&R.start = tg_sym("_ZN13RecordManager11startRecordEv");
    *(void **)&R.stop = tg_sym("_ZN13RecordManager10stopRecordEv");
    *(void **)&R.state = tg_sym("_ZN13RecordManager11getRecStateEv");
    *(void **)&g_setting = tg_sym("user_settings_wrapper_get_item");
    if (!g_setting) TG_LOG(H, TG_WARN, "no recording by itself: this UI does not tell its setting");
    if (get && R.start && R.stop && R.state) *(void **)&R.get = get;
    else TG_LOG(H, TG_WARN, "no recording during a session: missing symbols");
}
