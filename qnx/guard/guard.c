/*
 * guard - owns every stop.
 *
 * The tick thread wakes on a timer pulse every millisecond, at high FIFO
 * priority (63 by default), and on each tick:
 *
 *   1. reads every new force sample from /dev/force (DCMD_FORCE_SINCE) and
 *      feeds each one to the stop rules (rules.h);
 *   2. checks for faults: force data stale or its link down, the planner
 *      silent, the reading below the resting load, the needle's link down;
 *   3. decides: STOP (target depth reached, the force ceiling, an obstruction,
 *      the signal lost after contact, the run too long),
 *      HOLD (any fault), or ADVANCE at the planner's proposed speed, capped;
 *   4. tells /dev/needle: SPEED when it changes, STOP, or HB every 20 ms.
 *
 * A needle that knows how deep it is: the guard finds the skin by touch (the
 * force clears the resting load by -d counts) and stops the needle -D mm past
 * that contact point, or earlier if the force reaches its ceiling (-L), climbs
 * faster than tissue does (-O counts per mm over -W mm of travel, from -F mm
 * past contact: an obstruction), or falls below -z counts for more than -Z ms
 * after contact (the needle has come out, or the sensor has failed); before
 * contact, it stops if no skin is felt within -R mm of travel (0 turns it off). Whatever
 * the planner asks. Counts are raw readings of the force sensor through the
 * 1 kOhm divider. The give detector (a rise, then a quick fall) is off unless
 * -g turns it on as a stop rule, from -j mm past contact; while off, a give it
 * sees is still logged and marked in the trace.
 *
 * Only the tick thread writes to /dev/needle. rm_needle lets one writer in at
 * a time, so once the guard holds it nothing else can move the needle. If the
 * guard dies, rm_needle stops and latches the needle; if it hangs, its
 * heartbeats stop and the rig's own cut-out halts the servo.
 *
 * The channel thread serves the name "puncture_guard" (puncture_guard.h).
 * The planner sends PROPOSE; the operator sends ARM, HOME and STOP. QNX runs
 * a receiving thread at the sender's priority, so the AI's messages are
 * handled at the AI's low priority. The channel thread decides nothing: it
 * passes commands to the tick thread and waits for the answer.
 *
 * The logger thread, at low priority, prints the tick thread's events, so
 * the tick thread never waits on output. It also writes the trace: one CSV
 * file per run in the -t folder (default /data/puncture/trace, "-" for none),
 * one row per force sample from ARM until 300 samples after the stop, with
 * the speed in force, the planner's proposal and note, and the obstruction
 * slope. The traces train the AI planner and feed the operator's chart.
 *
 * Depth: the guard does not see the needle's position, but it knows the
 * speeds it sent and for how long. From ARM on it adds up speed x time (at
 * -X mm/s for SPEED 100); depth past contact is that travel since contact.
 *
 * The rig reports its own state in each sample. If it halts the needle by
 * itself during a run (its cut-out, or its stop button), the guard records
 * the stop and latches too, instead of carrying on as if it were advancing.
 *
 * If the guard itself is paused for longer than -G ms (default 120) during a
 * run, it stops the run: by then the rig's 150 ms cut-out has probably acted,
 * and the guard cannot know what happened while it was out.
 *
 * Usage: guard [-P prio] [-r period_us] [-S stale_ms] [-A planner_ms] [-G pause_ms]
 *              [-c contact_cap] [-V max_speed] [-T run_ms] [-X top_mm_s]
 *              [-D depth_mm] [-L force_limit] [-O obstruct_slope] [-W obstruct_window_mm]
 *              [-F obstruct_from_mm] [-z lost_counts] [-Z lost_ms] [-Y lost_from_mm] [-R reach_mm]
 *              [-n smooth] [-d contact_delta] [-g] [-j give_from_mm] [-m min_rise]
 *              [-f drop_frac] [-w window_ms] [-l low_margin] [-t trace_dir|-] [-v]
 *
 * Defaults (rules.c and detector.c say where they come from): -D 5.0 mm past
 * contact, -L 600 counts, -O 300 counts/mm over -W 0.5 mm from -F 1.0 mm past
 * contact, -z 15 counts for over -Z 100 ms from -Y 2.0 mm past contact, -R 57 mm
 * of travel to find the skin, -d 40 counts; the give off, from -j 2.0 mm when on.
 * The rig values were set on the real rig on 12 Dec 2026.
 */
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include <devctl.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/neutrino.h>
#include <sys/trace.h>

#include "puncture_dev.h"
#include "puncture_guard.h"
#include "rules.h"
#include "link.h"

#define PULSE_TICK (_PULSE_CODE_MINAVAIL + 1)
#define NS_PER_MS  1000000ULL

/* A RESUME can be garbled on the serial link (the Uno R3's USB chip garbles about 1
 * command line in 7; the rig drops it). While the rig has not yet run in this run,
 * the guard sends RESUME again every RESUME_RETRY_MS, RESUME_TRIES times in all,
 * then stops the run. */
#define RESUME_RETRY_MS 100
#define RESUME_TRIES    5

/* ---------- options ---------- */

static int      opt_prio = 63;
static int      opt_period_us = 1000;
static int      opt_stale_ms = 25;
static int      opt_planner_ms = 50;
static int      opt_pause_ms = 120;
static int      opt_contact_cap = 40;
static int      opt_max_speed = 100;
static int      opt_run_ms = 45000;   /* the rig's skin sits about 47 mm below the start (12 Dec) */
static float    opt_top_mm_s = 5.0f;     /* needle speed at SPEED 100 (the sketch's and the fake rig's) */
static float    opt_low_margin = 40.0f;
static const char *opt_trace_dir = "/data/puncture/trace";
static int      opt_trace_after = 300;   /* samples traced after a stop */
static int      opt_verbose = 0;
static detector_params_t dparams;
static rules_params_t rparams;

/* ---------- shared between threads ---------- */

static struct {
    _Atomic int32_t  proposal;
    _Atomic int32_t  proposal_note;  /* the planner's note with it, -1 = none */
    _Atomic uint64_t proposal_ns;    /* 0 = no proposal yet */
    _Atomic uint64_t proposals;

    _Atomic int      cmd;            /* command handed to the tick thread */
    _Atomic uint32_t cmd_seq;        /* bumped by the channel thread */
    _Atomic uint32_t done_seq;       /* set by the tick thread when done */
    _Atomic int      cmd_result;

    pthread_mutex_t  status_lock;
    guard_status_t   status;         /* published by the tick thread */
} sh = { .status_lock = PTHREAD_MUTEX_INITIALIZER, .proposal_note = -1 };

/* ---------- event log: written by the tick thread, printed by the logger ---------- */

#define EV_N   256
#define EV_LEN 160
static char ev_text[EV_N][EV_LEN];
static _Atomic uint32_t ev_head;
static uint64_t t0_ns;
static char last_event[96];

static void event(const char *fmt, ...)
{
    uint32_t h = atomic_load_explicit(&ev_head, memory_order_relaxed);
    char *dst = ev_text[h % EV_N];
    int n = snprintf(dst, EV_LEN, "[%9.1f ms] ", (double)(link_now_ns() - t0_ns) / 1e6);
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(dst + n, (size_t)(EV_LEN - n), fmt, ap);
    va_end(ap);
    snprintf(last_event, sizeof(last_event), "%s", dst + n);
    atomic_store_explicit(&ev_head, h + 1, memory_order_release);
    /* The same line into the kernel trace, if tracelogger is running (a few per run). */
    trace_logf(PUNCTURE_TRACE_GUARD, "guard: %s", dst + n);
}

/* ---------- trace: written by the tick thread, saved by the logger ---------- */

enum { TR_MARK_CONTACT = 1, TR_MARK_GIVE = 2, TR_MARK_CLICK = 4, TR_MARK_LIMIT = 8, TR_MARK_OBSTRUCT = 16,
       TR_MARK_LOST = 32, TR_MARK_TARGET = 64 };

typedef struct {
    uint32_t run, rig_ms;
    int32_t  force, piezo;
    float    smoothed, baseline;
    float    slope;            /* obstruction slope, counts/mm (0 until its window opens) */
    int32_t  press_um;         /* estimated depth past contact, micrometres */
    int32_t  note;             /* the planner's note (the AI's prediction), -1 = none */
    int16_t  speed, proposal;  /* the speed in force, and the planner's proposal */
    uint8_t  state, hold, contact, mark, stop, pad[3];
} trace_row_t;

#define TR_N 16384
static trace_row_t tr_ring[TR_N];
static _Atomic uint32_t tr_head;

static struct {
    FILE    *f;
    uint32_t run, tail, lost;
} tr;

static void trace_save(void)
{
    uint32_t h = atomic_load_explicit(&tr_head, memory_order_acquire);
    if (h - tr.tail > TR_N) {
        tr.lost += h - tr.tail - TR_N;
        if (tr.f) {
            fprintf(tr.f, "# %u rows lost\n", h - tr.tail - TR_N);
        }
        tr.tail = h - TR_N;
    }
    while (tr.tail != h) {
        const trace_row_t *r = &tr_ring[tr.tail % TR_N];
        if (tr.f == NULL || r->run != tr.run) {
            if (tr.f) {
                fclose(tr.f);
            }
            char path[256];
            snprintf(path, sizeof(path), "%s/run-%04u.csv", opt_trace_dir, r->run);
            tr.f = fopen(path, "w");
            tr.run = r->run;
            if (tr.f == NULL) {
                fprintf(stderr, "guard: trace %s: %s\n", path, strerror(errno));
            } else {
                fprintf(tr.f, "# puncture guard trace: run %u, resting load %.1f, top speed %.2f mm/s at SPEED 100, "
                              "target %.2f mm past contact, force ceiling %d\n"
                              "rig_ms,force,piezo,smoothed,press_um,contact,state,hold,speed,proposal,note,mark,stop,slope\n",
                        r->run, (double)r->baseline, (double)opt_top_mm_s, (double)rparams.depth_mm,
                        rparams.force_limit);
            }
        }
        if (tr.f) {
            fprintf(tr.f, "%u,%d,%d,%.1f,%d,%u,%u,%u,%d,%d,%d,%u,%u,%.0f\n", r->rig_ms, (int)r->force, (int)r->piezo,
                    (double)r->smoothed, (int)r->press_um, r->contact, r->state, r->hold, r->speed, r->proposal,
                    (int)r->note, r->mark, r->stop, (double)r->slope);
        }
        tr.tail++;
    }
    if (tr.f) {
        fflush(tr.f);
    }
}

static void *logger_thread(void *arg)
{
    (void)arg;
    int rc = link_set_fifo(8);
    if (rc != 0) {
        fprintf(stderr, "guard: logger priority not set: %s\n", strerror(rc));
    }
    int tracing = strcmp(opt_trace_dir, "-") != 0;
    if (tracing && mkdir(opt_trace_dir, 0755) == -1 && errno != EEXIST) {
        fprintf(stderr, "guard: trace folder %s: %s (no traces)\n", opt_trace_dir, strerror(errno));
        tracing = 0;
    }
    uint32_t tail = 0;
    for (;;) {
        struct timespec ts = { 0, 20 * 1000000L };
        nanosleep(&ts, NULL);
        uint32_t h = atomic_load_explicit(&ev_head, memory_order_acquire);
        if (h - tail > EV_N) {
            fprintf(stderr, "guard: %u log lines lost\n", h - tail - EV_N);
            tail = h - EV_N;
        }
        while (tail != h) {
            fprintf(stderr, "guard: %s\n", ev_text[tail % EV_N]);
            tail++;
        }
        fflush(stderr);
        if (tracing) {
            trace_save();
        } else {
            tr.tail = atomic_load_explicit(&tr_head, memory_order_acquire);
        }
    }
    return NULL;
}

/* ---------- the tick thread's own state ---------- */

static int force_fd = -1, needle_fd = -1;

static struct {
    uint32_t state, hold, last_stop, run;
    int      speed_sent;       /* last SPEED written; -1 forces a write */
    int      want_speed;
    uint64_t last_write_ns;
    uint64_t run_start_ns;

    /* force */
    uint64_t next_index;
    int      have_latest;
    puncture_sample_t latest;
    int      force_connected;
    int      needle_connected;

    /* resting load, measured while idle */
    int      bl_ring[256];
    int      bl_n, bl_i;
    long     bl_sum;
    float    baseline;

    /* this run */
    rules_t  rules;            /* the stop rules, with the detector inside (rules.det) */
    int      give_pending, limit_pending, obstruct_pending, lost_pending, target_pending, noskin_pending, low_count;
    int      rig_running_seen; /* the rig has reported itself unlatched in this run */
    int      rig_halt_pending; /* ...and has since reported itself latched */
    int      rig_halt_state;
    uint64_t resume_ns;        /* when RESUME was last sent in this run */
    int      resumes;          /* RESUMEs sent in this run */
    double   travel_mm;        /* estimated travel since ARM */
    int      trace_after;      /* samples still to trace after a stop */
    int      said_rising;      /* ARM refused while the needle rises: said once */
    int      home_wanted;      /* HOME asked for and the rig not yet back at its start */
    uint64_t home_sent_ns;     /* when HOME was last written */
    int      home_resends;     /* HOMEs written again because the rig did not start rising */

    /* last run */
    float    give_from, give_to;
    uint32_t give_after_contact_ms;

    /* counters */
    uint32_t stops[GUARD_STOP_KINDS];
    uint32_t holds;
    uint64_t ticks, late_ticks, samples, missed;
    uint64_t last_tick_ns;
    uint32_t max_gap_us, max_age_us;
    uint64_t needle_errors;
    uint64_t gap_ns;           /* gap before this tick */
    uint32_t max_work_us;      /* longest time one tick's work took */
} t = { .speed_sent = -1 };

static const char *state_name(uint32_t s)
{
    switch (s) {
    case GUARD_IDLE: return "IDLE";
    case GUARD_ADVANCE: return "ADVANCE";
    case GUARD_HOLD: return "HOLD";
    case GUARD_STOPPED: return "STOPPED";
    default: return "?";
    }
}

static void hold_text(uint32_t bits, char *out, size_t len)
{
    out[0] = '\0';
    static const struct { uint32_t bit; const char *text; } names[] = {
        { GUARD_HOLD_FORCE_STALE, "force data stale" },
        { GUARD_HOLD_FORCE_LINK, "force link down" },
        { GUARD_HOLD_PLANNER, "no word from the planner" },
        { GUARD_HOLD_SENSOR_LOW, "force below the resting load (sensor unplugged?)" },
        { GUARD_HOLD_NEEDLE_LINK, "needle link down" },
    };
    for (size_t i = 0; i < sizeof(names) / sizeof(names[0]); i++) {
        if (bits & names[i].bit) {
            size_t used = strlen(out);
            snprintf(out + used, len - used, "%s%s", used ? ", " : "", names[i].text);
        }
    }
}

static int needle_write(const char *line)
{
    size_t n = strlen(line);
    ssize_t w = write(needle_fd, line, n);
    t.last_write_ns = link_now_ns();
    if (w == (ssize_t)n) {
        return EOK;
    }
    t.needle_errors++;
    return (w < 0) ? errno : EIO;
}

static void stop_run(uint32_t why, const char *text)
{
    int rc = needle_write("STOP\n");
    t.speed_sent = 0;
    t.want_speed = 0;
    t.state = GUARD_STOPPED;
    t.last_stop = why;
    t.stops[why]++;
    t.trace_after = opt_trace_after;
    const rules_t *r = &t.rules;
    if (r->det.touching) {
        event("STOP (%s); %.2f mm past contact, force %d, slope %.0f counts/mm, resting %.0f%s", text,
              (double)r->press, (int)t.latest.force_raw, (double)r->slope, t.baseline,
              rc == EOK ? "" : "; /dev/needle refused the write, the rig's cut-out will halt it");
    } else {
        event("STOP (%s); before contact, force %d, resting %.0f%s", text, (int)t.latest.force_raw, t.baseline,
              rc == EOK ? "" : "; /dev/needle refused the write, the rig's cut-out will halt it");
    }
}

static void baseline_reset(void)
{
    t.bl_n = t.bl_i = 0;
    t.bl_sum = 0;
}

static void trace_row(const puncture_sample_t *s, uint8_t mark)
{
    uint32_t h = atomic_load_explicit(&tr_head, memory_order_relaxed);
    trace_row_t *r = &tr_ring[h % TR_N];
    r->run = t.run;
    r->rig_ms = s->rig_ms;
    r->force = s->force_raw;
    r->piezo = s->piezo_raw;
    r->smoothed = t.rules.det.smoothed;
    r->baseline = t.baseline;
    r->slope = t.rules.slope;
    r->press_um = (int32_t)(t.rules.press * 1000.0f);
    r->note = atomic_load_explicit(&sh.proposal_note, memory_order_relaxed);
    r->speed = (int16_t)t.speed_sent;
    r->proposal = (int16_t)atomic_load_explicit(&sh.proposal, memory_order_relaxed);
    r->state = (uint8_t)t.state;
    r->hold = (uint8_t)t.hold;
    r->contact = (uint8_t)t.rules.det.touching;
    r->mark = mark;
    r->stop = (uint8_t)t.last_stop;
    atomic_store_explicit(&tr_head, h + 1, memory_order_release);
}

static void handle_sample(const puncture_sample_t *s)
{
    t.latest = *s;
    t.have_latest = 1;
    t.samples++;

    if (t.state == GUARD_IDLE) {
        /* The resting load: the mean of the last 256 samples while nothing presses. */
        if (t.bl_n == 256) {
            t.bl_sum -= t.bl_ring[t.bl_i];
        } else {
            t.bl_n++;
        }
        t.bl_ring[t.bl_i] = s->force_raw;
        t.bl_sum += s->force_raw;
        t.bl_i = (t.bl_i + 1) % 256;
        return;
    }
    if (t.state != GUARD_ADVANCE && t.state != GUARD_HOLD) {
        if (t.state == GUARD_STOPPED && t.trace_after > 0) {
            t.trace_after--;
            detector_feed(&t.rules.det, s->rig_ms, s->force_raw, s->piezo_raw);   /* keeps the smoothed column */
            trace_row(s, 0);
        }
        return;
    }
    /* The rig's own state. Samples sent before it acted on RESUME still say
     * latched, so a halt counts only after it has said it is running. */
    if (s->rig_state >= 0) {
        if (!(s->rig_state & RIG_ST_LATCHED)) {
            t.rig_running_seen = 1;
        } else if (t.rig_running_seen && !t.rig_halt_pending) {
            t.rig_halt_pending = 1;
            t.rig_halt_state = s->rig_state;
        }
    }
    rules_t *r = &t.rules;
    int ev = rules_feed(r, s->rig_ms, s->force_raw, s->piezo_raw, (float)t.travel_mm);
    if (ev & RULE_EV_CONTACT) {
        event("contact: smoothed force %.0f, %.0f over the resting load; depth counts from here", r->det.smoothed,
              r->det.smoothed - t.baseline);
    }
    if (ev & RULE_EV_CLICK) {
        event("piezo click (%d)", (int)s->piezo_raw);
    }
    if (ev & RULE_EV_GIVE) {
        if (rparams.give_stop) {
            t.give_pending = 1;
        } else {
            event("give seen (not a stop rule: -g is off): force fell from %.0f to %.0f, %.2f mm past contact",
                  r->det.give_from, r->det.give_to, (double)r->press);
        }
    }
    if (ev & RULE_EV_LIMIT) {
        t.limit_pending = 1;
    }
    if (ev & RULE_EV_OBSTRUCT) {
        t.obstruct_pending = 1;
    }
    if (ev & RULE_EV_LOST) {
        t.lost_pending = 1;
    }
    if (ev & RULE_EV_NOSKIN) {
        t.noskin_pending = 1;
    }
    if (ev & RULE_EV_TARGET) {
        t.target_pending = 1;
    }
    if (t.baseline > opt_low_margin && (float)s->force_raw < t.baseline - opt_low_margin) {
        t.low_count++;
    } else {
        t.low_count = 0;
    }
    trace_row(s, (uint8_t)(((ev & RULE_EV_CONTACT) ? TR_MARK_CONTACT : 0) | ((ev & RULE_EV_GIVE) ? TR_MARK_GIVE : 0) |
                           ((ev & RULE_EV_CLICK) ? TR_MARK_CLICK : 0) | ((ev & RULE_EV_LIMIT) ? TR_MARK_LIMIT : 0) |
                           ((ev & RULE_EV_OBSTRUCT) ? TR_MARK_OBSTRUCT : 0) | ((ev & RULE_EV_LOST) ? TR_MARK_LOST : 0) |
                           ((ev & RULE_EV_TARGET) ? TR_MARK_TARGET : 0)));
}

static int do_command(int cmd, uint64_t now)
{
    switch (cmd) {
    case GUARD_CMD_ARM: {
        if (t.state != GUARD_IDLE) {
            event("ARM refused: state %s (HOME first)", state_name(t.state));
            return EBUSY;
        }
        if (!t.have_latest || !t.force_connected || now - t.latest.rx_ns > (uint64_t)opt_stale_ms * NS_PER_MS) {
            event("ARM refused: no fresh force data");
            return EAGAIN;
        }
        if (t.bl_n < 100) {
            event("ARM refused: resting load not measured yet (%d samples)", t.bl_n);
            return EAGAIN;
        }
        if (t.latest.rig_state >= 0 && (t.latest.rig_state & RIG_ST_RISING)) {
            /* HOME is raising the needle (8 mm/s on the rig: about 5.6 s from 45 mm). The resting
             * load is measured afresh once it is up; the operator's arm is retried. */
            baseline_reset();
            if (!t.said_rising) {
                event("ARM refused: the needle is still rising to its start");
                t.said_rising = 1;
            }
            return EAGAIN;
        }
        if (t.latest.rig_state >= 0 && !(t.latest.rig_state & RIG_ST_AT_START)) {
            /* The rig says the needle is not at its start and not rising: the HOME was lost on
             * the way (the serial link garbles some lines). Send it again and measure the
             * resting load afresh; the operator's arm is retried. */
            needle_write("HOME\n");
            baseline_reset();
            event("ARM refused: the needle is not at its start; HOME sent again");
            return EAGAIN;
        }
        t.said_rising = 0;
        t.baseline = (float)t.bl_sum / (float)t.bl_n;
        rules_reset(&t.rules, &rparams, &dparams, t.baseline);
        int rc = needle_write("RESUME\n");
        if (rc != EOK) {
            event("ARM refused: /dev/needle: %s", strerror(rc));
            return rc;
        }
        t.speed_sent = 0;
        t.want_speed = 0;
        t.give_pending = t.limit_pending = t.obstruct_pending = t.lost_pending = t.target_pending = t.noskin_pending = t.low_count = 0;
        t.rig_running_seen = t.rig_halt_pending = 0;
        t.resume_ns = now;
        t.resumes = 1;
        t.travel_mm = 0.0;
        t.last_stop = GUARD_STOP_NONE;
        t.run++;
        t.run_start_ns = now;
        t.state = GUARD_ADVANCE;
        t.home_wanted = 0;
        event("run %u armed: resting load %.0f; target %.2f mm past contact, ceiling %d", t.run, t.baseline,
              (double)rparams.depth_mm, rparams.force_limit);
        return EOK;
    }
    case GUARD_CMD_HOME: {
        if (t.state == GUARD_ADVANCE || t.state == GUARD_HOLD) {
            event("HOME refused: a run is in progress (STOP first)");
            return EBUSY;
        }
        int rc = needle_write("HOME\n");
        if (rc != EOK) {
            event("HOME refused: /dev/needle: %s", strerror(rc));
            return rc;
        }
        t.state = GUARD_IDLE;
        t.said_rising = 0;
        t.home_wanted = 1;  /* the tick restates HOME until the rig reports its start (a line can arrive garbled) */
        t.home_sent_ns = now;
        t.home_resends = 0;
        baseline_reset();   /* measure the resting load afresh with the needle up */
        event("HOME: the needle rises to its start; idle");
        return EOK;
    }
    case GUARD_CMD_STOP: {
        if (t.state == GUARD_ADVANCE || t.state == GUARD_HOLD) {
            stop_run(GUARD_STOP_OPERATOR, "operator");
        } else {
            needle_write("STOP\n");
            event("STOP from the operator (needle already still)");
        }
        return EOK;
    }
    default:
        return EINVAL;
    }
}

static void publish(int must)
{
    /* Normally never wait on a lower-priority reader: if the lock is busy,
     * publish next tick. After a command the caller is waiting for this
     * status, so take the lock (the reader holds it only to copy). */
    if (must) {
        pthread_mutex_lock(&sh.status_lock);
    } else if (pthread_mutex_trylock(&sh.status_lock) != EOK) {
        return;
    }
    guard_status_t *st = &sh.status;
    st->state = t.state;
    st->hold = (t.state == GUARD_HOLD) ? t.hold : 0;
    st->last_stop = t.last_stop;
    st->run = t.run;
    st->contact = (uint32_t)t.rules.det.touching && (t.state != GUARD_IDLE);
    st->speed = t.want_speed;
    st->proposal = atomic_load(&sh.proposal);
    st->force = t.have_latest ? t.latest.force_raw : -1;
    st->smoothed = t.rules.det.smoothed;
    st->baseline = (t.state == GUARD_IDLE && t.bl_n) ? (float)t.bl_sum / (float)t.bl_n : t.baseline;
    st->peak = t.rules.det.peak;
    st->give_from = t.give_from;
    st->give_to = t.give_to;
    st->give_after_contact_ms = t.give_after_contact_ms;
    st->stops_give = t.stops[GUARD_STOP_GIVE];
    st->stops_limit = t.stops[GUARD_STOP_LIMIT];
    st->stops_lost = t.stops[GUARD_STOP_LOST];
    st->stops_operator = t.stops[GUARD_STOP_OPERATOR];
    st->stops_timeout = t.stops[GUARD_STOP_TIMEOUT];
    st->stops_paused = t.stops[GUARD_STOP_PAUSED];
    st->stops_target = t.stops[GUARD_STOP_TARGET];
    st->stops_rig = t.stops[GUARD_STOP_RIG];
    st->stops_obstruct = t.stops[GUARD_STOP_OBSTRUCT];
    st->stops_noskin = t.stops[GUARD_STOP_NOSKIN];
    st->reach_mm = rparams.reach_mm;
    st->press_mm = t.rules.press;
    st->target_mm = rparams.depth_mm;
    st->force_limit = rparams.force_limit;
    st->slope = t.rules.slope;
    st->contact_force = t.rules.contact_force;
    st->holds = t.holds;
    st->ticks = t.ticks;
    st->late_ticks = t.late_ticks;
    st->samples = t.samples;
    st->missed_samples = t.missed;
    st->proposals = atomic_load(&sh.proposals);
    st->max_tick_gap_us = t.max_gap_us;
    st->max_tick_work_us = t.max_work_us;
    st->max_sample_age_us = t.max_age_us;
    snprintf(st->last_event, sizeof(st->last_event), "%s", last_event);
    pthread_mutex_unlock(&sh.status_lock);
}

static void tick(void)
{
    uint64_t now = link_now_ns();
    uint64_t period_ns = (uint64_t)opt_period_us * 1000ULL;

    t.ticks++;
    if (t.last_tick_ns) {
        uint64_t gap = now - t.last_tick_ns;
        t.gap_ns = gap;
        if (gap > period_ns + period_ns / 2) {
            t.late_ticks++;
        }
        if (gap / 1000 > t.max_gap_us) {
            t.max_gap_us = (uint32_t)(gap / 1000);
        }
    }
    t.last_tick_ns = now;

    /* 1. Every new force sample, in order. */
    for (int i = 0; i < 16; i++) {
        force_since_t since;
        since.from = t.next_index;
        int rc = devctl(force_fd, DCMD_FORCE_SINCE, &since, sizeof(since), NULL);
        if (rc != EOK) {
            t.force_connected = 0;
            break;
        }
        t.force_connected = (int)since.connected;
        if (since.first > t.next_index) {
            t.missed += since.first - t.next_index;
        }
        for (uint32_t k = 0; k < since.count; k++) {
            handle_sample(&since.samples[k]);
        }
        t.next_index = since.first + since.count;
        if (since.count < FORCE_SINCE_MAX) {
            break;
        }
    }
    if ((t.ticks % 10) == 0) {
        needle_status_t ns;
        if (devctl(needle_fd, DCMD_NEEDLE_STATUS, &ns, sizeof(ns), NULL) == EOK) {
            t.needle_connected = (int)ns.connected;
        } else {
            t.needle_connected = 0;
        }
    }

    /* 2. Operator commands, handed over by the channel thread. The answer
     *    is released at the end of the tick, after the status is published. */
    uint32_t seq = atomic_load(&sh.cmd_seq);
    int answered = 0;
    if (seq != atomic_load(&sh.done_seq)) {
        atomic_store(&sh.cmd_result, do_command(atomic_load(&sh.cmd), now));
        answered = 1;
    }

    /* 3. Faults. Ages are taken now, after the fetch: rm_force and the
     *    channel thread run on other CPUs and may stamp a sample or a
     *    proposal after this tick began. */
    uint64_t later = link_now_ns();
    uint64_t age = !t.have_latest ? UINT64_MAX : later > t.latest.rx_ns ? later - t.latest.rx_ns : 0;
    uint32_t hold = 0;
    if (!t.force_connected) {
        hold |= GUARD_HOLD_FORCE_LINK;
    } else if (age > (uint64_t)opt_stale_ms * NS_PER_MS) {
        hold |= GUARD_HOLD_FORCE_STALE;
    }
    if (t.low_count >= 3) {
        hold |= GUARD_HOLD_SENSOR_LOW;
    }
    uint64_t pns = atomic_load(&sh.proposal_ns);
    uint64_t quiet = (pns == 0) ? UINT64_MAX : later > pns ? later - pns : 0;
    if (quiet > (uint64_t)opt_planner_ms * NS_PER_MS) {
        hold |= GUARD_HOLD_PLANNER;
    }
    if (!t.needle_connected) {
        hold |= GUARD_HOLD_NEEDLE_LINK;
    }

    /* 4. Decide. First, how far the needle has travelled since ARM: the speed
     *    in force since the last tick, times the time since it. Depth past
     *    contact is the travel since contact (rules.h). */
    if (t.state == GUARD_ADVANCE && t.speed_sent > 0) {
        t.travel_mm += (double)t.speed_sent / 100.0 * opt_top_mm_s * (double)t.gap_ns / 1e9;
        int tev = rules_travel(&t.rules, (float)t.travel_mm);
        if (tev & RULE_EV_TARGET) {
            t.target_pending = 1;
        }
        if (tev & RULE_EV_NOSKIN) {
            t.noskin_pending = 1;
        }
    }
    /* A HOME asked for while idle: about 1 command line in 7 arrives garbled on the Uno R3's USB
     * link, and the last HOME of a batch has no ARM after it to notice. Until the rig reports its
     * start, write HOME again whenever it is neither rising nor at its start for 500 ms. */
    if (t.home_wanted && t.state == GUARD_IDLE && t.have_latest && t.latest.rig_state >= 0) {
        if (t.latest.rig_state & RIG_ST_AT_START) {
            t.home_wanted = 0;
        } else if (!(t.latest.rig_state & RIG_ST_RISING) && now - t.home_sent_ns > 500 * NS_PER_MS &&
                   t.home_resends < 20) {
            if (needle_write("HOME\n") == EOK) {
                t.home_resends++;
                t.home_sent_ns = now;
                event("HOME written again (%d): the rig was not rising or at its start", t.home_resends);
            }
        }
    }
    int own = t.lost_pending || t.limit_pending || t.obstruct_pending || t.give_pending || t.target_pending ||
              t.noskin_pending;
    if (t.state == GUARD_ADVANCE || t.state == GUARD_HOLD) {
        if (age != UINT64_MAX && age / 1000 > t.max_age_us && !(hold & (GUARD_HOLD_FORCE_STALE | GUARD_HOLD_FORCE_LINK))) {
            t.max_age_us = (uint32_t)(age / 1000);
        }
        if (!t.rig_running_seen && t.have_latest && t.latest.rig_state >= 0 &&
            (t.latest.rig_state & RIG_ST_LATCHED) &&
            !(hold & (GUARD_HOLD_FORCE_STALE | GUARD_HOLD_FORCE_LINK | GUARD_HOLD_NEEDLE_LINK)) &&
            now - t.resume_ns > (uint64_t)RESUME_RETRY_MS * NS_PER_MS) {
            /* The rig has not started. Its samples are fresh, so this latch is the one
             * from before the arm, and the RESUME was lost on the way. Never after a
             * press of its stop button: that halt is the operator's. */
            if ((t.latest.rig_state & RIG_ST_BUTTON) || t.resumes >= RESUME_TRIES) {
                char why[120];
                snprintf(why, sizeof(why), "the rig did not start: still latched after %d RESUME%s%s",
                         t.resumes, t.resumes == 1 ? "" : "s",
                         (t.latest.rig_state & RIG_ST_BUTTON) ? " (its stop button is pressed)" : "");
                stop_run(GUARD_STOP_RIG, why);
            } else {
                needle_write("RESUME\n");
                t.resumes++;
                t.resume_ns = now;
                event("the rig is still latched: RESUME sent again (%d of %d)", t.resumes, RESUME_TRIES);
            }
        } else if (t.rig_halt_pending && !own) {
            char why[120];
            snprintf(why, sizeof(why), "the rig halted the needle itself: %s%s",
                     (t.rig_halt_state & RIG_ST_CUTOUT) ? "its cut-out (QNX silent 150 ms)"
                     : (t.rig_halt_state & RIG_ST_BUTTON) ? "its stop button" : "latched",
                     t.gap_ns > (uint64_t)opt_pause_ms * NS_PER_MS ? "; the guard had been paused" : "");
            stop_run(GUARD_STOP_RIG, why);
        } else if (t.lost_pending || (t.give_pending && t.low_count > 0)) {
            char why[120];
            snprintf(why, sizeof(why), "signal lost after contact: under %.0f counts over the resting load for over %d ms",
                     (double)rparams.lost_counts, rparams.lost_ms);
            stop_run(GUARD_STOP_LOST, why);
        } else if (t.limit_pending) {
            char why[80];
            snprintf(why, sizeof(why), "force ceiling: a reading reached %d", rparams.force_limit);
            stop_run(GUARD_STOP_LIMIT, why);
        } else if (t.obstruct_pending) {
            char why[120];
            snprintf(why, sizeof(why), "obstruction: the force climbed %.0f counts/mm over %.2f mm of travel (rule: over %.0f)",
                     (double)t.rules.slope, (double)rparams.obstruct_window_mm, (double)rparams.obstruct_slope);
            stop_run(GUARD_STOP_OBSTRUCT, why);
        } else if (t.give_pending) {
            const detector_t *d = &t.rules.det;
            t.give_from = d->give_from;
            t.give_to = d->give_to;
            t.give_after_contact_ms = d->give_ms - d->contact_ms;
            stop_run(GUARD_STOP_GIVE, "the layer gave");
            event("give: force fell from %.0f to %.0f (%.0f%% of the rise), %u ms after contact",
                  t.give_from, t.give_to, 100.0f * (t.give_from - t.give_to) / (t.give_from - t.baseline),
                  t.give_after_contact_ms);
        } else if (t.gap_ns > (uint64_t)opt_pause_ms * NS_PER_MS) {
            char why[80];
            snprintf(why, sizeof(why), "the guard was paused for %.0f ms", (double)t.gap_ns / 1e6);
            stop_run(GUARD_STOP_PAUSED, why);
        } else if (t.noskin_pending) {
            stop_run(GUARD_STOP_NOSKIN, "no skin within reach");
        } else if (t.target_pending) {
            stop_run(GUARD_STOP_TARGET, "target depth reached");
        } else if (now - t.run_start_ns > (uint64_t)opt_run_ms * NS_PER_MS) {
            stop_run(GUARD_STOP_TIMEOUT, "run too long");
        } else if (hold) {
            if (t.state != GUARD_HOLD || hold != t.hold) {
                char why[160];
                hold_text(hold, why, sizeof(why));
                event("HOLD: %s [newest sample %.1f ms old, planner %.1f ms ago, tick gap %.1f ms]", why,
                      age == UINT64_MAX ? -1.0 : (double)age / 1e6,
                      quiet == UINT64_MAX ? -1.0 : (double)quiet / 1e6, (double)t.gap_ns / 1e6);
                if (t.state != GUARD_HOLD) {
                    t.holds++;
                }
            }
            t.state = GUARD_HOLD;
            t.hold = hold;
            t.want_speed = 0;
        } else {
            if (t.state == GUARD_HOLD) {
                event("fault cleared: advancing");
            }
            t.state = GUARD_ADVANCE;
            t.hold = 0;
            int cap = t.rules.det.touching ? opt_contact_cap : opt_max_speed;
            int v = atomic_load(&sh.proposal);
            t.want_speed = v < 0 ? 0 : v > cap ? cap : v;
        }
    }

    /* 5. Tell the needle. */
    if ((t.state == GUARD_ADVANCE || t.state == GUARD_HOLD) && t.want_speed != t.speed_sent) {
        char line[32];
        snprintf(line, sizeof(line), "SPEED %d\n", t.want_speed);
        if (needle_write(line) == EOK) {
            t.speed_sent = t.want_speed;
        }
    } else if (now - t.last_write_ns >= 20 * NS_PER_MS) {
        needle_write("HB\n");
    }

    uint64_t work = link_now_ns() - now;
    if (work / 1000 > t.max_work_us) {
        t.max_work_us = (uint32_t)(work / 1000);
    }
    publish(answered);
    if (answered) {
        atomic_store(&sh.done_seq, seq);
    }
}

/* ---------- channel thread: the planner and the operator ---------- */

static void status_copy(guard_status_t *out)
{
    pthread_mutex_lock(&sh.status_lock);
    *out = sh.status;
    pthread_mutex_unlock(&sh.status_lock);
}

static void *channel_thread(void *arg)
{
    name_attach_t *att = arg;
    union {
        uint16_t           type;
        struct _pulse      pulse;
        struct _io_connect connect;
        guard_msg_t        m;
    } msg;

    for (;;) {
        int rcvid = MsgReceive(att->chid, &msg, sizeof(msg), NULL);
        if (rcvid == -1) {
            continue;
        }
        if (rcvid == 0) {
            if (msg.pulse.code == _PULSE_CODE_DISCONNECT) {
                ConnectDetach(msg.pulse.scoid);   /* a client went away */
            }
            continue;
        }
        if (msg.type == _IO_CONNECT) {
            MsgReply(rcvid, EOK, NULL, 0);        /* name_open() from a client */
            continue;
        }
        if (msg.type != GUARD_MSG_TYPE) {
            MsgError(rcvid, ENOSYS);
            continue;
        }

        guard_status_t st;
        int result = EOK;
        switch (msg.m.cmd) {
        case GUARD_CMD_PROPOSE: {
            int v = msg.m.arg < 0 ? 0 : msg.m.arg > 100 ? 100 : msg.m.arg;
            atomic_store(&sh.proposal_note, msg.m.note);
            atomic_store(&sh.proposal, v);
            atomic_store(&sh.proposal_ns, link_now_ns());
            atomic_fetch_add(&sh.proposals, 1);
            break;
        }
        case GUARD_CMD_STATUS:
            break;
        case GUARD_CMD_ARM:
        case GUARD_CMD_HOME:
        case GUARD_CMD_STOP: {
            atomic_store(&sh.cmd, (int)msg.m.cmd);
            uint32_t seq = atomic_fetch_add(&sh.cmd_seq, 1) + 1;
            result = ETIMEDOUT;
            for (int i = 0; i < 500; i++) {   /* the tick thread answers within a tick or two */
                if (atomic_load(&sh.done_seq) == seq) {
                    result = atomic_load(&sh.cmd_result);
                    break;
                }
                struct timespec ts = { 0, 1000000L };
                nanosleep(&ts, NULL);
            }
            break;
        }
        default:
            MsgError(rcvid, EINVAL);
            continue;
        }
        status_copy(&st);
        st.result = result;
        MsgReply(rcvid, EOK, &st, sizeof(st));
    }
    return NULL;
}

/* ---------- main ---------- */

static int open_retry(const char *path, int flags)
{
    for (int i = 0;; i++) {
        int fd = open(path, flags);
        if (fd != -1) {
            return fd;
        }
        if (i == 0 || (i % 10) == 0) {
            fprintf(stderr, "guard: waiting for %s (%s)\n", path, strerror(errno));
        }
        sleep(1);
    }
}

static void usage(void)
{
    fprintf(stderr,
            "usage: guard [-P prio] [-r period_us] [-S stale_ms] [-A planner_ms] [-G pause_ms]\n"
            "             [-c contact_cap] [-V max_speed] [-T run_ms] [-X top_mm_s]\n"
            "             [-D depth_mm] [-L force_limit] [-O obstruct_slope] [-W obstruct_window_mm]\n"
            "             [-F obstruct_from_mm] [-z lost_counts] [-Z lost_ms] [-Y lost_from_mm] [-R reach_mm]\n"
            "             [-n smooth] [-d contact_delta] [-g] [-j give_from_mm] [-m min_rise]\n"
            "             [-f drop_frac] [-w window_ms] [-l low_margin] [-t trace_dir|-] [-v]\n"
            "  counts are raw readings of the force sensor (1 kOhm divider); depths are mm past contact\n");
}

int main(int argc, char *argv[])
{
    detector_default_params(&dparams);
    rules_default_params(&rparams);
    int c;
    while ((c = getopt(argc, argv, "P:r:S:A:G:L:c:V:T:X:D:O:W:F:z:Z:Y:n:d:gj:R:m:f:w:l:t:v")) != -1) {
        switch (c) {
        case 'P': opt_prio = atoi(optarg); break;
        case 'r': opt_period_us = atoi(optarg); break;
        case 'S': opt_stale_ms = atoi(optarg); break;
        case 'A': opt_planner_ms = atoi(optarg); break;
        case 'G': opt_pause_ms = atoi(optarg); break;
        case 'L': rparams.force_limit = atoi(optarg); break;
        case 'c': opt_contact_cap = atoi(optarg); break;
        case 'V': opt_max_speed = atoi(optarg); break;
        case 'T': opt_run_ms = atoi(optarg); break;
        case 'X': opt_top_mm_s = (float)atof(optarg); break;
        case 'D': rparams.depth_mm = (float)atof(optarg); break;
        case 'O': rparams.obstruct_slope = (float)atof(optarg); break;
        case 'W': rparams.obstruct_window_mm = (float)atof(optarg); break;
        case 'F': rparams.obstruct_from_mm = (float)atof(optarg); break;
        case 'z': rparams.lost_counts = (float)atof(optarg); break;
        case 'Z': rparams.lost_ms = atoi(optarg); break;
        case 'Y': rparams.lost_from_mm = (float)atof(optarg); break;
        case 'g': rparams.give_stop = 1; break;
        case 'j': rparams.give_from_mm = (float)atof(optarg); break;
        case 'R': rparams.reach_mm = (float)atof(optarg); break;
        case 'n': dparams.smooth_n = atoi(optarg); break;
        case 'd': dparams.contact_delta = (float)atof(optarg); break;
        case 'm': dparams.min_rise = (float)atof(optarg); break;
        case 'f': dparams.drop_frac = (float)atof(optarg); break;
        case 'w': dparams.window_ms = atoi(optarg); break;
        case 'l': opt_low_margin = (float)atof(optarg); break;
        case 't': opt_trace_dir = optarg; break;
        case 'v': opt_verbose = 1; break;
        default: usage(); return EXIT_FAILURE;
        }
    }
    if (opt_period_us < 100) {
        opt_period_us = 100;
    }
    t0_ns = link_now_ns();

    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1) {
        fprintf(stderr, "guard: mlockall: %s (continuing)\n", strerror(errno));
    }

    force_fd = open_retry("/dev/force", O_RDONLY);
    needle_fd = open_retry("/dev/needle", O_RDWR);   /* the one writer; EBUSY if taken */

    /* Start at the newest sample. When SLM restarts the guard, rm_force may have been running
     * for a while, and its ring still holds up to 8,192 samples from before this guard: they
     * are not this guard's to judge (they could be from a press), they would skew the resting
     * load, and reading from 0 would count them as missed. */
    force_status_t fs;
    if (devctl(force_fd, DCMD_FORCE_STATUS, &fs, sizeof(fs), NULL) == EOK) {
        t.next_index = fs.total;
    }
    event("started at force sample %llu", (unsigned long long)t.next_index);

    name_attach_t *att = name_attach(NULL, PUNCTURE_GUARD_NAME, 0);
    if (att == NULL) {
        perror("guard: name_attach");
        return EXIT_FAILURE;
    }

    /* The helper threads start before this thread raises its priority, so
     * they begin at the default priority, not the guard's. */
    pthread_t log_tid, chan_tid;
    int rc = pthread_create(&log_tid, NULL, logger_thread, NULL);
    if (rc == 0) {
        rc = pthread_create(&chan_tid, NULL, channel_thread, att);
    }
    if (rc != 0) {
        fprintf(stderr, "guard: pthread_create: %s\n", strerror(rc));
        return EXIT_FAILURE;
    }

    /* The tick: a private channel that keeps this thread's priority whatever
     * arrives, and a timer that sends it a pulse every period. */
    int chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY | _NTO_CHF_PRIVATE);
    if (chid == -1) {
        perror("guard: ChannelCreate");
        return EXIT_FAILURE;
    }
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (coid == -1) {
        perror("guard: ConnectAttach");
        return EXIT_FAILURE;
    }
    rc = link_set_fifo(opt_prio);
    if (rc != 0) {
        fprintf(stderr, "guard: priority %d not set: %s\n", opt_prio, strerror(rc));
        return EXIT_FAILURE;
    }
    /* Timers fire on the system clock's ticks, so ask for a whole number of them. */
    struct _clockperiod cp;
    uint64_t period_ns = (uint64_t)opt_period_us * 1000ULL;
    if (ClockPeriod(CLOCK_REALTIME, NULL, &cp, 0) == 0 && cp.nsec > 0) {
        uint64_t n = (period_ns + cp.nsec / 2) / cp.nsec;
        if (n < 1) {
            n = 1;
        }
        period_ns = n * cp.nsec;
        event("system clock tick %lu ns; guard period %" PRIu64 " ns (%" PRIu64 " ticks)", (unsigned long)cp.nsec,
              period_ns, n);
    }
    opt_period_us = (int)(period_ns / 1000ULL);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, opt_prio, PULSE_TICK, 0);
    timer_t timer;
    if (timer_create(CLOCK_MONOTONIC, &ev, &timer) == -1) {
        perror("guard: timer_create");
        return EXIT_FAILURE;
    }
    struct itimerspec its;
    its.it_value.tv_sec = 0;
    its.it_value.tv_nsec = (long)period_ns;
    its.it_interval = its.it_value;
    if (timer_settime(timer, 0, &its, NULL) == -1) {
        perror("guard: timer_settime");
        return EXIT_FAILURE;
    }

    event("guard up: tick every %d us at priority %d; stale %d ms, planner %d ms, contact cap %d%%",
          opt_period_us, opt_prio, opt_stale_ms, opt_planner_ms, opt_contact_cap);
    event("stop rules: contact at +%.0f counts (smoothed over %d); target %.2f mm past contact; ceiling %d",
          dparams.contact_delta, dparams.smooth_n, (double)rparams.depth_mm, rparams.force_limit);
    event("stop rules: obstruction over %.0f counts/mm across %.2f mm, from %.2f mm past contact; "
          "signal lost under +%.0f for over %d ms", (double)rparams.obstruct_slope, (double)rparams.obstruct_window_mm,
          (double)rparams.obstruct_from_mm, (double)rparams.lost_counts, rparams.lost_ms);
    event("give detector: %s; rise %.0f, fall %.0f%% in %d ms, from %.2f mm past contact",
          rparams.give_stop ? "a stop rule (-g)" : "off (gives are logged, not stopped on)", dparams.min_rise,
          dparams.drop_frac * 100.0f, dparams.window_ms, (double)rparams.give_from_mm);
    needle_write("STOP\n");   /* start from a stopped needle */
    t.state = GUARD_IDLE;

    for (;;) {
        struct _pulse pulse;
        if (MsgReceivePulse(chid, &pulse, sizeof(pulse), NULL) == -1) {
            continue;
        }
        if (pulse.code == PULSE_TICK) {
            tick();
        }
    }
}
