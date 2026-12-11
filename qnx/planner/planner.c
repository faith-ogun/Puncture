/*
 * planner - the small AI that chooses the needle's speed.
 *
 * It runs at low priority (FIFO 10 by default) and can only ask: every 10 ms
 * it sends the guard a PROPOSE with the speed it wants, and the guard decides
 * what the needle actually does. It never opens /dev/needle. The guard stops
 * the needle at the target depth past contact, or earlier on its ceiling, an
 * obstruction or a lost signal, whatever the planner asks.
 *
 * In free air it asks for -a (80%). Once the guard reports contact, it reads
 * the force from /dev/force (read only), adds a point (depth past contact,
 * the running peak of the force rise) to the run's history, and asks its
 * network (pmodel.h) what force the needle will need at the guard's target
 * depth: a cautious figure, above the real one in 9 runs out of 10. It asks
 * for the lower of two speeds:
 *
 *   by depth   -f (40%) while the target is -F mm away or more, -s (10%) once
 *              it is -n mm away or less, a straight line between: slow at the
 *              target, so the stop lands on it
 *   by force   -f while the predicted force at the target is -w of the
 *              guard's ceiling or less, -s once it is -h or more, a straight
 *              line between: slow early on a skin that will need nearly the
 *              ceiling to reach the target, or that has met something hard
 *
 * The prediction, in counts, goes with the proposal as its note, so the
 * guard's trace records what the AI thought at every sample.
 *
 * One rule sits above the network: if the force falls a third or more below
 * its peak in this run (and by 20 counts or more), it asks for the slow
 * speed. In silicone that grips the needle the force only climbs; a fall that
 * size is the needle slipping or the sensor going, never a reason to go faster.
 *
 * If the model file is missing or broken, it asks for the slow speed
 * throughout the press and says so.
 *
 * Usage: planner [-m model] [-P prio] [-p period_ms] [-a air] [-f fast] [-s slow]
 *                [-F far_mm] [-n near_mm] [-w warn_frac] [-h high_frac] [-q quiet_ms] [-v]
 *   -q  go silent after quiet_ms (for the fault tests), still running
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <devctl.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/trace.h>

#include "puncture_dev.h"
#include "puncture_guard.h"
#include "pmodel.h"
#include "link.h"

#define SMOOTH_N 8

static const char *opt_model = "/data/puncture/model/planner.model";
static int   opt_prio = 10, opt_period_ms = 10, opt_air = 80, opt_fast = 40, opt_slow = 10, opt_quiet_ms = -1;
static float opt_far_mm = 1.2f, opt_near_mm = 0.4f;     /* distance to go to the target depth */
static float opt_warn = 0.7f, opt_high = 0.9f;          /* predicted force at the target, as a share of the ceiling */
static int   opt_verbose = 0;

static pm_model_t   model;
static pm_history_t hist;

static const char *stop_name(uint32_t k)
{
    static const char *names[] = { "none", "the layer gave", "force ceiling", "signal lost after contact", "operator",
                                   "run too long", "guard paused", "target depth reached", "rig halted it",
                                   "obstruction" };
    return k < sizeof(names) / sizeof(names[0]) ? names[k] : "?";
}

/* -f when x is at or beyond `fast_at`, -s at or within `slow_at`, a straight line between. */
static int ramp(float x, float slow_at, float fast_at)
{
    if (fast_at > slow_at ? x >= fast_at : x <= fast_at) {
        return opt_fast;
    }
    if (fast_at > slow_at ? x <= slow_at : x >= slow_at) {
        return opt_slow;
    }
    return opt_slow + (int)lroundf((float)(opt_fast - opt_slow) * (x - slow_at) / (fast_at - slow_at));
}

/* The planner's speed after contact: the lower of the speed for the distance still to go and
 * the speed for the predicted force at the target as a share of the ceiling. */
static int policy(float left_mm, float share)
{
    int by_depth = ramp(left_mm, opt_near_mm, opt_far_mm);
    int by_force = ramp(share, opt_high, opt_warn);
    return by_depth < by_force ? by_depth : by_force;
}

/* The newest force samples, smoothed the same way as the guard's detector. */
static struct {
    int      fd;
    uint64_t next;
    int      ring[SMOOTH_N];
    int      n, i;
} force = { .fd = -1 };

static int force_open(void)
{
    force.fd = open("/dev/force", O_RDONLY);
    if (force.fd == -1) {
        return -1;
    }
    force_status_t fs;
    if (devctl(force.fd, DCMD_FORCE_STATUS, &fs, sizeof(fs), NULL) == EOK) {
        force.next = fs.total > SMOOTH_N ? fs.total - SMOOTH_N : 0;
    }
    return 0;
}

static void force_read(void)
{
    for (int k = 0; k < 16; k++) {
        force_since_t s;
        s.from = force.next;
        if (devctl(force.fd, DCMD_FORCE_SINCE, &s, sizeof(s), NULL) != EOK) {
            return;
        }
        for (uint32_t j = 0; j < s.count; j++) {
            force.ring[force.i] = s.samples[j].force_raw;
            force.i = (force.i + 1) % SMOOTH_N;
            if (force.n < SMOOTH_N) {
                force.n++;
            }
        }
        force.next = s.first + s.count;
        if (s.count < FORCE_SINCE_MAX) {
            return;
        }
    }
}

static float force_smoothed(void)
{
    if (force.n == 0) {
        return 0.0f;
    }
    long sum = 0;
    for (int j = 0; j < force.n; j++) {
        sum += force.ring[j];
    }
    return (float)sum / (float)force.n;
}

static void usage(void)
{
    fprintf(stderr, "usage: planner [-m model] [-P prio] [-p period_ms] [-a air] [-f fast] [-s slow]\n"
                    "               [-F far_mm] [-n near_mm] [-w warn_frac] [-h high_frac] [-q quiet_ms] [-v]\n");
}

int main(int argc, char *argv[])
{
    int c;
    while ((c = getopt(argc, argv, "m:P:p:a:f:s:F:n:w:h:q:v")) != -1) {
        switch (c) {
        case 'm': opt_model = optarg; break;
        case 'P': opt_prio = atoi(optarg); break;
        case 'p': opt_period_ms = atoi(optarg); break;
        case 'a': opt_air = atoi(optarg); break;
        case 'f': opt_fast = atoi(optarg); break;
        case 's': opt_slow = atoi(optarg); break;
        case 'F': opt_far_mm = (float)atof(optarg); break;
        case 'n': opt_near_mm = (float)atof(optarg); break;
        case 'w': opt_warn = (float)atof(optarg); break;
        case 'h': opt_high = (float)atof(optarg); break;
        case 'q': opt_quiet_ms = atoi(optarg); break;
        case 'v': opt_verbose = 1; break;
        default: usage(); return EXIT_FAILURE;
        }
    }
    if (opt_period_ms < 1 || opt_far_mm <= opt_near_mm || opt_high <= opt_warn) {
        usage();
        return EXIT_FAILURE;
    }
    setvbuf(stdout, NULL, _IOLBF, 0);

    char err[160];
    int have_model = pm_load(&model, opt_model, err, sizeof(err)) == 0;
    if (have_model) {
        printf("planner: model %s (%d hidden units); %d%% in free air, then %d%% down to %d%%: within %.1f to %.1f mm "
               "of the target depth, and as the predicted force there goes from %.0f%% to %.0f%% of the ceiling\n",
               model.name, model.n_hidden, opt_air, opt_fast, opt_slow, (double)opt_far_mm, (double)opt_near_mm,
               (double)opt_warn * 100.0, (double)opt_high * 100.0);
    } else {
        printf("planner: no model (%s): %d%% in free air, %d%% throughout the press\n", err, opt_air, opt_slow);
    }

    int rc = link_set_fifo(opt_prio);
    if (rc != 0) {
        fprintf(stderr, "planner: priority %d not set: %s\n", opt_prio, strerror(rc));
    }
    for (int i = 0; force_open() != 0; i++) {
        if (i % 10 == 0) {
            fprintf(stderr, "planner: waiting for /dev/force (%s)\n", strerror(errno));
        }
        sleep(1);
    }
    int coid;
    for (int i = 0; (coid = name_open(PUNCTURE_GUARD_NAME, 0)) == -1; i++) {
        if (i % 10 == 0) {
            fprintf(stderr, "planner: waiting for the guard (%s)\n", strerror(errno));
        }
        sleep(1);
    }

    guard_status_t st = { 0 };
    uint32_t run = 0, last_state = 99, touching = 0;
    float pred = -1.0f, pred_at_contact = -1.0f, peak = 0.0f;
    uint32_t falling_steps = 0;
    uint64_t start = link_now_ns();
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);

    for (;;) {
        if (opt_quiet_ms >= 0 && (link_now_ns() - start) / 1000000ULL >= (uint64_t)opt_quiet_ms) {
            printf("planner: going silent now (still running)\n");
            for (;;) {
                pause();
            }
        }
        force_read();

        int running = st.state == GUARD_ADVANCE || st.state == GUARD_HOLD;
        if (st.run != run || st.state == GUARD_IDLE) {
            pm_history_reset(&hist);
            run = st.run;
            touching = 0;
            pred = pred_at_contact = -1.0f;
            peak = 0.0f;
            falling_steps = 0;
        }
        int want = opt_air;
        int note = -1;
        if (running && st.contact) {
            float rise = force_smoothed() - st.baseline;
            if (rise > peak) {
                peak = rise;
            }
            float left = st.target_mm - st.press_mm;
            if (have_model) {
                pm_history_add(&hist, st.press_mm, peak);   /* the running peak: a dip never lowers it */
                float x[PM_INPUTS];
                if (pm_features(&hist, left, x) == 0) {
                    pred = st.baseline + pm_rise_ahead(peak, pm_predict(&model, x));
                    want = policy(left, st.force_limit > 0 ? pred / (float)st.force_limit : 1.0f);
                    note = (int)lroundf(pred);
                }
            } else {
                want = opt_slow;
            }
            if (peak >= 20.0f && rise <= peak - fmaxf(20.0f, peak / 3.0f)) {
                want = opt_slow;   /* the force has fallen a third: never a reason to go faster */
                falling_steps++;
            }
            if (!touching) {
                touching = 1;
                pred_at_contact = pred;
                if (have_model) {
                    printf("planner: run %u: contact; predicting force %.0f at the target, %.2f mm past contact "
                           "(ceiling %d), asking %d%%\n", run, (double)pred, (double)st.target_mm, (int)st.force_limit,
                           want);
                    trace_logf(PUNCTURE_TRACE_PLANNER, "planner: run %u: contact; predicting force %.0f at the target "
                               "(ceiling %d), asking %d%%", run, (double)pred, (int)st.force_limit, want);
                } else {
                    printf("planner: run %u: contact; no model, asking %d%%\n", run, want);
                    trace_logf(PUNCTURE_TRACE_PLANNER, "planner: run %u: contact; no model, asking %d%%", run, want);
                }
            }
        }

        rc = MsgSend(coid, &(guard_msg_t){ .type = GUARD_MSG_TYPE, .cmd = GUARD_CMD_PROPOSE, .arg = want, .note = note },
                     sizeof(guard_msg_t), &st, sizeof(st));
        if (rc == -1) {
            fprintf(stderr, "planner: MsgSend: %s\n", strerror(errno));
            struct timespec ts = { 0, 500 * 1000000L };
            nanosleep(&ts, NULL);
            clock_gettime(CLOCK_MONOTONIC, &next);
            continue;
        }
        if (st.state != last_state) {
            if (st.state == GUARD_STOPPED && st.run == run && touching) {
                printf("planner: run %u: guard stopped (%s) %.2f mm past contact, smoothed force %.0f; predicted force "
                       "at the target %.0f at contact, %.0f last; %u step(s) held slow because the force had fallen\n",
                       run, stop_name(st.last_stop), (double)st.press_mm, (double)st.smoothed,
                       (double)pred_at_contact, (double)pred, falling_steps);
                trace_logf(PUNCTURE_TRACE_PLANNER, "planner: run %u: guard stopped (%s); predicted force at the target "
                           "%.0f at contact, %.0f last", run, stop_name(st.last_stop), (double)pred_at_contact,
                           (double)pred);
            } else if (opt_verbose) {
                printf("planner: guard state %u, run %u\n", st.state, st.run);
            }
            last_state = st.state;
        }

        next.tv_nsec += (long)opt_period_ms * 1000000L;
        while (next.tv_nsec >= 1000000000L) {
            next.tv_nsec -= 1000000000L;
            next.tv_sec++;
        }
        struct timespec now;
        clock_gettime(CLOCK_MONOTONIC, &now);
        if (now.tv_sec > next.tv_sec + 1) {
            next = now;   /* far behind (the machine paused): start the cadence again */
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
    }
}
