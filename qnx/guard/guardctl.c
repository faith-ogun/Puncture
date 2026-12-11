/*
 * guardctl - talk to the guard from the shell.
 *
 *   guardctl status            print the guard's state
 *   guardctl arm | home | stop the operator's commands
 *   guardctl plan [-f free] [-c contact] [-p period_ms] [-q quiet_after_ms] [-P prio]
 *                              a scripted stand-in for the planner: proposes
 *                              `free` percent until the needle touches, then
 *                              `contact` percent, every period_ms. With -q it
 *                              goes silent (but stays alive) after that long,
 *                              which the guard must treat as a fault.
 *   guardctl runs N [-t timeout_s] [-a arm_wait_s]
 *                              N runs in a row: HOME, ARM (retried for up to
 *                              arm_wait_s, default 10, while HOME raises the
 *                              needle: 8 mm/s on the rig, about 5.6 s from
 *                              45 mm), wait for the stop, print one line per
 *                              run and the counts.
 *
 * guardctl only asks. The guard decides, and only the guard writes to /dev/needle.
 */
#include <errno.h>
#include <inttypes.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include <sys/dispatch.h>
#include <sys/neutrino.h>

#include "puncture_guard.h"
#include "link.h"

static const char *state_name(uint32_t s)
{
    static const char *names[] = { "IDLE", "ADVANCE", "HOLD", "STOPPED" };
    return s < 4 ? names[s] : "?";
}

static const char *stop_name(uint32_t s)
{
    static const char *names[] = { "none", "the layer gave", "force ceiling", "signal lost after contact",
                                   "operator", "run too long", "guard paused", "target depth reached",
                                   "rig halted it", "obstruction", "no skin within reach" };
    return s < GUARD_STOP_KINDS ? names[s] : "?";
}

static int guard_open(void)
{
    int coid = name_open(PUNCTURE_GUARD_NAME, 0);
    if (coid == -1) {
        fprintf(stderr, "guardctl: cannot reach the guard (%s): is it running?\n", strerror(errno));
        exit(EXIT_FAILURE);
    }
    return coid;
}

static int guard_send(int coid, int cmd, int arg, guard_status_t *st)
{
    guard_msg_t m = { .type = GUARD_MSG_TYPE, .cmd = (uint16_t)cmd, .arg = arg, .note = -1 };
    if (MsgSend(coid, &m, sizeof(m), st, sizeof(*st)) == -1) {
        return errno;
    }
    return st->result;
}

static void msleep(int ms)
{
    struct timespec ts = { ms / 1000, (long)(ms % 1000) * 1000000L };
    nanosleep(&ts, NULL);
}

static void print_status(const guard_status_t *st)
{
    printf("state %s", state_name(st->state));
    if (st->state == GUARD_HOLD) {
        printf(" (hold bits 0x%x)", st->hold);
    }
    printf(", run %u, speed %d (proposed %d), force %d, smoothed %.0f, resting %.0f, peak %.0f, contact %u\n",
           st->run, st->speed, st->proposal, st->force, st->smoothed, st->baseline, st->peak, st->contact);
    printf("depth %.2f mm past contact (target %.2f), slope %.0f counts/mm; force ceiling %d\n", st->press_mm,
           st->target_mm, st->slope, st->force_limit);
    printf("last stop: %s", stop_name(st->last_stop));
    if (st->last_stop == GUARD_STOP_GIVE) {
        printf(" (fell from %.0f to %.0f, %u ms after contact)", st->give_from, st->give_to, st->give_after_contact_ms);
    }
    printf("\nstops: target depth reached %u, obstruction %u, force ceiling %u, signal lost %u, the layer gave %u, "
           "operator %u, too long %u, guard paused %u, rig halted it %u, no skin within reach %u; holds %u\n", st->stops_target,
           st->stops_obstruct, st->stops_limit, st->stops_lost, st->stops_give, st->stops_operator, st->stops_timeout,
           st->stops_paused, st->stops_rig, st->stops_noskin, st->holds);
    printf("ticks %" PRIu64 ", late %" PRIu64 "; samples %" PRIu64 ", missed %" PRIu64 "; proposals %" PRIu64 "\n",
           st->ticks, st->late_ticks, st->samples, st->missed_samples, st->proposals);
    printf("diagnostics (this emulated machine, not for publishing): longest tick gap %u us, longest tick work %u us, "
           "oldest sample while running %u us\n", st->max_tick_gap_us, st->max_tick_work_us, st->max_sample_age_us);
    printf("last event: %s\n", st->last_event);
}

static int cmd_plan(int argc, char *argv[])
{
    int free_speed = 80, contact_speed = 30, period_ms = 10, quiet_ms = -1, prio = 10;
    int c;
    optind = 1;
    while ((c = getopt(argc, argv, "f:c:p:q:P:")) != -1) {
        switch (c) {
        case 'f': free_speed = atoi(optarg); break;
        case 'c': contact_speed = atoi(optarg); break;
        case 'p': period_ms = atoi(optarg); break;
        case 'q': quiet_ms = atoi(optarg); break;
        case 'P': prio = atoi(optarg); break;
        default: return 2;
        }
    }
    int rc = link_set_fifo(prio);
    if (rc != 0) {
        fprintf(stderr, "guardctl plan: priority %d not set: %s\n", prio, strerror(rc));
    }
    int coid = guard_open();
    printf("plan: proposing %d%% in free air, %d%% once touching, every %d ms%s\n", free_speed, contact_speed,
           period_ms, quiet_ms >= 0 ? " (will go silent)" : "");
    fflush(stdout);
    uint64_t start = link_now_ns();
    guard_status_t st = { 0 };
    uint32_t last_state = 99, last_contact = 99;
    for (;;) {
        if (quiet_ms >= 0 && (link_now_ns() - start) / 1000000ULL >= (uint64_t)quiet_ms) {
            printf("plan: going silent now (still running)\n");
            fflush(stdout);
            for (;;) {
                pause();
            }
        }
        int want = st.contact ? contact_speed : free_speed;
        rc = guard_send(coid, GUARD_CMD_PROPOSE, want, &st);
        if (rc != EOK) {
            fprintf(stderr, "plan: MsgSend: %s\n", strerror(rc));
            msleep(500);
            continue;
        }
        if (st.state != last_state || st.contact != last_contact) {
            printf("plan: guard %s, contact %u, proposing %d\n", state_name(st.state), st.contact,
                   st.contact ? contact_speed : free_speed);
            fflush(stdout);
            last_state = st.state;
            last_contact = st.contact;
        }
        msleep(period_ms);
    }
}

static int send_retry(int coid, int cmd, guard_status_t *st, int tries)
{
    int rc = EAGAIN;
    for (int i = 0; i < tries; i++) {
        rc = guard_send(coid, cmd, 0, st);
        if (rc != EAGAIN) {
            break;
        }
        msleep(100);
    }
    return rc;
}

static int cmd_runs(int argc, char *argv[])
{
    if (argc < 2) {
        fprintf(stderr, "usage: guardctl runs N [-t timeout_s] [-a arm_wait_s]\n");
        return 2;
    }
    int n = atoi(argv[1]);
    int timeout_s = 25;    /* after the guard's own run timeout (20 s), so the guard ends it first */
    int arm_wait_s = 10;   /* HOME rises at 8 mm/s: about 5.6 s from 45 mm, plus margin */
    int c;
    optind = 2;
    while ((c = getopt(argc, argv, "t:a:")) != -1) {
        if (c == 't') {
            timeout_s = atoi(optarg);
        } else if (c == 'a') {
            arm_wait_s = atoi(optarg);
        } else {
            return 2;
        }
    }
    int coid = guard_open();
    guard_status_t st;
    int count[GUARD_STOP_KINDS] = { 0 }, failed = 0;
    for (int i = 1; i <= n; i++) {
        int rc = guard_send(coid, GUARD_CMD_STATUS, 0, &st);
        if (rc == EOK && st.state != GUARD_IDLE) {
            rc = guard_send(coid, GUARD_CMD_HOME, 0, &st);
        }
        if (rc != EOK) {
            printf("run %d: HOME failed: %s\n", i, strerror(rc));
            failed++;
            continue;
        }
        msleep(400);   /* let the resting load settle with the needle up */
        rc = send_retry(coid, GUARD_CMD_ARM, &st, arm_wait_s * 10);   /* the guard refuses while the needle rises */
        if (rc != EOK) {
            printf("run %d: ARM failed: %s (%s)\n", i, strerror(rc), st.last_event);
            failed++;
            continue;
        }
        uint32_t run = st.run;
        uint64_t start = link_now_ns();
        int timed_out = 0;
        uint32_t holds_before = st.holds;
        for (;;) {
            msleep(20);
            guard_send(coid, GUARD_CMD_STATUS, 0, &st);
            if (st.state == GUARD_STOPPED || st.state == GUARD_IDLE) {
                break;
            }
            if ((link_now_ns() - start) / 1000000000ULL >= (uint64_t)timeout_s) {
                guard_send(coid, GUARD_CMD_STOP, 0, &st);
                timed_out = 1;
                break;
            }
        }
        double secs = (double)(link_now_ns() - start) / 1e9;
        count[st.last_stop < GUARD_STOP_KINDS ? st.last_stop : 0]++;
        printf("run %d (guard run %u): %s%s after %.1f s; resting %.0f", i, run,
               stop_name(st.last_stop), timed_out ? " (guardctl timeout)" : "", secs, st.baseline);
        if (st.contact) {
            printf(", contact at %.0f, %.2f mm past contact, peak %.0f, slope %.0f counts/mm", st.contact_force,
                   st.press_mm, st.peak, st.slope);
        } else {
            printf(", no contact");
        }
        if (st.last_stop == GUARD_STOP_GIVE) {
            printf(", fell to %.0f (%.0f%% of the rise), %u ms after contact", st.give_to,
                   100.0f * (st.give_from - st.give_to) / (st.give_from - st.baseline), st.give_after_contact_ms);
        }
        if (st.holds != holds_before) {
            printf(", %u hold(s)", st.holds - holds_before);
        }
        printf("\n");
        fflush(stdout);
    }
    guard_send(coid, GUARD_CMD_HOME, 0, &st);
    printf("--- %d runs: target depth reached %d, obstruction %d, force ceiling %d, signal lost %d, the layer gave %d, "
           "operator %d, too long %d, guard paused %d, rig halted it %d, no skin within reach %d, failed to start %d\n", n,
           count[GUARD_STOP_TARGET], count[GUARD_STOP_OBSTRUCT], count[GUARD_STOP_LIMIT], count[GUARD_STOP_LOST],
           count[GUARD_STOP_GIVE], count[GUARD_STOP_OPERATOR], count[GUARD_STOP_TIMEOUT], count[GUARD_STOP_PAUSED],
           count[GUARD_STOP_RIG], count[GUARD_STOP_NOSKIN], failed);
    printf("guard totals: ticks %" PRIu64 ", late %" PRIu64 "; samples %" PRIu64 ", missed %" PRIu64 "\n",
           st.ticks, st.late_ticks, st.samples, st.missed_samples);
    return failed ? 1 : 0;
}

int main(int argc, char *argv[])
{
    if (argc < 2) {
        fprintf(stderr, "usage: guardctl status | arm | home | stop | plan [...] | runs N [...]\n");
        return 2;
    }
    const char *what = argv[1];
    if (strcmp(what, "plan") == 0) {
        return cmd_plan(argc - 1, argv + 1);
    }
    if (strcmp(what, "runs") == 0) {
        return cmd_runs(argc - 1, argv + 1);
    }
    int cmd = strcmp(what, "status") == 0 ? GUARD_CMD_STATUS
            : strcmp(what, "arm") == 0    ? GUARD_CMD_ARM
            : strcmp(what, "home") == 0   ? GUARD_CMD_HOME
            : strcmp(what, "stop") == 0   ? GUARD_CMD_STOP
                                          : 0;
    if (cmd == 0) {
        fprintf(stderr, "guardctl: unknown command %s\n", what);
        return 2;
    }
    int coid = guard_open();
    guard_status_t st;
    int rc = guard_send(coid, cmd, 0, &st);
    if (cmd != GUARD_CMD_STATUS) {
        printf("%s: %s\n", what, rc == EOK ? "done" : strerror(rc));
    }
    print_status(&st);
    return rc == EOK ? 0 : 1;
}
