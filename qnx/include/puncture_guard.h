/*
 * puncture_guard.h - messages to and from the guard.
 *
 * The guard finds the skin by touch and stops the needle at a set depth past that contact point,
 * or earlier on its force ceiling, an obstruction or a lost signal (guard/rules.h), whatever the
 * planner asks.
 *
 * The guard registers the name "puncture_guard" (name_attach). A client opens
 * it with name_open() and talks to it with MsgSend(): it sends a guard_msg_t
 * and gets a guard_status_t back.
 *
 *   PROPOSE <speed>  the planner's suggested speed, 0..100 (send every few ms;
 *                    if proposals stop, the guard holds the needle)
 *   STATUS           just the status
 *   ARM              start a run (only from IDLE, with fresh force data)
 *   HOME             raise the needle to its start (only when not moving)
 *   STOP             the operator's stop
 *
 * The guard decides; clients only ask. Only the guard writes to /dev/needle.
 */
#ifndef PUNCTURE_GUARD_H
#define PUNCTURE_GUARD_H

#include <stdint.h>
#include <sys/iomsg.h>

#define PUNCTURE_GUARD_NAME "puncture_guard"
#define GUARD_MSG_TYPE      (_IO_MAX + 0x10)   /* outside the range of I/O messages */

enum guard_cmd {
    GUARD_CMD_STATUS = 1,
    GUARD_CMD_PROPOSE,
    GUARD_CMD_ARM,
    GUARD_CMD_HOME,
    GUARD_CMD_STOP,
};

enum guard_state {
    GUARD_IDLE = 0,    /* needle stopped and latched; ready to arm */
    GUARD_ADVANCE,     /* run in progress, needle moving at the allowed speed */
    GUARD_HOLD,        /* run in progress, needle held still because of a fault */
    GUARD_STOPPED,     /* run over, needle stopped and latched; HOME next */
};

/* Why the guard is holding (bits). */
#define GUARD_HOLD_FORCE_STALE  0x01u  /* no fresh force sample */
#define GUARD_HOLD_FORCE_LINK   0x02u  /* /dev/force has lost the rig */
#define GUARD_HOLD_PLANNER      0x04u  /* no proposal from the planner */
#define GUARD_HOLD_SENSOR_LOW   0x08u  /* force below the resting load: sensor unplugged? (only with a
                                          resting load above guard -l; the 1 kOhm rig rests at 0) */
#define GUARD_HOLD_NEEDLE_LINK  0x10u  /* /dev/needle has lost the rig */

/* Why the last run stopped. The numbers are kept from before 11 Dec 2026 (the trace's stop
 * column holds them), so obstruction is added at the end. guard/rules.h explains the rules. */
enum guard_stop {
    GUARD_STOP_NONE = 0,
    GUARD_STOP_GIVE,       /* the give detector saw a layer give (a stop only with guard -g) */
    GUARD_STOP_LIMIT,      /* force ceiling: a reading reached the guard's limit */
    GUARD_STOP_LOST,       /* signal lost after contact: the needle came out, or the sensor failed */
    GUARD_STOP_OPERATOR,   /* STOP from the operator */
    GUARD_STOP_TIMEOUT,    /* the run went on too long */
    GUARD_STOP_PAUSED,     /* the guard itself was paused too long to trust the run */
    GUARD_STOP_TARGET,     /* target depth reached: the normal end of a run */
    GUARD_STOP_RIG,        /* the rig halted the needle itself (cut-out or stop button) */
    GUARD_STOP_OBSTRUCT,   /* obstruction: the force climbed faster than tissue does */
    GUARD_STOP_NOSKIN,     /* no skin within reach: no contact by guard -R mm of travel */
    GUARD_STOP_KINDS
};

typedef struct {
    uint16_t type;   /* GUARD_MSG_TYPE */
    uint16_t cmd;    /* enum guard_cmd */
    int32_t  arg;    /* PROPOSE: speed 0..100 */
    int32_t  note;   /* PROPOSE: the planner's own note, kept in the trace (the AI's
                      * predicted force at the target depth, in counts); -1 = none */
} guard_msg_t;

typedef struct {
    int32_t  result;         /* ARM, HOME, STOP: 0 if done, else an errno value */
    uint32_t state;          /* enum guard_state */
    uint32_t hold;           /* GUARD_HOLD_* bits while holding */
    uint32_t last_stop;      /* enum guard_stop for the last run */
    uint32_t run;            /* runs armed since the guard started */
    uint32_t contact;        /* 1 once the needle touches the skin in this run */
    int32_t  speed;          /* speed the guard is commanding */
    int32_t  proposal;       /* the planner's last proposal */
    int32_t  force;          /* newest raw force sample */
    float    smoothed;       /* the detector's smoothed force */
    float    baseline;       /* resting load at ARM */
    float    peak;           /* highest smoothed force in this run */
    float    give_from;      /* last give: the window's highest point... */
    float    give_to;        /* ...and the force when the fall was seen */
    uint32_t give_after_contact_ms;  /* last give: rig ms from contact to give */
    uint32_t stops_give, stops_limit, stops_lost, stops_operator, stops_timeout, stops_paused, stops_target, stops_rig;
    uint32_t stops_obstruct;
    float    press_mm;       /* depth past contact: the guard's estimate of travel since contact,
                              * from the speeds it sent */
    float    target_mm;      /* the target depth past contact (guard -D) */
    int32_t  force_limit;    /* the force ceiling, counts (guard -L) */
    float    slope;          /* newest obstruction slope: counts per mm over the window (guard -W) */
    float    contact_force;  /* smoothed force when contact was seen in this run */
    uint32_t holds;          /* times the guard entered HOLD */
    uint64_t ticks;          /* timer ticks handled */
    uint64_t late_ticks;     /* ticks that came more than 1.5 periods after the last */
    uint64_t samples;        /* force samples read */
    uint64_t missed_samples; /* samples the guard never saw (overwritten before it read them) */
    uint64_t proposals;      /* PROPOSE messages received */
    uint32_t max_tick_gap_us;    /* diagnostics only: longest gap between ticks */
    uint32_t max_sample_age_us;  /* diagnostics only: oldest newest-sample seen while running */
    uint32_t max_tick_work_us;   /* diagnostics only: longest time one tick's work took */
    char     last_event[96];
    uint32_t stops_noskin;   /* no skin within reach */
    float    reach_mm;       /* no contact by this much travel stops the run (guard -R; 0 = off) */
} guard_status_t;

#endif /* PUNCTURE_GUARD_H */
