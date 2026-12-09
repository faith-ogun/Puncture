/*
 * puncture_dev.h - shared definitions for /dev/force and /dev/needle.
 *
 * The link to the rig (the Arduino, through the bridge on the Mac) is two
 * TCP connections that the QNX side opens out to the bridge. Inside QEMU's
 * user-mode network the Mac is 10.0.2.2.
 *
 *   rig -> QNX  (port 5601, read by rm_force), one line per sample:
 *       F <seq> <rig_ms> <force_raw> <piezo_raw> [<rig_state>]\n
 *         seq        sample counter on the rig (uint32, wraps)
 *         rig_ms     the rig's own clock, milliseconds (uint32, wraps)
 *         force_raw  force gauge reading, rig units (10-bit ADC on the Uno)
 *         piezo_raw  piezo reading, rig units
 *         rig_state  optional RIG_ST_* bits: what the rig itself is doing,
 *                    so QNX learns when the rig has halted the needle on its
 *                    own (its cut-out, or its stop button)
 *       Other lines are ignored, so the rig may send comments ("# ...").
 *
 *   QNX -> rig  (port 5602, written by rm_needle), one line per command:
 *       N <seq> <CMD> <arg>\n
 *         CMD is SPEED (arg 0..100, percent of the servo's top speed),
 *         STOP (arg 0), RESUME (arg 0), HB (heartbeat, arg 0) or
 *         HOME (arg 0: raise the needle to its start position; only while stopped).
 *       The rig halts the servo on its own if no line arrives for 150 ms.
 *
 * Writers of /dev/needle send text lines: "SPEED <n>", "STOP", "RESUME", "HB", "HOME".
 */
#ifndef PUNCTURE_DEV_H
#define PUNCTURE_DEV_H

#include <stdint.h>
#include <devctl.h>

#define PUNCTURE_BRIDGE_HOST     "10.0.2.2"
#define PUNCTURE_FORCE_PORT      5601
#define PUNCTURE_NEEDLE_PORT     5602

/* rm_needle stops forwarding heartbeats when its writer has been silent this long. */
#define PUNCTURE_WRITER_SILENT_MS 100
/* Heartbeat period from rm_needle to the rig while the writer is alive. */
#define PUNCTURE_HEARTBEAT_MS     50
/* The rig's own cut-out (implemented on the Arduino, and in bridge/fake_rig.py). */
#define PUNCTURE_RIG_CUTOUT_MS    150

/* rig_state bits in each sample. */
#define RIG_ST_LATCHED   0x1  /* the rig is halted and latched (until RESUME) */
#define RIG_ST_CUTOUT    0x2  /* ...and it was the rig's own 150 ms cut-out that halted it */
#define RIG_ST_MOVING    0x4  /* the servo is advancing */
#define RIG_ST_BUTTON    0x8  /* ...or the rig's stop button halted it */

/* One force sample, as stored by rm_force. */
typedef struct {
    uint32_t seq;        /* rig sample counter */
    uint32_t rig_ms;     /* rig clock, ms */
    int32_t  force_raw;  /* force gauge, rig units */
    int32_t  piezo_raw;  /* piezo, rig units */
    int32_t  rig_state;  /* RIG_ST_* bits, or -1 if the rig did not send them */
    uint32_t spare;
    uint64_t rx_ns;      /* CLOCK_MONOTONIC on QNX when the line arrived */
} puncture_sample_t;

/* devctl(DCMD_FORCE_LATEST): the newest sample and its age. */
typedef struct {
    puncture_sample_t sample;
    uint64_t          age_ns;    /* now - sample.rx_ns */
    uint64_t          total;     /* samples received since rm_force started */
    uint32_t          valid;     /* 0 until the first sample arrives */
    uint32_t          connected; /* 1 while the link to the bridge is up */
} force_latest_t;

/* devctl(DCMD_FORCE_SINCE): every sample from a given index on, so a reader
 * that polls (the guard) sees each one, however the link bunches them.
 * Samples are numbered from 0 since rm_force started. */
#define FORCE_SINCE_MAX 64
typedef struct {
    uint64_t from;       /* in:  index of the first sample wanted */
    uint64_t first;      /* out: index of samples[0]; later than from if the ring overwrote some */
    uint64_t total;      /* out: samples stored so far */
    uint32_t count;      /* out: samples returned; ask again from first + count if count == FORCE_SINCE_MAX */
    uint32_t connected;  /* out: 1 while the link to the bridge is up */
    puncture_sample_t samples[FORCE_SINCE_MAX];
} force_since_t;

/* devctl(DCMD_FORCE_STATUS): counters for the link. */
typedef struct {
    uint64_t total;        /* samples stored */
    uint64_t bad_lines;    /* lines that did not parse */
    uint64_t seq_gaps;     /* samples missing according to seq */
    uint32_t connected;
    uint32_t reconnects;
} force_status_t;

/* devctl(DCMD_NEEDLE_STATUS). */
typedef struct {
    uint32_t connected;      /* 1 while the link to the bridge is up */
    uint32_t latched;        /* 1 after STOP until RESUME */
    int32_t  speed;          /* last speed sent, 0..100 */
    uint32_t has_writer;     /* 1 while a writer holds /dev/needle open */
    uint64_t commands_sent;  /* lines sent to the rig, heartbeats included */
    uint64_t writer_age_ns;  /* time since the writer's last command */
    uint32_t heartbeating;   /* 1 while heartbeats are being forwarded */
    uint32_t reconnects;
} needle_status_t;

#define DCMD_FORCE_LATEST  __DIOF(_DCMD_MISC, 0x50, force_latest_t)
#define DCMD_FORCE_STATUS  __DIOF(_DCMD_MISC, 0x51, force_status_t)
#define DCMD_FORCE_SINCE   __DIOTF(_DCMD_MISC, 0x52, force_since_t)
#define DCMD_NEEDLE_STATUS __DIOF(_DCMD_MISC, 0x60, needle_status_t)

/* User event codes in QNX kernel traces (tracelogger): each program writes what it decided
 * into the trace as a string, beside the kernel's own events. */
#define PUNCTURE_TRACE_GUARD   100   /* the guard's event log: armed, contact, give, HOLD, STOP */
#define PUNCTURE_TRACE_PLANNER 200   /* the planner: contact and its prediction, the guard's stop */
#define PUNCTURE_TRACE_NEEDLE  300   /* rm_needle: the writer gone (needle stopped), heartbeats stopped */

#endif /* PUNCTURE_DEV_H */
