/*
 * detector.h - the detector: smooths the force, finds contact, and can find a give.
 *
 * Contact: the smoothed force clears the resting load by contact_delta. The guard measures
 * depth from that moment (rules.h).
 *
 * The give: a layer that gives makes the force rise, peak, then fall sharply. The detector
 * watches for that shape: a rise of at least min_rise above the resting load, then a fall of
 * at least drop_frac of that rise within window_ms. Requiring the fall to be quick keeps a slow
 * relaxation (the skin creeping while the needle is held still) from counting as a give.
 *
 * The 3 mm practice skin never gives (11 Dec 2026: thirteen pushes, no drop), so the guard runs
 * with the give off by default and stops on depth instead (rules.h). The detector still reports
 * a give it sees, for a layer that does give (a film over the skin), and the guard can make it
 * a stop rule again (guard -g). While give_armed is 0 it does not look for one: the guard arms
 * it only from 2 mm past contact, because the hoop settling on the sensor after contact makes
 * falls of up to 100% within 40 ms (measured on the rig's own recordings).
 *
 * Plain C with no QNX calls, so it is tested on the Mac (tests/detector_test.c)
 * and runs unchanged inside the guard. Times are the rig's own clock (rig_ms),
 * so bursty delivery over the link does not change what it detects.
 */
#ifndef PUNCTURE_DETECTOR_H
#define PUNCTURE_DETECTOR_H

#include <stdint.h>

typedef struct {
    int   smooth_n;        /* moving average length, samples (1..64) */
    float contact_delta;   /* counts above the resting load that mean the needle is touching */
    float min_rise;        /* a give needs a peak at least this far above the resting load */
    float drop_frac;       /* a give is a fall of at least this fraction of the rise... */
    int   window_ms;       /* ...within this many ms of the highest point */
    int   piezo_click;     /* piezo counts that mean a click (recorded, not a trigger) */
} detector_params_t;

/* Events returned by detector_feed, as bits. */
#define DET_EV_CONTACT 0x1  /* the needle has started pressing */
#define DET_EV_GIVE    0x2  /* the force rose and fell quickly: a give */
#define DET_EV_CLICK   0x4  /* the piezo heard a click */

#define DET_SMOOTH_MAX 64
#define DET_WINDOW_MAX 1024  /* window entries; at 1 kHz, about one second */

typedef struct {
    detector_params_t p;
    float    baseline;       /* resting load when the run started */

    /* moving average */
    int      ring[DET_SMOOTH_MAX];
    int      ring_n, ring_i;
    long     ring_sum;

    /* sliding maximum of the smoothed force over window_ms (a monotonic queue) */
    uint32_t win_ms[DET_WINDOW_MAX];
    float    win_v[DET_WINDOW_MAX];
    int      win_head, win_len;

    /* what has happened in this run */
    float    smoothed;       /* newest smoothed force */
    float    peak;           /* highest smoothed force since the run started */
    uint32_t peak_ms;
    int      touching;
    uint32_t contact_ms;
    int      give_armed;     /* 1: look for a give (detector_reset sets it) */
    int      gave;
    uint32_t give_ms;
    float    give_from;      /* the window's highest point when the give was seen */
    float    give_to;        /* the smoothed force at that moment */
    int      clicked;
    uint32_t click_ms;
    uint64_t samples;
} detector_t;

void detector_default_params(detector_params_t *p);

/* Start a run. baseline is the resting load (mean force before the run). */
void detector_reset(detector_t *d, const detector_params_t *p, float baseline);

/* Feed one sample. Returns DET_EV_* bits for what this sample revealed.
 * DET_EV_GIVE is returned once, on the sample where the give is seen, and only while
 * give_armed is set. */
int detector_feed(detector_t *d, uint32_t rig_ms, int force, int piezo);

#endif /* PUNCTURE_DETECTOR_H */
