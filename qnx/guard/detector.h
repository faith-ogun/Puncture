/*
 * detector.h - the puncture detector: finds the moment the skin gives.
 *
 * As the needle presses, the force on the sensor rises while the skin
 * stretches, peaks, then falls sharply when the skin gives. The detector
 * watches for that shape: a rise of at least min_rise above the resting load,
 * then a fall of at least drop_frac of that rise within window_ms.
 *
 * Requiring the fall to be quick keeps a slow relaxation (the skin creeping
 * while the needle is held still) from counting as a give.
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
#define DET_EV_GIVE    0x2  /* the skin gave: stop now */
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
 * DET_EV_GIVE is returned once, on the sample where the give is seen. */
int detector_feed(detector_t *d, uint32_t rig_ms, int force, int piezo);

#endif /* PUNCTURE_DETECTOR_H */
