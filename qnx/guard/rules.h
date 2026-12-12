/*
 * rules.h - the guard's stop rules: a needle that knows how deep it is.
 *
 * What the rig showed (11 Dec 2026, 1 kOhm divider, readings 0..1023): no force in free air; a
 * sharp contact (0 to about 100 counts within 0.5 mm of travel); then a steady climb for as long
 * as the needle moves, because the silicone grips the needle and is dragged down with it (about
 * 100 at contact to about 400 ten millimetres on), with steps and dips of up to about 25 counts
 * from the servo moving in small jumps. No drop. In the first millimetre after contact the hoop
 * settles on the sensor: the reading fell back to 0 for up to 14 ms at a time.
 *
 * So the guard finds the skin by touch and measures depth from that contact point. From contact
 * on, it stops on whichever comes first:
 *
 *   target depth   travel since contact reaches depth_mm: the normal, successful end of a run
 *   force ceiling  a reading reaches force_limit (counts; this one applies before contact too)
 *   obstruction    the force climbs faster than tissue does: its running peak rose more than
 *                  obstruct_slope counts per mm over the last obstruct_window_mm of travel, with
 *                  that window starting at least obstruct_from_mm past contact
 *   signal lost    the reading stays below lost_counts over the resting load for more than
 *                  lost_ms, from lost_from_mm past contact: the needle has come out, or the
 *                  sensor has failed
 *
 * and, before contact, no skin within reach: no contact by reach_mm of travel since ARM. At
 * rest the sensor reads 0, so an unplugged sensor looks like free air; this rule stops a needle
 * that would otherwise keep going because it never feels the skin.
 *
 * and, only when give_stop is set, the give: the detector's rise then quick fall (detector.h),
 * looked for only from give_from_mm past contact.
 *
 * Why the running peak: the slope is taken on the highest smoothed force seen so far in the run,
 * so a dip (the hoop rocking, the servo hunting) never makes the next rise look steep. A needle
 * meeting something hard drives the peak up as fast as the force itself.
 *
 * Travel is the guard's own estimate (the speeds it sent, times how long each lasted), passed in
 * with every sample as millimetres since the run was armed; the rules count depth from the travel
 * at contact. Times are the rig's own clock (rig_ms). Every count is a raw reading of the force
 * sensor through the 1 kOhm divider.
 *
 * Plain C with no QNX calls, so the same code runs inside the guard and on the Mac, where
 * tests/rules_test.c replays simulated presses and the rig's own recordings through it.
 */
#ifndef PUNCTURE_RULES_H
#define PUNCTURE_RULES_H

#include <stdint.h>

#include "detector.h"

typedef struct {
    float depth_mm;            /* target depth past contact, mm */
    int   force_limit;         /* force ceiling, counts */
    float obstruct_slope;      /* counts per mm of travel */
    float obstruct_window_mm;  /* the slope is taken over this much travel (at most 2 mm) */
    float obstruct_from_mm;    /* ...in a window that starts at least this far past contact */
    float lost_counts;         /* counts over the resting load */
    int   lost_ms;             /* ms below that level that mean the signal is lost */
    float lost_from_mm;        /* ...judged only from this far past contact */
    int   give_stop;           /* 1: the give is a stop rule too (off by default) */
    float give_from_mm;        /* the give is looked for only this far past contact */
    float reach_mm;            /* no contact by this much travel since ARM: stop (0 = off) */
} rules_params_t;

/* Events returned by rules_feed, as bits. Each stop event is returned once per run. */
#define RULE_EV_CONTACT  0x01  /* the needle has touched the skin: depth counts from here */
#define RULE_EV_CLICK    0x02  /* the piezo heard a click (recorded, not a stop) */
#define RULE_EV_GIVE     0x04  /* the detector saw a give: a stop only with give_stop */
#define RULE_EV_TARGET   0x08  /* target depth reached */
#define RULE_EV_LIMIT    0x10  /* force ceiling */
#define RULE_EV_OBSTRUCT 0x20  /* obstruction */
#define RULE_EV_LOST     0x40  /* signal lost after contact */
#define RULE_EV_NOSKIN   0x80  /* no skin within reach: no contact by reach_mm of travel */
#define RULE_EV_STOPS    (RULE_EV_TARGET | RULE_EV_LIMIT | RULE_EV_OBSTRUCT | RULE_EV_LOST | RULE_EV_NOSKIN)

#define RULES_HIST 256         /* points of (depth, running peak), at least 0.01 mm apart */

typedef struct {
    rules_params_t p;
    detector_t det;            /* smoothing, contact, the give */

    float    contact_travel;   /* travel when contact was seen */
    float    contact_force;    /* smoothed force then */
    float    press;            /* depth past contact, mm */
    float    env;              /* running peak of the smoothed force since contact */
    float    slope;            /* newest obstruction slope, counts/mm (0 until the window is open) */
    float    max_slope;        /* highest slope this run */
    float    hp[RULES_HIST];   /* ring of depths... */
    float    he[RULES_HIST];   /* ...and the running peak at each */
    int      hn, hi;           /* points held; index of the next point */

    int      low;              /* the reading is below the lost level... */
    uint32_t low_ms;           /* ...since this rig time */
    uint32_t longest_low_ms;   /* longest such stretch after contact, this run */

    int      fired;            /* RULE_EV_* stop and give bits already returned */
} rules_t;

void rules_default_params(rules_params_t *p);

/* Start a run. baseline is the resting load (the mean force before the run). */
void rules_reset(rules_t *r, const rules_params_t *p, const detector_params_t *dp, float baseline);

/* Feed one sample with the travel since the run was armed (mm). Returns RULE_EV_* bits. */
int rules_feed(rules_t *r, uint32_t rig_ms, int force, int piezo, float travel_mm);

/* The target-depth check alone, for travel that has moved on since the last sample (the guard
 * updates its travel every tick). Returns RULE_EV_TARGET once, when it is reached. */
int rules_travel(rules_t *r, float travel_mm);

#endif /* PUNCTURE_RULES_H */
