/*
 * rules.c - see rules.h.
 */
#include "rules.h"

#include <string.h>

#define HIST_STEP_MM 0.01f   /* closer depths update the newest point */

void rules_default_params(rules_params_t *p)
{
    /* Counts are raw readings through the 1 kOhm divider. On the rig's two 1 kOhm recordings
     * (11 Dec 2026, 1 and 5 mm/s) the force was about 310 to 335 at 5 mm past contact and
     * never above 403 within 10 mm. Their running peak rose at most 98 counts per mm over any
     * 0.5 mm window starting 1 mm or more past contact (211 and 436 on the raw smoothed force,
     * and 220 on the running peak with the window starting at contact), and the reading stayed
     * under 15 for at most 14 ms at a time after contact. The obstruction values are provisional
     * until a coin under the skin on the rig sets them. */
    p->depth_mm = 5.0f;
    p->force_limit = 600;
    p->obstruct_slope = 300.0f;   /* 12 Dec: tissue reached 163 counts/mm at the new landing spot */
    p->obstruct_window_mm = 0.5f;
    p->obstruct_from_mm = 1.0f;
    p->lost_counts = 15.0f;
    p->lost_ms = 100;             /* 12 Dec: dropouts of up to 18 ms from 1 mm past contact */
    p->lost_from_mm = 2.0f;       /* 12 Dec: two false stops at 1.03 mm with the gate at 1.0 mm */
    p->give_stop = 0;
    p->give_from_mm = 2.0f;
    /* Contact came at 47.4 mm of travel on the rig with the arm length measured (12 Dec 2026,
     * ARM_MM 73, needle moved in towards the centre of the skin); 31.6 to 36.0 mm before that,
     * with the needle further out and millimetres estimated (11 Dec). Ten millimetres of margin. */
    p->reach_mm = 57.0f;
}

void rules_reset(rules_t *r, const rules_params_t *p, const detector_params_t *dp, float baseline)
{
    memset(r, 0, sizeof(*r));
    r->p = *p;
    if (r->p.obstruct_window_mm < 0.05f) {
        r->p.obstruct_window_mm = 0.05f;
    }
    if (r->p.obstruct_window_mm > 2.0f) {   /* the ring holds at least 2.56 mm */
        r->p.obstruct_window_mm = 2.0f;
    }
    if (r->p.obstruct_from_mm < 0.0f) {
        r->p.obstruct_from_mm = 0.0f;
    }
    detector_reset(&r->det, dp, baseline);
    r->det.give_armed = 0;
}

/* Add (depth, running peak) to the ring, or update the newest point if the needle has not moved
 * HIST_STEP_MM since it. */
static void hist_add(rules_t *r, float press, float env)
{
    if (r->hn > 0) {
        int last = (r->hi + RULES_HIST - 1) % RULES_HIST;
        if (press < r->hp[last] + HIST_STEP_MM) {
            r->he[last] = env;
            return;
        }
    }
    r->hp[r->hi] = press;
    r->he[r->hi] = env;
    r->hi = (r->hi + 1) % RULES_HIST;
    if (r->hn < RULES_HIST) {
        r->hn++;
    }
}

/* The running peak at depth q, by a straight line between the points either side (the oldest
 * point's value before it). */
static float hist_env_at(const rules_t *r, float q)
{
    int idx = (r->hi + RULES_HIST - 1) % RULES_HIST;
    float after_p = r->hp[idx], after_e = r->he[idx];
    if (q >= after_p) {
        return after_e;
    }
    for (int k = 1; k < r->hn; k++) {
        idx = (idx + RULES_HIST - 1) % RULES_HIST;
        float p = r->hp[idx], e = r->he[idx];
        if (p <= q) {
            float span = after_p - p;
            float a = span > 0.0f ? (q - p) / span : 0.0f;
            return e + a * (after_e - e);
        }
        after_p = p;
        after_e = e;
    }
    return after_e;
}

static int depth_check(rules_t *r, float travel_mm)
{
    if (!r->det.touching) {
        if (r->p.reach_mm > 0.0f && travel_mm > r->p.reach_mm && !(r->fired & RULE_EV_NOSKIN)) {
            r->fired |= RULE_EV_NOSKIN;
            return RULE_EV_NOSKIN;
        }
        return 0;
    }
    float press = travel_mm - r->contact_travel;
    r->press = press > 0.0f ? press : 0.0f;
    if (r->press >= r->p.depth_mm && !(r->fired & RULE_EV_TARGET)) {
        r->fired |= RULE_EV_TARGET;
        return RULE_EV_TARGET;
    }
    return 0;
}

int rules_travel(rules_t *r, float travel_mm)
{
    return depth_check(r, travel_mm);
}

int rules_feed(rules_t *r, uint32_t rig_ms, int force, int piezo, float travel_mm)
{
    int ev = 0;
    detector_t *d = &r->det;
    int was_touching = d->touching;

    /* The give is looked for only once the needle is give_from_mm past contact. */
    d->give_armed = was_touching && travel_mm - r->contact_travel >= r->p.give_from_mm;
    int dev = detector_feed(d, rig_ms, force, piezo);
    if (dev & DET_EV_CLICK) {
        ev |= RULE_EV_CLICK;
    }
    if ((dev & DET_EV_GIVE) && !(r->fired & RULE_EV_GIVE)) {
        r->fired |= RULE_EV_GIVE;
        ev |= RULE_EV_GIVE;
    }

    /* The force ceiling holds throughout the run. */
    if (force >= r->p.force_limit && !(r->fired & RULE_EV_LIMIT)) {
        r->fired |= RULE_EV_LIMIT;
        ev |= RULE_EV_LIMIT;
    }
    if (!d->touching) {
        return ev;
    }
    if (dev & DET_EV_CONTACT) {
        ev |= RULE_EV_CONTACT;
        r->contact_travel = travel_mm;
        r->contact_force = d->smoothed;
        r->env = d->smoothed;
        r->hn = r->hi = 0;
    }

    /* Target depth. */
    ev |= depth_check(r, travel_mm);

    /* Obstruction: the running peak's rise over the last window of travel. */
    if (d->smoothed > r->env) {
        r->env = d->smoothed;
    }
    hist_add(r, r->press, r->env);
    float w = r->p.obstruct_window_mm;
    if (r->press >= r->p.obstruct_from_mm + w) {
        r->slope = (r->env - hist_env_at(r, r->press - w)) / w;
        if (r->slope > r->max_slope) {
            r->max_slope = r->slope;
        }
        if (r->slope > r->p.obstruct_slope && !(r->fired & RULE_EV_OBSTRUCT)) {
            r->fired |= RULE_EV_OBSTRUCT;
            ev |= RULE_EV_OBSTRUCT;
        }
    }

    /* Signal lost: below the lost level for more than lost_ms of rig time, judged only from
     * lost_from_mm past contact. In the first millimetre the skin settles under the tip and the
     * reading can fall to 0 for up to 177 ms (the rig, 12 Dec 2026, needle towards the centre). */
    if (r->press >= r->p.lost_from_mm && (float)force < d->baseline + r->p.lost_counts) {
        if (!r->low) {
            r->low = 1;
            r->low_ms = rig_ms;
        }
        uint32_t lasted = rig_ms - r->low_ms;   /* the rig's clock wraps at 2^32 */
        if (lasted > r->longest_low_ms) {
            r->longest_low_ms = lasted;
        }
        if (lasted > (uint32_t)r->p.lost_ms && !(r->fired & RULE_EV_LOST)) {
            r->fired |= RULE_EV_LOST;
            ev |= RULE_EV_LOST;
        }
    } else {
        r->low = 0;
    }
    return ev;
}
