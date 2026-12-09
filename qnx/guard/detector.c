/*
 * detector.c - see detector.h.
 */
#include "detector.h"

#include <string.h>

void detector_default_params(detector_params_t *p)
{
    /* Starting values for the fake rig (noise about 6 counts, rise about 500).
     * The real skin and sensor set their own: tune after the hand test. */
    p->smooth_n = 8;
    p->contact_delta = 25.0f;
    p->min_rise = 80.0f;
    p->drop_frac = 0.35f;
    p->window_ms = 40;
    p->piezo_click = 300;
}

void detector_reset(detector_t *d, const detector_params_t *p, float baseline)
{
    memset(d, 0, sizeof(*d));
    d->p = *p;
    if (d->p.smooth_n < 1) {
        d->p.smooth_n = 1;
    }
    if (d->p.smooth_n > DET_SMOOTH_MAX) {
        d->p.smooth_n = DET_SMOOTH_MAX;
    }
    if (d->p.window_ms < 1) {
        d->p.window_ms = 1;
    }
    d->baseline = baseline;
    d->smoothed = baseline;
    d->peak = baseline;
}

/* Elapsed ms from a to b on the rig's clock, which wraps at 2^32. */
static uint32_t since(uint32_t a, uint32_t b)
{
    return b - a;
}

int detector_feed(detector_t *d, uint32_t rig_ms, int force, int piezo)
{
    int ev = 0;
    d->samples++;

    /* 1. Smooth: the mean of the last smooth_n samples. */
    if (d->ring_n == d->p.smooth_n) {
        d->ring_sum -= d->ring[d->ring_i];
    } else {
        d->ring_n++;
    }
    d->ring[d->ring_i] = force;
    d->ring_sum += force;
    d->ring_i = (d->ring_i + 1) % d->p.smooth_n;
    float s = (float)d->ring_sum / (float)d->ring_n;
    d->smoothed = s;

    if (s > d->peak) {
        d->peak = s;
        d->peak_ms = rig_ms;
    }

    /* 2. The highest smoothed value in the last window_ms. Entries leave from
     *    the back when a newer, higher value makes them irrelevant, and from
     *    the front when they are older than the window. */
    while (d->win_len > 0) {
        int back = (d->win_head + d->win_len - 1) % DET_WINDOW_MAX;
        if (d->win_v[back] > s) {
            break;
        }
        d->win_len--;
    }
    if (d->win_len == DET_WINDOW_MAX) {   /* only at very high sample rates */
        d->win_head = (d->win_head + 1) % DET_WINDOW_MAX;
        d->win_len--;
    }
    int slot = (d->win_head + d->win_len) % DET_WINDOW_MAX;
    d->win_ms[slot] = rig_ms;
    d->win_v[slot] = s;
    d->win_len++;
    while (d->win_len > 1 && since(d->win_ms[d->win_head], rig_ms) > (uint32_t)d->p.window_ms) {
        d->win_head = (d->win_head + 1) % DET_WINDOW_MAX;
        d->win_len--;
    }
    float top = d->win_v[d->win_head];

    /* 3. Contact: the needle is pressing once the force clears the resting load. */
    if (!d->touching && s >= d->baseline + d->p.contact_delta) {
        d->touching = 1;
        d->contact_ms = rig_ms;
        ev |= DET_EV_CONTACT;
    }

    /* 4. The give: a big enough rise, then a quick fall. */
    if (d->touching && !d->gave) {
        float rise = top - d->baseline;
        if (rise >= d->p.min_rise && top - s >= d->p.drop_frac * rise) {
            d->gave = 1;
            d->give_ms = rig_ms;
            d->give_from = top;
            d->give_to = s;
            ev |= DET_EV_GIVE;
        }
    }

    /* 5. The piezo's click is recorded beside the force, not used to stop. */
    if (!d->clicked && piezo >= d->p.piezo_click) {
        d->clicked = 1;
        d->click_ms = rig_ms;
        ev |= DET_EV_CLICK;
    }
    return ev;
}
