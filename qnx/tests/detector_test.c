/*
 * detector_test.c - tests for the detector (guard/detector.c), run on the Mac:
 *
 *     make -C qnx host-test
 *
 * The detector smooths the force, finds contact and can find a give. The 3 mm practice skin
 * never gives, so the guard runs with the give off and stops on depth (guard/rules.h); the give
 * is kept for a layer that does give, and these cases test it on simulated force curves that
 * rise, peak and fall to the shaft's friction when the layer gives. Each case checks that the
 * detector never fires before the give, always fires after it, and how many ms of rig time it
 * needs. tests/rules_test.c tests the guard's own stop rules, and the give's gate, on curves
 * like the rig's and on the rig's own recordings.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "detector.h"

static uint64_t rng_state = 88172645463325252ULL;

static double uniform(void)
{
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return (double)(rng_state >> 11) / 9007199254740992.0;
}

static double gauss(void)
{
    double u = uniform(), v = uniform();
    if (u < 1e-12) {
        u = 1e-12;
    }
    return sqrt(-2.0 * log(u)) * cos(2.0 * M_PI * v);
}

static int clampi(double x)
{
    long v = lround(x);
    return (int)(v < 0 ? 0 : v > 1023 ? 1023 : v);
}

typedef struct {
    double baseline, peak, friction, noise;
    double contact_mm, break_mm;   /* travel to first touch; stretch before the give */
    double mm_per_s;
    /* optional pause partway up the rise, with the skin relaxing */
    double hold_at_frac, hold_s, relax_frac, relax_tau_s;
    int    never_gives;            /* the skin does not give (rises until the run ends) */
    uint32_t start_ms;
} curve_t;

typedef struct {
    int    fired;          /* the detector reported a give */
    int    early;          /* ...before the skin actually gave */
    double delay_ms;       /* rig ms from the real give to the detection */
    int    contact_seen;
} outcome_t;

static outcome_t run_curve(const curve_t *c, const detector_params_t *p, double max_s)
{
    detector_t d;
    detector_reset(&d, p, (float)c->baseline);
    outcome_t o = {0};
    double pos = 0.0, t = 0.0, dt = 0.001;
    int gave = 0;
    double give_t = -1.0;
    double hold_left = c->hold_s, relax = 0.0;
    int held = 0;

    for (uint32_t ms = c->start_ms; t < max_s; ms++, t += dt) {
        double depth = pos - c->contact_mm;
        double f;
        if (depth <= 0) {
            f = c->baseline;
        } else if (!gave) {
            double frac = depth / c->break_mm;
            if (frac > 1.0) {
                frac = 1.0;
            }
            f = c->baseline + c->peak * (0.6 * frac + 0.4 * frac * frac);
            if (depth >= c->break_mm && !c->never_gives) {
                gave = 1;
                give_t = t;
                f = c->baseline + c->friction;
            }
        } else {
            f = c->baseline + c->friction;
        }
        /* the pause: the needle stops and the skin creeps back */
        int holding = 0;
        if (!gave && c->hold_s > 0 && !held && depth > 0 && depth >= c->hold_at_frac * c->break_mm) {
            holding = 1;
            hold_left -= dt;
            double rise = f - c->baseline;
            relax = c->relax_frac * rise * (1.0 - exp(-(c->hold_s - hold_left) / c->relax_tau_s));
            f -= relax;
            if (hold_left <= 0) {
                held = 1;
            }
        }
        int force = clampi(f + gauss() * c->noise);
        int ev = detector_feed(&d, ms, force, 4);
        if (ev & DET_EV_CONTACT) {
            o.contact_seen = 1;
        }
        if (ev & DET_EV_GIVE) {
            o.fired = 1;
            if (!gave) {
                o.early = 1;
            } else {
                o.delay_ms = (t - give_t) * 1000.0;
            }
            return o;
        }
        if (!holding) {
            pos += c->mm_per_s * dt;
        }
        if (gave && t - give_t > 0.5) {
            break;   /* half a second after the give with no detection: a miss */
        }
    }
    return o;
}

static int failures = 0;

#define CHECK(cond, ...)                         \
    do {                                         \
        if (!(cond)) {                           \
            failures++;                          \
            printf("  FAIL: " __VA_ARGS__);      \
            printf("\n");                        \
        }                                        \
    } while (0)

static curve_t typical(void)
{
    curve_t c = {
        .baseline = 80, .peak = 520, .friction = 40, .noise = 6,
        .contact_mm = 4.0, .break_mm = 3.0, .mm_per_s = 2.0,
    };
    return c;
}

int main(void)
{
    detector_params_t p;
    detector_default_params(&p);
    printf("detector: smooth %d samples, contact +%.0f, rise >= %.0f, fall >= %.0f%% within %d ms\n",
           p.smooth_n, p.contact_delta, p.min_rise, p.drop_frac * 100.0f, p.window_ms);

    /* 1. A typical skin, as the fake rig plays it. */
    {
        curve_t c = typical();
        outcome_t o = run_curve(&c, &p, 10.0);
        printf("typical skin: %s, %.0f ms after the give\n", o.fired ? "detected" : "MISSED", o.delay_ms);
        CHECK(o.fired && !o.early, "typical skin");
        CHECK(o.contact_seen, "typical skin: contact not reported");
    }

    /* 2. Two thousand skins: strength, stretch, friction, speed and noise all varied. */
    {
        int runs = 2000, fired = 0, early = 0, missed = 0;
        double worst = 0.0, sum = 0.0;
        for (int i = 0; i < runs; i++) {
            curve_t c = typical();
            c.peak = 150 + 650 * uniform();
            c.friction = c.peak * (0.02 + 0.38 * uniform());
            c.break_mm = 1.5 + 3.0 * uniform();
            c.contact_mm = 2.0 + 4.0 * uniform();
            c.mm_per_s = 0.5 + 4.5 * uniform();     /* SPEED 10..100 at 5 mm/s */
            c.noise = 2 + 10 * uniform();
            c.baseline = 20 + 120 * uniform();
            outcome_t o = run_curve(&c, &p, 30.0);
            if (o.early) {
                early++;
            } else if (o.fired) {
                fired++;
                sum += o.delay_ms;
                if (o.delay_ms > worst) {
                    worst = o.delay_ms;
                }
            } else {
                missed++;
            }
        }
        printf("varied skins: %d runs, %d detected, %d early, %d missed; delay mean %.1f ms, worst %.0f ms (rig time)\n",
               runs, fired, early, missed, fired ? sum / fired : 0.0, worst);
        CHECK(early == 0, "varied skins: %d early detections", early);
        CHECK(missed == 0, "varied skins: %d missed", missed);
        CHECK(worst <= 12.0, "varied skins: worst delay %.0f ms", worst);
    }

    /* 3. Held still partway up the rise while the skin relaxes, then on to the give. */
    {
        double taus[] = {0.05, 0.3, 1.0};
        for (int i = 0; i < 3; i++) {
            curve_t c = typical();
            c.hold_at_frac = 0.6;
            c.hold_s = 1.5;
            c.relax_frac = 0.25;
            c.relax_tau_s = taus[i];
            outcome_t o = run_curve(&c, &p, 12.0);
            printf("held while relaxing (tau %.0f ms): %s\n", taus[i] * 1000.0,
                   o.early ? "FIRED EARLY" : o.fired ? "no false give; give detected" : "MISSED");
            CHECK(o.fired && !o.early, "held while relaxing, tau %.2f s", taus[i]);
        }
    }

    /* 4. Pressing with no give at all: nothing fires. */
    {
        curve_t c = typical();
        c.never_gives = 1;
        outcome_t o = run_curve(&c, &p, 5.0);
        printf("no give: %s\n", o.fired ? "FIRED" : "nothing fired");
        CHECK(!o.fired, "no give: fired");
    }

    /* 5. Resting load and noise only, ten seconds: no contact, no give. */
    {
        curve_t c = typical();
        c.noise = 12;
        c.contact_mm = 1e9;
        outcome_t o = run_curve(&c, &p, 10.0);
        printf("noise only: %s\n", o.fired || o.contact_seen ? "FIRED" : "nothing fired");
        CHECK(!o.fired && !o.contact_seen, "noise only");
    }

    /* 6. A small bump (a touch below min_rise) that falls away: not a give. */
    {
        detector_t d;
        detector_reset(&d, &p, 80.0f);
        int fired = 0;
        for (uint32_t ms = 0; ms < 400; ms++) {
            double f = 80.0 + (ms < 200 ? 60.0 * ms / 200.0 : (ms < 210 ? 0.0 : 0.0));
            if (ms >= 200) {
                f = 80.0;
            }
            fired |= detector_feed(&d, ms, clampi(f + gauss() * 4), 4) & DET_EV_GIVE;
        }
        printf("small bump: %s\n", fired ? "FIRED" : "nothing fired");
        CHECK(!fired, "small bump fired");
    }

    /* 7. The rig's clock wraps past 2^32 ms during the run. */
    {
        curve_t c = typical();
        c.start_ms = 0xFFFFFFFFu - 2500u;
        outcome_t o = run_curve(&c, &p, 10.0);
        printf("clock wrap: %s, %.0f ms after the give\n", o.fired && !o.early ? "detected" : "WRONG", o.delay_ms);
        CHECK(o.fired && !o.early, "clock wrap");
    }

    /* 8. The sensor unplugged mid-press reads zero: the detector sees a fall.
     *    The guard's own rule for that is the signal lost (rules.h), and it
     *    stops either way. */
    {
        detector_t d;
        detector_reset(&d, &p, 80.0f);
        int fired = 0;
        for (uint32_t ms = 0; ms < 1000 && !fired; ms++) {
            double f = ms < 500 ? 80.0 + 300.0 * ms / 500.0 : 0.0;
            fired = detector_feed(&d, ms, clampi(f), 4) & DET_EV_GIVE;
        }
        printf("sensor unplugged mid-press: %s (the guard stops on the signal lost)\n", fired ? "fall seen" : "nothing");
        CHECK(fired, "unplugged: no fall seen");
    }

    /* 9. Not armed (the guard's gate, close to contact): the same give is not reported. */
    {
        curve_t c = typical();
        detector_t d;
        detector_reset(&d, &p, (float)c.baseline);
        d.give_armed = 0;
        int fired = 0;
        for (uint32_t ms = 0; ms < 3000; ms++) {
            double f = ms < 1500 ? 80.0 + 400.0 * ms / 1500.0 : 120.0;
            fired |= detector_feed(&d, ms, clampi(f), 4) & DET_EV_GIVE;
        }
        printf("give not armed: %s\n", fired ? "FIRED" : "nothing fired");
        CHECK(!fired, "fired while not armed");
    }

    if (failures) {
        printf("%d check(s) FAILED\n", failures);
        return 1;
    }
    printf("all detector checks passed\n");
    return 0;
}
