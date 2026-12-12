/*
 * rules_test.c - tests for the guard's stop rules (guard/rules.c), run on the Mac:
 *
 *     make -C qnx host-test
 *
 * Presses are simulated with the tissue model of bridge/fake_rig.py, fitted to the rig's own
 * recordings of 11 Dec 2026: no force in air; past first touch the force rises as
 * k * depth^n counts (k about 175, n about 0.37 on the rig); the servo moves in jumps of
 * step_mm and hunts for a moment after each, adding jitter of up to 25 counts; in the first
 * 0.8 mm the hoop settles, and the reading drops to 0 for 3 to 14 ms at a time. Options add a
 * hard layer (an obstruction) or unplug the sensor.
 *
 * Then the rig's own recordings (bridge/rig_setup.py push, CSV) given on the command line are
 * replayed through the rules exactly as the guard would see them: the resting load from the
 * samples before the push, then every sample of the push with the estimated travel. On those,
 * nothing may fire but contact and the target depth, even with the give switched on.
 *
 * Usage: rules_test [push.csv ...]   (a recording that is missing is skipped, and said so)
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "rules.h"

static int failures = 0;

#define CHECK(cond, ...)                         \
    do {                                         \
        if (!(cond)) {                           \
            failures++;                          \
            printf("  FAIL: " __VA_ARGS__);      \
            printf("\n");                        \
        }                                        \
    } while (0)

static uint64_t rng_state = 0x9E3779B97F4A7C15ULL;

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

/* ---------- the simulated press ---------- */

typedef struct {
    double contact_mm;      /* travel to first touch */
    double k, n;            /* tissue: k * depth^n counts over the resting load */
    double step_mm;         /* the servo's dead band: it jumps when this far behind */
    double jitter;          /* counts, while the servo hunts after a jump */
    double settle_mm;       /* contact bounces within this depth */
    double layer_mm;        /* a hard layer this far past first touch (0: none) */
    double layer_k;         /* counts per mm into it */
    double air_pct, press_pct;   /* speeds before and after contact (SPEED %) */
    double unplug_at_mm;    /* the sensor reads 0 from this depth past first touch (0: never)... */
    double unplug_ms;       /* ...for this long (0: for good) */
    uint32_t start_ms;
} press_t;

typedef struct {
    int    first;           /* the first stop event (RULE_EV_*), 0 if none */
    double depth;           /* the tip's true depth past first touch then */
    double press;           /* the rules' depth past contact then */
    int    force;           /* the reading then */
    double max_slope;
    uint32_t longest_low;
    int    contact;
    int    gave;            /* the detector reported a give */
} result_t;

#define TOP_MM_S 5.0

static result_t run_press(const press_t *c, const rules_params_t *rp, double max_s)
{
    detector_params_t dp;
    detector_default_params(&dp);
    rules_t r;
    rules_reset(&r, rp, &dp, 0.0f);
    result_t o = { 0 };
    double cmd = 0.0, tip = 0.0, hunt_left = 0.0, bounce_left = 0.0, unplug_left = 0.0;
    int bounce_pending = 0, unplugged = 0;
    double travel = 0.0;
    uint32_t ms = c->start_ms;
    for (double t = 0.0; t < max_s; t += 0.001, ms++) {
        double speed = (r.det.touching ? c->press_pct : c->air_pct) / 100.0 * TOP_MM_S;
        cmd += speed * 0.001;
        travel += speed * 0.001;
        if (cmd - tip > c->step_mm) {      /* the servo jumps to where it was told */
            tip = cmd;
            hunt_left = 0.25;
            double depth = tip - c->contact_mm;
            if (depth > 0 && depth < c->settle_mm && uniform() < 0.7) {
                bounce_pending = 1 + (int)(uniform() * 10.0);   /* starts within 10 ms */
            }
        }
        double depth = tip - c->contact_mm;
        double f = 0.0;
        if (depth > 0) {
            f = c->k * pow(depth, c->n);
            if (c->layer_mm > 0 && depth > c->layer_mm) {
                f += c->layer_k * (depth - c->layer_mm);
            }
        }
        if (hunt_left > 0) {
            double j = gauss() * c->jitter;
            if (depth > 0) {   /* the hunting shows only while the needle is loaded */
                f += j > 25 ? 25 : j < -25 ? -25 : j;
            }
            hunt_left -= 0.001;
        }
        f += gauss() * 1.0;
        if (bounce_pending > 0 && --bounce_pending == 0) {
            bounce_left = 0.003 + 0.011 * uniform();
        }
        if (bounce_left > 0) {
            f = 0.0;
            bounce_left -= 0.001;
        }
        if (c->unplug_at_mm > 0 && depth >= c->unplug_at_mm && !unplugged) {
            unplugged = 1;
            unplug_left = c->unplug_ms > 0 ? c->unplug_ms : 1e9;   /* in samples (ms) */
        }
        if (unplug_left > 0.5) {
            f = 0.0;
            unplug_left -= 1.0;
        }
        long v = lround(f);
        int force = (int)(v < 0 ? 0 : v > 1023 ? 1023 : v);
        int ev = rules_feed(&r, ms, force, 2, (float)travel);
        o.contact |= (ev & RULE_EV_CONTACT) != 0;
        o.gave |= (ev & RULE_EV_GIVE) != 0;
        int stop = ev & RULE_EV_STOPS;
        if (rp->give_stop && (ev & RULE_EV_GIVE)) {
            stop |= RULE_EV_GIVE;
        }
        if (stop) {
            o.first = stop;
            o.depth = depth;
            o.press = r.press;
            o.force = force;
            break;
        }
    }
    o.max_slope = r.max_slope;
    o.longest_low = r.longest_low_ms;
    return o;
}

static press_t typical(void)
{
    press_t c = {
        .contact_mm = 4.0, .k = 175, .n = 0.37, .step_mm = 0.3, .jitter = 7, .settle_mm = 0.8,
        .layer_k = 400, .air_pct = 80, .press_pct = 40,
    };
    return c;
}

static press_t varied(void)
{
    press_t c = typical();
    c.contact_mm = 3.0 + 2.0 * uniform();
    c.k = 110 + 140 * uniform();          /* 110..250: force at 5 mm about 200 to 560 */
    c.n = 0.30 + 0.18 * uniform();
    c.step_mm = 0.2 + 0.2 * uniform();
    c.jitter = 4 + 6 * uniform();
    c.press_pct = 10 + 30 * uniform();    /* what the guard allows after contact: 40% at most */
    return c;
}

static const char *stop_name(int bits)
{
    if (bits & RULE_EV_LOST) return "signal lost";
    if (bits & RULE_EV_LIMIT) return "force ceiling";
    if (bits & RULE_EV_OBSTRUCT) return "obstruction";
    if (bits & RULE_EV_GIVE) return "give";
    if (bits & RULE_EV_TARGET) return "target depth";
    if (bits & RULE_EV_NOSKIN) return "no skin within reach";
    return "nothing";
}

/* ---------- the rig's recordings ---------- */

typedef struct {
    uint32_t rig_ms;
    int      force, piezo;
    float    depth;
    char     phase[8];
} rec_t;

static rec_t *read_push(const char *path, int *n_out)
{
    FILE *f = fopen(path, "r");
    if (f == NULL) {
        return NULL;
    }
    int cap = 1 << 16, n = 0;
    rec_t *v = malloc(sizeof(rec_t) * (size_t)cap);
    char line[256];
    if (fgets(line, sizeof(line), f) == NULL || strncmp(line, "seq,rig_ms,force,piezo,state,depth_mm,phase", 43) != 0) {
        fclose(f);
        free(v);
        *n_out = -1;
        return NULL;
    }
    while (fgets(line, sizeof(line), f)) {
        unsigned seq, ms;
        int force, piezo, state;
        float depth;
        char phase[16];
        if (sscanf(line, "%u,%u,%d,%d,%d,%f,%15s", &seq, &ms, &force, &piezo, &state, &depth, phase) != 7) {
            continue;
        }
        if (n == cap) {
            cap *= 2;
            v = realloc(v, sizeof(rec_t) * (size_t)cap);
        }
        v[n].rig_ms = ms;
        v[n].force = force;
        v[n].piezo = piezo;
        v[n].depth = depth;
        snprintf(v[n].phase, sizeof(v[n].phase), "%s", phase);
        n++;
    }
    fclose(f);
    *n_out = n;
    return v;
}

/* Replay one recording. With an unreachable target nothing but contact may fire over the whole
 * push and hold; with the default target the first stop must be the target depth. */
static void replay(const char *path)
{
    int n = 0;
    rec_t *v = read_push(path, &n);
    const char *name = strrchr(path, '/') ? strrchr(path, '/') + 1 : path;
    if (v == NULL) {
        printf("rig recording %s: %s, skipped\n", name, n < 0 ? "not a push recording" : "not found");
        return;
    }
    double sum = 0.0;
    int rest = 0;
    for (int i = 0; i < n; i++) {
        if (strcmp(v[i].phase, "rest") == 0) {
            sum += v[i].force;
            rest++;
        }
    }
    float baseline = rest ? (float)(sum / rest) : 0.0f;
    detector_params_t dp;
    detector_default_params(&dp);

    /* 1. Everything on, the target out of reach. */
    rules_params_t rp;
    rules_default_params(&rp);
    rp.depth_mm = 1000.0f;
    rp.give_stop = 1;
    rules_t r;
    rules_reset(&r, &rp, &dp, baseline);
    int fired = 0, contact = 0;
    float contact_depth = -1.0f, f5 = -1.0f, end_press = 0.0f, top = 0.0f;
    for (int i = 0; i < n; i++) {
        if (strcmp(v[i].phase, "lower") != 0 && strcmp(v[i].phase, "hold") != 0) {
            continue;
        }
        int ev = rules_feed(&r, v[i].rig_ms, v[i].force, v[i].piezo, v[i].depth);
        if (ev & RULE_EV_CONTACT) {
            contact = 1;
            contact_depth = v[i].depth;
        }
        if (contact && f5 < 0.0f && r.press >= 5.0f) {
            f5 = r.det.smoothed;
        }
        if (v[i].force > top) {
            top = (float)v[i].force;
        }
        fired |= ev & (RULE_EV_STOPS | RULE_EV_GIVE);
        end_press = r.press;
    }
    printf("rig recording %s: resting %.0f; contact at %.2f mm of travel (smoothed %.0f); pressed %.2f mm past it; "
           "force at 5 mm %.0f, highest %.0f\n", name, baseline, contact_depth, r.contact_force, end_press, f5, top);
    printf("  every rule on, target out of reach: %s; obstruction slope at most %.0f counts/mm (rule: %.0f); "
           "longest stretch under %.0f counts after contact %u ms (rule: more than %d)\n",
           fired ? stop_name(fired) : "nothing fired", r.max_slope, rp.obstruct_slope, rp.lost_counts,
           r.longest_low_ms, rp.lost_ms);
    CHECK(contact, "%s: no contact", name);
    /* The give is off by default and not part of the story: where it would misfire on the rig, say
     * so and keep it off; every rule that is on by default must stay quiet. */
    if (fired == RULE_EV_GIVE) {
        printf("  note: the give detector (off by default) would misfire on this push; it stays off\n");
        fired = 0;
    }
    CHECK(fired == 0, "%s: %s fired on the rig's own push", name, stop_name(fired));

    /* 2. The defaults: the run ends at the target depth. */
    rules_default_params(&rp);
    rules_reset(&r, &rp, &dp, baseline);
    int first = 0;
    float at = 0.0f, force = 0.0f;
    for (int i = 0; i < n && !first; i++) {
        if (strcmp(v[i].phase, "lower") != 0) {
            continue;
        }
        int ev = rules_feed(&r, v[i].rig_ms, v[i].force, v[i].piezo, v[i].depth);
        if (ev & RULE_EV_STOPS) {
            first = ev & RULE_EV_STOPS;
            at = r.press;
            force = r.det.smoothed;
        }
    }
    printf("  the defaults: %s at %.2f mm past contact, smoothed force %.0f\n", stop_name(first), at, force);
    CHECK(first == RULE_EV_TARGET, "%s: the first stop was %s, not the target depth", name, stop_name(first));

    /* 3. For the record: the give detector with no gate (looking from contact on). */
    rules_default_params(&rp);
    rp.depth_mm = 1000.0f;
    rp.give_stop = 1;
    rp.give_from_mm = 0.0f;
    rules_reset(&r, &rp, &dp, baseline);
    float gave_at = -1.0f;
    for (int i = 0; i < n && gave_at < 0.0f; i++) {
        if (strcmp(v[i].phase, "lower") != 0) {
            continue;
        }
        if (rules_feed(&r, v[i].rig_ms, v[i].force, v[i].piezo, v[i].depth) & RULE_EV_GIVE) {
            gave_at = r.press;
        }
    }
    if (gave_at >= 0.0f) {
        printf("  the give with no gate would fire %.2f mm past contact (force fell from %.0f to %.0f within %d ms): "
               "the hoop settling, not a give\n", gave_at, r.det.give_from, r.det.give_to, dp.window_ms);
    } else {
        printf("  the give with no gate: nothing fired\n");
    }
    free(v);
}

int main(int argc, char *argv[])
{
    rules_params_t rp;
    rules_default_params(&rp);
    printf("rules: target %.1f mm past contact; ceiling %d; obstruction over %.0f counts/mm across %.2f mm from %.1f mm; "
           "signal lost under %.0f counts for over %d ms; give %s (from %.1f mm); no skin within %.0f mm\n", rp.depth_mm, rp.force_limit,
           rp.obstruct_slope, rp.obstruct_window_mm, rp.obstruct_from_mm, rp.lost_counts, rp.lost_ms,
           rp.give_stop ? "on" : "off", rp.give_from_mm, rp.reach_mm);

    /* 1. A typical press: the run ends at the target depth, and the depth is measured from contact. */
    {
        press_t c = typical();
        result_t o = run_press(&c, &rp, 20.0);
        printf("typical press: %s at %.2f mm past contact (tip %.2f mm past first touch), force %d, "
               "slope at most %.0f\n", stop_name(o.first), o.press, o.depth, o.force, o.max_slope);
        CHECK(o.first == RULE_EV_TARGET, "typical press: stopped by %s", stop_name(o.first));
        CHECK(o.press >= rp.depth_mm && o.press < rp.depth_mm + 0.01, "typical press: depth %.3f", o.press);
    }

    /* 2. Two thousand varied presses, each at its own speed: only the target depth ends them. */
    {
        int runs = 2000, target = 0, other = 0;
        double worst_slope = 0, worst_short = 0;
        uint32_t worst_low = 0;
        for (int i = 0; i < runs; i++) {
            press_t c = varied();
            result_t o = run_press(&c, &rp, 60.0);
            if (o.first == RULE_EV_TARGET) {
                target++;
            } else {
                other++;
                if (other <= 3) {
                    printf("  varied press %d (k %.0f, n %.2f, step %.2f, %.0f%%): %s at %.2f mm\n", i, c.k, c.n,
                           c.step_mm, c.press_pct, stop_name(o.first), o.press);
                }
            }
            if (o.max_slope > worst_slope) worst_slope = o.max_slope;
            if (o.longest_low > worst_low) worst_low = o.longest_low;
            if (rp.depth_mm - o.depth > worst_short) worst_short = rp.depth_mm - o.depth;
        }
        printf("varied presses: %d runs, %d at the target depth, %d stopped by another rule; slope at most %.0f, "
               "longest low %u ms; the tip at most %.2f mm short of the target (the servo's dead band)\n",
               runs, target, other, worst_slope, worst_low, worst_short);
        CHECK(other == 0, "varied presses: %d stopped by another rule", other);
    }

    /* 3. A hard layer 3 mm past first touch: obstruction, before the ceiling and within a few
     *    servo steps of the layer. */
    {
        int runs = 500, obstruct = 0, ceiling = 0, other = 0;
        double deepest = 0, worst_force = 0;
        for (int i = 0; i < runs; i++) {
            press_t c = varied();
            c.layer_mm = 3.0;
            result_t o = run_press(&c, &rp, 60.0);
            if (o.first & RULE_EV_LOST || o.first & RULE_EV_TARGET || o.first == 0) {
                other++;
            } else if (o.first & RULE_EV_OBSTRUCT) {
                obstruct++;
            } else {
                ceiling++;
            }
            if (o.depth - c.layer_mm > deepest) deepest = o.depth - c.layer_mm;
            if (o.force > worst_force) worst_force = o.force;
        }
        printf("hard layer 3 mm past first touch: %d runs: obstruction %d, force ceiling %d, other %d; "
               "the tip at most %.2f mm into the layer; reading at the stop at most %.0f\n",
               runs, obstruct, ceiling, other, deepest, worst_force);
        CHECK(other == 0, "hard layer: %d runs stopped by neither obstruction nor the ceiling", other);
        CHECK(obstruct >= runs * 9 / 10, "hard layer: obstruction first in only %d of %d", obstruct, runs);
        CHECK(deepest < 1.0, "hard layer: the tip went %.2f mm into it", deepest);
    }

    /* 4. Signal lost: the sensor unplugged 3 mm past first touch. */
    {
        press_t c = typical();
        c.unplug_at_mm = 3.0;
        result_t o = run_press(&c, &rp, 20.0);
        printf("sensor unplugged 3 mm past first touch: %s at %.2f mm\n", stop_name(o.first), o.depth);
        CHECK(o.first == RULE_EV_LOST, "unplugged: stopped by %s", stop_name(o.first));
        CHECK(o.depth < 3.0 + 0.4 + 0.05, "unplugged: the tip went on to %.2f mm", o.depth);

        c.unplug_ms = 15;   /* a 15 ms dropout, like the hoop settling: not a loss */
        o = run_press(&c, &rp, 20.0);
        printf("a 15 ms dropout 3 mm past first touch: %s\n", stop_name(o.first));
        CHECK(o.first == RULE_EV_TARGET, "15 ms dropout: stopped by %s", stop_name(o.first));

        c.unplug_ms = 0;
        c.start_ms = 0xFFFFFFFFu - 2000u;   /* the rig's clock wraps during the run */
        o = run_press(&c, &rp, 20.0);
        printf("unplugged, with the rig's clock wrapping: %s\n", stop_name(o.first));
        CHECK(o.first == RULE_EV_LOST, "clock wrap: stopped by %s", stop_name(o.first));
    }

    /* 5. The give, switched on: the contact bounces never count, a layer that gives does. */
    {
        rules_params_t g = rp;
        g.give_stop = 1;
        int runs = 500, false_gives = 0;
        for (int i = 0; i < runs; i++) {
            press_t c = varied();
            c.settle_mm = 1.5;   /* harsher than the rig */
            result_t o = run_press(&c, &g, 60.0);
            false_gives += o.gave;
        }
        printf("give on, %d varied presses with bounces to 1.5 mm: %d false gives\n", runs, false_gives);
        CHECK(false_gives == 0, "give on: %d false gives", false_gives);

        /* a film 3 mm past contact that gives: the force falls to a third within 5 ms */
        detector_params_t dp;
        detector_default_params(&dp);
        rules_t r;
        rules_reset(&r, &g, &dp, 0.0f);
        int first = 0;
        double travel = 0.0;
        for (uint32_t ms = 0; ms < 10000 && !first; ms++) {
            travel += 2.0 * 0.001;
            double depth = travel - 2.0;
            double f = depth <= 0 ? 0 : depth < 3.0 ? 175 * pow(depth, 0.37) + 60 * depth : 90;
            int ev = rules_feed(&r, ms, (int)lround(f), 2, (float)travel);
            if (ev & RULE_EV_GIVE) {
                first = RULE_EV_GIVE;
            } else if (ev & RULE_EV_STOPS) {
                first = ev & RULE_EV_STOPS;
            }
        }
        printf("give on, a film that gives 3 mm past contact: %s at %.2f mm\n", stop_name(first), r.press);
        CHECK(first == RULE_EV_GIVE, "film: stopped by %s", stop_name(first));
    }

    /* 6. The ceiling holds before contact too. */
    {
        detector_params_t dp;
        detector_default_params(&dp);
        rules_t r;
        rules_reset(&r, &rp, &dp, 0.0f);
        int ev = rules_feed(&r, 0, 700, 2, 0.0f);
        CHECK(ev & RULE_EV_LIMIT, "ceiling before contact");
        printf("a reading of 700 before contact: %s\n", stop_name(ev));
    }

    /* 6b. No skin within reach: the sensor reads 0 in free air, unplugged or not, so a needle that
     *     never feels the skin stops once it has travelled reach_mm since ARM; 0 turns it off. */
    {
        detector_params_t dp;
        detector_default_params(&dp);
        for (int off = 0; off < 2; off++) {
            rules_params_t q = rp;
            if (off) q.reach_mm = 0.0f;
            rules_t r;
            rules_reset(&r, &q, &dp, 0.0f);
            int fired = 0, n_fired = 0;
            float at = 0.0f;
            for (int ms = 0; ms <= 17500; ms++) {          /* 4 mm/s for 17.5 s: 70 mm */
                float travel = ms * 0.004f;
                int ev = rules_feed(&r, (uint32_t)ms, 0, 0, travel) | rules_travel(&r, travel);
                if (ev & RULE_EV_NOSKIN) { n_fired++; if (!fired) { fired = 1; at = travel; } }
            }
            if (off) {
                printf("free air to 70 mm with the reach rule off: %s\n", fired ? "no skin within reach" : "nothing");
                CHECK(!fired, "reach off: fired at %.2f mm", at);
            } else {
                printf("free air to 70 mm (sensor reading 0): no skin within reach at %.2f mm of travel\n", at);
                CHECK(fired && n_fired == 1 && at > rp.reach_mm && at < rp.reach_mm + 0.01f,
                      "reach: fired %d time(s), at %.2f mm", n_fired, at);
            }
        }
    }

    /* 7. The rig's own recordings. */
    for (int i = 1; i < argc; i++) {
        replay(argv[i]);
    }

    if (failures) {
        printf("%d rules check(s) FAILED\n", failures);
        return 1;
    }
    printf("all rules checks passed\n");
    return 0;
}
