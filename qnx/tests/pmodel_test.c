/*
 * Tests for the planner model's code (qnx/planner/pmodel.c), run on the Mac:
 *     make -C qnx host-test
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "pmodel.h"

static int failures = 0;

#define CHECK(cond, ...)                                  \
    do {                                                  \
        if (!(cond)) {                                    \
            printf("FAIL line %d: ", __LINE__);           \
            printf(__VA_ARGS__);                          \
            printf("\n");                                 \
            failures++;                                   \
        }                                                 \
    } while (0)

static int near(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

/* The drag climb the rig showed on 11 Dec 2026: about 175 * depth^0.37 counts. */
static float skin(float press)
{
    return 175.0f * powf(press + 0.05f, 0.37f);
}

int main(void)
{
    static pm_history_t h;

    /* Reading the force off the history. */
    pm_history_reset(&h);
    pm_history_add(&h, 0.0f, 10.0f);
    pm_history_add(&h, 0.5f, 60.0f);
    pm_history_add(&h, 1.0f, 140.0f);
    CHECK(near(pm_force_at(&h, 0.25f), 35.0f, 1e-4f), "midpoint %f", pm_force_at(&h, 0.25f));
    CHECK(near(pm_force_at(&h, -1.0f), 10.0f, 1e-6f), "before the first point");
    CHECK(near(pm_force_at(&h, 2.0f), 140.0f, 1e-6f), "after the last point");
    pm_history_add(&h, 1.002f, 150.0f);   /* held still: the newest point is updated */
    CHECK(h.n == 3 && near(pm_force_at(&h, 1.0f), 150.0f, 1e-6f), "held still: n %d", h.n);

    /* The inputs, on a skin like the rig's, 1.5 mm past contact, 3.5 mm from the target. */
    pm_history_reset(&h);
    for (int i = 0; i <= 75; i++) {
        float p = 0.02f * (float)i;
        pm_history_add(&h, p, skin(p));
    }
    float x[PM_INPUTS];
    CHECK(pm_features(&h, 3.5f, x) == 0, "features");
    float f = skin(1.5f);
    CHECK(near(x[0], 1.5f, 1e-4f), "press %f", x[0]);
    CHECK(near(x[1], logf(1.0f + f), 1e-4f), "log force %f", x[1]);
    for (int k = 1; k <= 5; k++) {
        float want = skin(1.5f - 0.25f * (float)k) / f;
        CHECK(near(x[1 + k], want, 2e-3f), "recent shape %d: %f, want %f", k, x[1 + k], want);
    }
    CHECK(near(x[7], skin(0.25f) / f, 2e-3f), "start of press 0.25: %f", x[7]);
    CHECK(near(x[8], skin(0.5f) / f, 2e-3f), "start of press 0.5: %f", x[8]);
    CHECK(near(x[9], 3.5f, 1e-6f), "distance to go %f", x[9]);
    pm_features(&h, -1.0f, x);
    CHECK(x[9] == 0.0f, "past the target: distance to go %f", x[9]);
    pm_features(&h, 3.5f, x);

    /* The same skin twice as strong gives the same shape inputs. */
    float x2[PM_INPUTS];
    pm_history_reset(&h);
    for (int i = 0; i <= 75; i++) {
        float p = 0.02f * (float)i;
        pm_history_add(&h, p, 2.0f * skin(p));
    }
    pm_features(&h, 3.5f, x2);
    for (int i = 2; i < PM_INPUTS; i++) {
        CHECK(near(x[i], x2[i], 1e-4f), "shape input %d changed with strength: %f vs %f", i, x[i], x2[i]);
    }

    /* The step-by-step helper matches adding points one at a time. */
    float press[3] = { 0.0f, 0.3f, 0.6f }, force[3] = { 20.0f, 50.0f, 90.0f }, left[3] = { 5.0f, 4.7f, 4.4f };
    float seq[3 * PM_INPUTS];
    CHECK(pm_features_sequence(3, press, force, left, seq) == 0, "sequence");
    pm_history_reset(&h);
    for (int i = 0; i < 3; i++) {
        pm_history_add(&h, press[i], force[i]);
    }
    pm_features(&h, 4.4f, x);
    CHECK(memcmp(x, &seq[2 * PM_INPUTS], sizeof(x)) == 0, "sequence's last row differs");

    /* A full history keeps its first point. */
    pm_history_reset(&h);
    for (int i = 0; i < PM_HIST + 500; i++) {
        pm_history_add(&h, 0.01f * (float)i, (float)i);
    }
    CHECK(h.n <= PM_HIST && h.press[0] == 0.0f && near(h.press[h.n - 1], 0.01f * (PM_HIST + 499), 1e-3f),
          "full history: n %d, first %f, last %f", h.n, h.press[0], h.press[h.n - 1]);

    /* A small model, by hand. */
    char path[] = "/tmp/pmodel_test_XXXXXX";
    int fd = mkstemp(path);
    FILE *mf = fdopen(fd, "w");
    fprintf(mf, "# test model\npuncture-planner-model 2\nname test\ninputs 10\nhidden 2\nmax_out 4\n"
                "mean 1 0 0 0 0 0 0 0 0 0\nspread 2 1 1 1 1 1 1 1 1 1\n"
                "w1\n1 0 0 0 0 0 0 0 0 0\n0 1 0 0 0 0 0 0 0 0\nb1 0 0.5\nw2 2 -1\nb2 1.5\nend\n");
    fclose(mf);
    pm_model_t m;
    char err[160];
    CHECK(pm_load(&m, path, err, sizeof(err)) == 0, "load: %s", err);
    float in[PM_INPUTS] = { 3.0f, 0.2f, 0, 0, 0, 0, 0, 0, 0, 0 };
    float want = 1.5f + 2.0f * tanhf((3.0f - 1.0f) / 2.0f) - tanhf(0.2f + 0.5f);
    CHECK(near(pm_predict(&m, in), want, 1e-5f), "predict %f, want %f", pm_predict(&m, in), want);
    in[0] = -50.0f;
    in[1] = 50.0f;
    CHECK(pm_predict(&m, in) == 0.0f, "clipped at 0: %f", pm_predict(&m, in));

    /* The output back in counts: twice the force (plus the 5-count floor) for log 2. */
    CHECK(near(pm_rise_ahead(95.0f, logf(2.0f)), 195.0f, 1e-3f), "rise ahead %f", pm_rise_ahead(95.0f, logf(2.0f)));
    CHECK(near(pm_rise_ahead(-3.0f, 0.0f), 0.0f, 1e-5f), "rise ahead of a negative rise %f", pm_rise_ahead(-3.0f, 0.0f));

    /* A version 1 model (the distance to a give) is refused. */
    mf = fopen(path, "w");
    fprintf(mf, "puncture-planner-model 1\nname old\ninputs 9\nhidden 1\nmean 0 0 0 0 0 0 0 0 0\n"
                "spread 1 1 1 1 1 1 1 1 1\nw1\n0 0 0 0 0 0 0 0 0\nb1 0\nw2 0\nb2 0\nend\n");
    fclose(mf);
    CHECK(pm_load(&m, path, err, sizeof(err)) != 0, "a version 1 model loaded");

    mf = fopen(path, "w");
    fprintf(mf, "puncture-planner-model 2\nname broken\ninputs 10\nhidden 2\nmean 1 2 3\n");
    fclose(mf);
    CHECK(pm_load(&m, path, err, sizeof(err)) != 0, "a broken model loaded");
    CHECK(pm_load(&m, "/nonexistent/model", err, sizeof(err)) != 0, "a missing model loaded");
    unlink(path);

    if (failures) {
        printf("%d planner model check(s) failed\n", failures);
        return 1;
    }
    printf("all planner model checks passed\n");
    return 0;
}
