/*
 * pmodel - the AI planner's model: what it looks at, and the small neural
 * network that turns that into a prediction.
 *
 * Plain C with no QNX calls, so the same code runs inside QNX (the planner)
 * and on the Mac (training, through ctypes, and the tests). Training and the
 * planner therefore compute the network's inputs with one piece of code.
 *
 * What it predicts: the force the needle will need at the target depth. The
 * skin grips the needle and is dragged down with it, so the force climbs for
 * as long as the needle moves (the rig, 11 Dec 2026); how steeply it goes on
 * climbing depends on the skin. The planner slows down when the force it
 * predicts at the target nears the guard's ceiling.
 *
 * What it looks at: the force curve against depth past contact. Every
 * planner step adds one point (depth mm, the running peak of the force rise
 * over the resting load: a dip from the servo's small jumps never lowers it).
 * From those points, and the distance still to go, it builds PM_INPUTS numbers:
 *
 *   0      depth so far, mm
 *   1      log(1 + force rise)
 *   2..6   the force 0.25, 0.5, 0.75, 1.0 and 1.25 mm of depth ago, each as a
 *          fraction of the force now (the curve's recent shape)
 *   7, 8   the force 0.25 and 0.5 mm past contact, as fractions of the force
 *          now (how the press began)
 *   9      the distance still to go to the target depth, mm
 *
 * The fractions do not depend on how strong the skin is, only on the shape of
 * its curve, so a weak skin and a strong one that climb alike look alike.
 *
 * The network: PM_INPUTS inputs, standardised with the training means and
 * spreads, one hidden layer of tanh units, one output: how many times
 * stronger the force will be at the target, as a logarithm,
 * log((F_target + 5) / (F_now + 5)), clipped to 0..max_out (the drag never
 * falls). pm_rise_ahead turns it back into counts. Training
 * (ai/train_planner.py) aims it at a cautious figure: the force at the target
 * comes out below the prediction in 9 runs out of 10.
 */
#ifndef PUNCTURE_PMODEL_H
#define PUNCTURE_PMODEL_H

#include <stddef.h>

#define PM_INPUTS     10
#define PM_VERSION    2      /* model files: 2 since 11 Dec 2026 (the force at the target depth) */
#define PM_HIDDEN_MAX 32
#define PM_HIST       4096   /* points kept per run (one per planner step) */

typedef struct {
    int   n_hidden;
    float mean[PM_INPUTS], spread[PM_INPUTS];
    float w1[PM_HIDDEN_MAX][PM_INPUTS], b1[PM_HIDDEN_MAX];
    float w2[PM_HIDDEN_MAX], b2;
    float max_out;               /* outputs (log of the force ratio) are clipped to 0..max_out */
    char  name[64];
} pm_model_t;

typedef struct {
    int   n;
    float press[PM_HIST];        /* mm past contact, never decreasing */
    float force[PM_HIST];        /* running peak of the force rise over the resting load, counts */
} pm_history_t;

void  pm_history_reset(pm_history_t *h);
/* Add one observation. While the needle is held still the press does not
 * change, so the newest point is updated instead of a new one added. */
void  pm_history_add(pm_history_t *h, float press_mm, float force_rise);
/* The force at a given press, read off the history by straight lines
 * between points (clamped at both ends). */
float pm_force_at(const pm_history_t *h, float press_mm);
/* The network's inputs for the newest point, with left_mm still to go to the
 * target. Returns 0, or -1 if empty. */
int   pm_features(const pm_history_t *h, float left_mm, float x[PM_INPUTS]);
/* The network's output: log((F_target + 5) / (F_now + 5)), clipped to 0..max_out. */
float pm_predict(const pm_model_t *m, const float x[PM_INPUTS]);
/* The force rise the output predicts at the target, from the rise now. */
float pm_rise_ahead(float rise_now, float out);
/* Read a model file written by ai/train_planner.py. Returns 0, or -1 with
 * the reason in err. */
int   pm_load(pm_model_t *m, const char *path, char *err, size_t errlen);

/* For training on the Mac (ctypes): adds n observations one by one and
 * writes the inputs after each, n x PM_INPUTS floats, exactly as the planner
 * would compute them step by step; left[i] is the distance to go at step i. */
int   pm_features_sequence(int n, const float *press, const float *force, const float *left, float *x_out);
int   pm_model_size(void);
int   pm_history_size(void);
int   pm_inputs(void);

#endif
