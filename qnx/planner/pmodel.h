/*
 * pmodel - the AI planner's model: what it looks at, and the small neural
 * network that turns that into a prediction.
 *
 * Plain C with no QNX calls, so the same code runs inside QNX (the planner)
 * and on the Mac (training, through ctypes, and the tests). Training and the
 * planner therefore compute the network's inputs with one piece of code.
 *
 * What it looks at: the force curve against how far the needle has pressed
 * since contact. Every planner step adds one point (press mm, force rise over
 * the resting load). From those points it builds PM_INPUTS numbers:
 *
 *   0      press so far, mm
 *   1      log(1 + force rise)
 *   2..6   the force 0.25, 0.5, 0.75, 1.0 and 1.25 mm of press ago, each as
 *          a fraction of the force now (the curve's recent shape)
 *   7, 8   the force 0.25 and 0.5 mm into the press, as fractions of the
 *          force now (how the press began)
 *
 * The fractions do not depend on how strong the skin is, only on the shape
 * of its curve, so a weak skin and a strong one that are equally far through
 * their stretch look alike.
 *
 * The network: PM_INPUTS inputs, standardised with the training means and
 * spreads, one hidden layer of tanh units, one output: how much press is
 * still to go before the skin gives, in mm, as a cautious figure: training
 * (ai/train_planner.py) aims it at the distance the give lies beyond in 9
 * runs out of 10, so the planner slows down whenever the give could be near.
 */
#ifndef PUNCTURE_PMODEL_H
#define PUNCTURE_PMODEL_H

#include <stddef.h>

#define PM_INPUTS     9
#define PM_HIDDEN_MAX 32
#define PM_HIST       4096   /* points kept per run (one per planner step) */

typedef struct {
    int   n_hidden;
    float mean[PM_INPUTS], spread[PM_INPUTS];
    float w1[PM_HIDDEN_MAX][PM_INPUTS], b1[PM_HIDDEN_MAX];
    float w2[PM_HIDDEN_MAX], b2;
    float max_out;               /* predictions are clipped to 0..max_out mm */
    char  name[64];
} pm_model_t;

typedef struct {
    int   n;
    float press[PM_HIST];        /* mm since contact, never decreasing */
    float force[PM_HIST];        /* force rise over the resting load, counts */
} pm_history_t;

void  pm_history_reset(pm_history_t *h);
/* Add one observation. While the needle is held still the press does not
 * change, so the newest point is updated instead of a new one added. */
void  pm_history_add(pm_history_t *h, float press_mm, float force_rise);
/* The force at a given press, read off the history by straight lines
 * between points (clamped at both ends). */
float pm_force_at(const pm_history_t *h, float press_mm);
/* The network's inputs for the newest point. Returns 0, or -1 if empty. */
int   pm_features(const pm_history_t *h, float x[PM_INPUTS]);
/* The prediction, in mm of press still to go before the give. */
float pm_predict(const pm_model_t *m, const float x[PM_INPUTS]);
/* Read a model file written by ai/train_planner.py. Returns 0, or -1 with
 * the reason in err. */
int   pm_load(pm_model_t *m, const char *path, char *err, size_t errlen);

/* For training on the Mac (ctypes): adds n observations one by one and
 * writes the inputs after each, n x PM_INPUTS floats, exactly as the planner
 * would compute them step by step. */
int   pm_features_sequence(int n, const float *press, const float *force, float *x_out);
int   pm_model_size(void);
int   pm_history_size(void);
int   pm_inputs(void);

#endif
