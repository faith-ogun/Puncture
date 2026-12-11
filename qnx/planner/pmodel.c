/*
 * pmodel - the AI planner's inputs and network. See pmodel.h.
 */
#include "pmodel.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define PM_MIN_STEP   0.005f   /* mm: closer points update the newest one */
#define PM_FORCE_MIN  5.0f     /* counts: the force a fraction is taken of, at least */

void pm_history_reset(pm_history_t *h)
{
    h->n = 0;
}

void pm_history_add(pm_history_t *h, float press_mm, float force_rise)
{
    if (h->n > 0 && press_mm < h->press[h->n - 1] + PM_MIN_STEP) {
        h->force[h->n - 1] = force_rise;   /* held still (or barely moved): newest reading wins */
        return;
    }
    if (h->n == PM_HIST) {
        /* Full: drop the oldest half but keep the first point, which the
         * start-of-press inputs need. Runs this long are stopped anyway. */
        int keep = PM_HIST / 2;
        memmove(&h->press[1], &h->press[PM_HIST - keep + 1], sizeof(float) * (size_t)(keep - 1));
        memmove(&h->force[1], &h->force[PM_HIST - keep + 1], sizeof(float) * (size_t)(keep - 1));
        h->n = keep;
    }
    h->press[h->n] = press_mm;
    h->force[h->n] = force_rise;
    h->n++;
}

float pm_force_at(const pm_history_t *h, float q)
{
    if (h->n == 0) {
        return 0.0f;
    }
    if (q <= h->press[0]) {
        return h->force[0];
    }
    if (q >= h->press[h->n - 1]) {
        return h->force[h->n - 1];
    }
    int lo = 0, hi = h->n - 1;   /* press[lo] < q < press[hi] */
    while (hi - lo > 1) {
        int mid = (lo + hi) / 2;
        if (h->press[mid] <= q) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    float span = h->press[hi] - h->press[lo];
    float a = span > 0.0f ? (q - h->press[lo]) / span : 0.0f;
    return h->force[lo] + a * (h->force[hi] - h->force[lo]);
}

int pm_features(const pm_history_t *h, float left_mm, float x[PM_INPUTS])
{
    if (h->n == 0) {
        return -1;
    }
    float p = h->press[h->n - 1];
    float f = h->force[h->n - 1];
    float fn = f > PM_FORCE_MIN ? f : PM_FORCE_MIN;
    x[0] = p;
    x[1] = logf(1.0f + (f > 0.0f ? f : 0.0f));
    for (int k = 1; k <= 5; k++) {
        x[1 + k] = pm_force_at(h, p - 0.25f * (float)k) / fn;
    }
    x[7] = pm_force_at(h, 0.25f) / fn;
    x[8] = pm_force_at(h, 0.5f) / fn;
    x[9] = left_mm > 0.0f ? left_mm : 0.0f;
    return 0;
}

float pm_rise_ahead(float rise_now, float out)
{
    float f = rise_now > 0.0f ? rise_now : 0.0f;
    return (f + PM_FORCE_MIN) * expf(out) - PM_FORCE_MIN;
}

float pm_predict(const pm_model_t *m, const float x[PM_INPUTS])
{
    float z[PM_INPUTS];
    for (int i = 0; i < PM_INPUTS; i++) {
        z[i] = (x[i] - m->mean[i]) / m->spread[i];
    }
    float out = m->b2;
    for (int j = 0; j < m->n_hidden; j++) {
        float a = m->b1[j];
        for (int i = 0; i < PM_INPUTS; i++) {
            a += m->w1[j][i] * z[i];
        }
        out += m->w2[j] * tanhf(a);
    }
    if (out < 0.0f) {
        out = 0.0f;
    }
    if (out > m->max_out) {
        out = m->max_out;
    }
    return out;
}

static int read_floats(FILE *f, float *v, int n)
{
    for (int i = 0; i < n; i++) {
        if (fscanf(f, "%f", &v[i]) != 1) {
            return -1;
        }
    }
    return 0;
}

int pm_load(pm_model_t *m, const char *path, char *err, size_t errlen)
{
    memset(m, 0, sizeof(*m));
    m->max_out = 3.0f;
    FILE *f = fopen(path, "r");
    if (f == NULL) {
        snprintf(err, errlen, "cannot open %s", path);
        return -1;
    }
    char word[64];
    int version = 0, inputs = 0, have = 0;
    enum { HAVE_MEAN = 1, HAVE_SPREAD = 2, HAVE_W1 = 4, HAVE_B1 = 8, HAVE_W2 = 16, HAVE_B2 = 32, HAVE_ALL = 63 };
    const char *bad = NULL;
    while (bad == NULL && fscanf(f, "%63s", word) == 1) {
        if (word[0] == '#') {
            int c;
            while ((c = fgetc(f)) != EOF && c != '\n') {
            }
        } else if (strcmp(word, "puncture-planner-model") == 0) {
            if (fscanf(f, "%d", &version) != 1 || version != PM_VERSION) {
                bad = "not a version 2 model (version 1 predicted the distance to a give; retrain)";
            }
        } else if (strcmp(word, "name") == 0) {
            if (fscanf(f, "%63s", m->name) != 1) {
                bad = "name";
            }
        } else if (strcmp(word, "inputs") == 0) {
            if (fscanf(f, "%d", &inputs) != 1 || inputs != PM_INPUTS) {
                bad = "the model expects a different number of inputs";
            }
        } else if (strcmp(word, "hidden") == 0) {
            if (fscanf(f, "%d", &m->n_hidden) != 1 || m->n_hidden < 1 || m->n_hidden > PM_HIDDEN_MAX) {
                bad = "hidden layer size";
            }
        } else if (strcmp(word, "max_out") == 0) {
            if (fscanf(f, "%f", &m->max_out) != 1 || m->max_out <= 0.0f) {
                bad = "max_out";
            }
        } else if (strcmp(word, "mean") == 0) {
            bad = read_floats(f, m->mean, PM_INPUTS) ? "mean" : NULL;
            have |= HAVE_MEAN;
        } else if (strcmp(word, "spread") == 0) {
            bad = read_floats(f, m->spread, PM_INPUTS) ? "spread" : NULL;
            have |= HAVE_SPREAD;
        } else if (strcmp(word, "w1") == 0) {
            for (int j = 0; j < m->n_hidden && bad == NULL; j++) {
                bad = read_floats(f, m->w1[j], PM_INPUTS) ? "w1" : NULL;
            }
            have |= HAVE_W1;
        } else if (strcmp(word, "b1") == 0) {
            bad = read_floats(f, m->b1, m->n_hidden) ? "b1" : NULL;
            have |= HAVE_B1;
        } else if (strcmp(word, "w2") == 0) {
            bad = read_floats(f, m->w2, m->n_hidden) ? "w2" : NULL;
            have |= HAVE_W2;
        } else if (strcmp(word, "b2") == 0) {
            bad = read_floats(f, &m->b2, 1) ? "b2" : NULL;
            have |= HAVE_B2;
        } else if (strcmp(word, "end") == 0) {
            break;
        } else {
            bad = "unknown word";
        }
    }
    fclose(f);
    if (bad == NULL && (version != PM_VERSION || inputs != PM_INPUTS || m->n_hidden == 0 || have != HAVE_ALL)) {
        bad = "incomplete model";
    }
    for (int i = 0; bad == NULL && i < PM_INPUTS; i++) {
        if (!(m->spread[i] > 0.0f)) {
            bad = "a spread is not positive";
        }
    }
    if (bad) {
        snprintf(err, errlen, "%s: %s", path, bad);
        return -1;
    }
    return 0;
}

int pm_features_sequence(int n, const float *press, const float *force, const float *left, float *x_out)
{
    static pm_history_t h;
    pm_history_reset(&h);
    for (int i = 0; i < n; i++) {
        pm_history_add(&h, press[i], force[i]);
        if (pm_features(&h, left[i], &x_out[i * PM_INPUTS]) != 0) {
            return -1;
        }
    }
    return 0;
}

int pm_model_size(void)
{
    return (int)sizeof(pm_model_t);
}

int pm_history_size(void)
{
    return (int)sizeof(pm_history_t);
}

int pm_inputs(void)
{
    return PM_INPUTS;
}
