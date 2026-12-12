/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 */
#include <math.h>
#include "vigil/nn.h"
#include "model_weights.h"

#define H1 VIGIL_MODEL_H1
#define H2 VIGIL_MODEL_H2

_Static_assert(VIGIL_MODEL_INPUTS == VIGIL_NN_INPUTS, "model/input mismatch");
_Static_assert(VIGIL_MODEL_OUTPUTS == VIGIL_CLS_COUNT, "model/output mismatch");

void vigil_nn_features(const float w[VIGIL_NN_WINDOW], float speed_frac,
                       float in[VIGIL_NN_INPUTS])
{
    for (int i = 0; i < VIGIL_NN_WINDOW; i++) {
        in[i] = (w[i] - vigil_model_in_mean[i]) / vigil_model_in_std[i];
    }
    in[VIGIL_NN_WINDOW] = (speed_frac - vigil_model_in_mean[VIGIL_NN_WINDOW]) /
                          vigil_model_in_std[VIGIL_NN_WINDOW];
}

static inline float relu(float x) { return x > 0.0f ? x : 0.0f; }

int vigil_nn_forward(const float in[VIGIL_NN_INPUTS], float probs[VIGIL_CLS_COUNT])
{
    float h1[H1], h2[H2], z[VIGIL_CLS_COUNT];

    for (int j = 0; j < H1; j++) {
        float a = vigil_model_b1[j];
        for (int i = 0; i < VIGIL_NN_INPUTS; i++) a += vigil_model_w1[j][i] * in[i];
        h1[j] = relu(a);
    }
    for (int j = 0; j < H2; j++) {
        float a = vigil_model_b2[j];
        for (int i = 0; i < H1; i++) a += vigil_model_w2[j][i] * h1[i];
        h2[j] = relu(a);
    }
    float zmax = -INFINITY;
    for (int k = 0; k < VIGIL_CLS_COUNT; k++) {
        float a = vigil_model_b3[k];
        for (int i = 0; i < H2; i++) a += vigil_model_w3[k][i] * h2[i];
        z[k] = a;
        if (a > zmax) zmax = a;
    }
    float sum = 0.0f;
    for (int k = 0; k < VIGIL_CLS_COUNT; k++) { probs[k] = expf(z[k] - zmax); sum += probs[k]; }
    int best = 0;
    for (int k = 0; k < VIGIL_CLS_COUNT; k++) {
        probs[k] /= sum;
        if (probs[k] > probs[best]) best = k;
    }
    return best;
}
