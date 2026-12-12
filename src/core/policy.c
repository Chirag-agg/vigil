/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * Driving policy on top of the perception network (see vigil/nn.h).
 * Kept separate from nn.c so the dataset generator can use it without weights.
 */
#include "vigil/nn.h"

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

float vigil_policy_speed(const float p[VIGIL_CLS_COUNT], float d)
{
    const float hold_m = 0.50f;
    float approach = clampf((d - hold_m) / 1.2f, 0.0f, 0.60f);
    float cruise   = (d > 1.6f) ? 0.90f : clampf((d - hold_m) / 1.2f, 0.0f, 0.90f);
    float yield    = 0.0f;
    return p[VIGIL_CLS_CLEAR] * cruise +
           p[VIGIL_CLS_OBSTACLE] * approach +
           p[VIGIL_CLS_CLOSING] * yield;
}
