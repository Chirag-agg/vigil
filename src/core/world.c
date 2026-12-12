/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 */
#include <math.h>
#include "vigil/proto.h"
#include "vigil/world.h"

double world_rand(vigil_world_t *w)
{
    /* xorshift64* */
    uint64_t x = w->rng;
    x ^= x >> 12; x ^= x << 25; x ^= x >> 27;
    w->rng = x;
    return (double)((x * 2685821657736338717ull) >> 11) * (1.0 / 9007199254740992.0);
}

double world_randn(vigil_world_t *w)
{
    double u1 = world_rand(w), u2 = world_rand(w);
    if (u1 < 1e-12) u1 = 1e-12;
    return sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}

static double uni(vigil_world_t *w, double lo, double hi)
{
    return lo + (hi - lo) * world_rand(w);
}

static void new_obstacle(vigil_world_t *w)
{
    w->d = uni(w, 2.4, 4.6);
    if (world_rand(w) < 0.40) {
        w->v_cruise = 0.0;                    /* a box in the corridor */
        w->phase_t = 1e9;                     /* until the robot stops at it */
    } else {
        w->v_cruise = uni(w, 0.25, 0.75);     /* a person walking toward us */
        w->phase_t = uni(w, 2.0, 9.0);
    }
    w->phase = WP_APPROACH;
    w->v_obs = w->v_cruise;
    w->stopped_t = 0.0;
}

void world_init(vigil_world_t *w, uint64_t seed)
{
    *w = (vigil_world_t){0};
    w->rng = seed ? seed : 0x9E3779B97F4A7C15ull;
    w->noise_m = 0.006;
    w->dropout = 0.02;
    new_obstacle(w);
    w->last_meas = WORLD_MAX_RANGE_M;
}

void world_spawn(vigil_world_t *w, double d, double v_toward)
{
    w->d = d;
    w->v_cruise = v_toward;
    w->v_obs = v_toward;
    w->phase = WP_APPROACH;
    w->phase_t = uni(w, 3.0, 6.0);
    w->stopped_t = 0.0;
}

void world_step(vigil_world_t *w, double dt, double robot_mps)
{
    switch (w->phase) {
    case WP_APPROACH:
        w->v_obs = w->v_cruise;
        w->phase_t -= dt;
        if (w->v_cruise > 0.0 && (w->d < 0.55 || w->phase_t <= 0.0)) {
            w->phase = WP_HOLD;               /* person stops and looks */
            w->phase_t = uni(w, 0.8, 3.5);
        }
        break;
    case WP_HOLD:
        w->v_obs = 0.0;
        w->phase_t -= dt;
        if (w->phase_t <= 0.0) {
            w->phase = WP_LEAVE;
            if (world_rand(w) < 0.5) {
                w->d += 4.0;                  /* steps aside: out of range */
            }
        }
        break;
    case WP_LEAVE:
    default:
        w->v_obs = -0.6;                      /* walks away */
        break;
    }

    /* A box gets cleared once the robot has waited in front of it. */
    if (w->phase == WP_APPROACH && w->v_cruise == 0.0) {
        if (w->d < 1.2 && robot_mps < 0.03) {
            w->stopped_t += dt;
            if (w->stopped_t > 1.5) {
                w->phase = WP_LEAVE;
                w->d += 4.0;
            }
        } else {
            w->stopped_t = 0.0;
        }
    }

    w->d -= (w->v_obs + robot_mps) * dt;

    if (w->d <= 0.02) {                       /* bump */
        w->collisions++;
        new_obstacle(w);
    } else if (w->phase == WP_LEAVE && w->d > WORLD_MAX_RANGE_M + 0.3) {
        new_obstacle(w);
    }
}

bool world_measure(vigil_world_t *w, double *out)
{
    if (world_rand(w) < w->dropout) {
        return false;
    }
    double m = w->d;
    if (m > WORLD_MAX_RANGE_M) {
        m = WORLD_MAX_RANGE_M;                /* HC-SR04 echo timeout */
    } else {
        m += world_randn(w) * (w->noise_m + 0.005 * m);
        if (m < 0.02) m = 0.02;
        if (m > WORLD_MAX_RANGE_M) m = WORLD_MAX_RANGE_M;
    }
    w->last_meas = m;
    *out = m;
    return true;
}

int world_truth_class(const vigil_world_t *w)
{
    if (w->v_obs > 0.12 && w->d < WORLD_MAX_RANGE_M) return VIGIL_CLS_CLOSING;
    if (w->d < 1.6)                                   return VIGIL_CLS_OBSTACLE;
    return VIGIL_CLS_CLEAR;
}
