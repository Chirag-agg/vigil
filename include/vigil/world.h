/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * vigil/world.h - a tiny 1-D world: a robot driving forward and one
 * obstacle ahead of it (a box, or a person who walks toward the robot,
 * pauses and walks away). Used by:
 *   - sonard's simulated HC-SR04 backend (closed loop with motord), and
 *   - tools/gen_dataset, which produces the neural network training data.
 * Using the same model for both keeps the network's training distribution
 * identical to what it sees at run time in simulation.
 */
#ifndef VIGIL_WORLD_H
#define VIGIL_WORLD_H

#include <stdbool.h>
#include <stdint.h>

enum world_phase { WP_APPROACH, WP_HOLD, WP_LEAVE };

typedef struct {
    double   d;            /* true distance robot -> obstacle (m)            */
    double   v_obs;        /* obstacle speed, + = toward the robot (m/s)     */
    double   v_cruise;     /* speed the obstacle walks at during APPROACH    */
    int      phase;
    double   phase_t;      /* time left in the current phase (s)             */
    double   stopped_t;    /* how long the robot has been stopped nearby     */
    uint64_t rng;
    uint32_t collisions;
    double   last_meas;    /* last valid measurement (for dropouts)          */
    double   noise_m;      /* 1-sigma sensor noise                           */
    double   dropout;      /* probability a reading is invalid              */
} vigil_world_t;

#define WORLD_MAX_RANGE_M 4.0   /* HC-SR04 maximum range */

void   world_init(vigil_world_t *w, uint64_t seed);
/* Advance by dt seconds with the robot moving forward at robot_mps. */
void   world_step(vigil_world_t *w, double dt, double robot_mps);
/* One simulated HC-SR04 reading. Returns false on a dropout. */
bool   world_measure(vigil_world_t *w, double *out_m);
/* Make an obstacle appear (the "person steps out" demo button). */
void   world_spawn(vigil_world_t *w, double d, double v_toward);
/* Ground-truth class for supervised learning (enum vigil_class). */
int    world_truth_class(const vigil_world_t *w);
/* Uniform [0,1) and standard normal from the world's private RNG. */
double world_rand(vigil_world_t *w);
double world_randn(vigil_world_t *w);

#endif /* VIGIL_WORLD_H */
