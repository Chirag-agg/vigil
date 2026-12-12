/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * vigil/nn.h - the perception network and the driving policy built on it.
 *
 * A small multilayer perceptron (17 -> 32 -> 16 -> 3) classifies the last
 * 0.8 s of range readings plus the robot's own speed into
 * CLEAR / OBSTACLE / CLOSING. Telling a box we are driving toward apart
 * from a person walking toward us requires compensating for ego-motion,
 * which a fixed distance threshold cannot do. That is the job of the network.
 *
 * Weights are trained offline (tools/train/train.py) on data from the same
 * world model the simulator uses, and compiled in (model_weights.h), so
 * inference has no file I/O, no allocation and a fixed instruction count.
 */
#ifndef VIGIL_NN_H
#define VIGIL_NN_H

#include "vigil/proto.h"

#define VIGIL_NN_WINDOW   16          /* readings in the input window     */
#define VIGIL_NN_INPUTS   (VIGIL_NN_WINDOW + 1)
#define VIGIL_NN_PERIOD_S 0.05        /* perception runs at 20 Hz         */

/* Build the network input from a window of distances (oldest first, metres)
 * and the robot's current speed as a fraction of vmax. */
void  vigil_nn_features(const float window_m[VIGIL_NN_WINDOW], float speed_frac,
                        float in[VIGIL_NN_INPUTS]);

/* Forward pass. Writes softmax probabilities, returns the arg-max class. */
int   vigil_nn_forward(const float in[VIGIL_NN_INPUTS], float probs[VIGIL_CLS_COUNT]);

/* Driving policy: expected speed under the class distribution.
 * CLEAR -> cruise, OBSTACLE -> approach and hold ~0.5 m, CLOSING -> yield. */
float vigil_policy_speed(const float probs[VIGIL_CLS_COUNT], float dist_m);

#endif /* VIGIL_NN_H */
