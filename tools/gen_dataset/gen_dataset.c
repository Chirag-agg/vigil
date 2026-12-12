/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * gen_dataset - produce supervised training data for the perception network
 * from the same world model (src/core/world.c) that the simulator runs.
 *
 *   gen_dataset <out.bin> [samples] [seed]
 *
 * File format (little endian):
 *   int32 n, int32 f, float32 x[n][f] (raw, un-normalised), int32 y[n]
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include "vigil/nn.h"
#include "vigil/world.h"

#define VMAX 0.6

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "usage: %s out.bin [samples] [seed]\n", argv[0]);
        return 2;
    }
    long n = argc > 2 ? atol(argv[2]) : 200000;
    uint64_t seed = argc > 3 ? strtoull(argv[3], NULL, 0) : 1;
    FILE *f = fopen(argv[1], "wb");
    if (!f) { perror("fopen"); return 1; }

    float *x = malloc(sizeof(float) * (size_t)n * VIGIL_NN_INPUTS);
    int32_t *y = malloc(sizeof(int32_t) * (size_t)n);
    if (!x || !y) { perror("malloc"); return 1; }

    long count = 0;
    int counts[VIGIL_CLS_COUNT] = {0};
    for (int episode = 0; count < n; episode++) {
        vigil_world_t w;
        world_init(&w, seed * 7919u + (uint64_t)episode * 104729u + 1u);
        w.noise_m = 0.004 + 0.012 * world_rand(&w);
        w.dropout = 0.06 * world_rand(&w);
        int random_driver = world_rand(&w) < 0.25;

        float win[VIGIL_NN_WINDOW];
        for (int i = 0; i < VIGIL_NN_WINDOW; i++) win[i] = (float)WORLD_MAX_RANGE_M;
        double speed = 0.0, cmd = 0.0, last = WORLD_MAX_RANGE_M;
        int steps = 600 + (int)(world_rand(&w) * 1200);   /* 30..90 s */

        for (int s = 0; s < steps && count < n; s++) {
            for (int k = 0; k < 5; k++) {                  /* 10 ms substeps */
                speed += (cmd - speed) * (0.01 / 0.15);
                world_step(&w, 0.01, speed * VMAX);
            }
            double m;
            if (world_measure(&w, &m)) last = m;
            for (int i = 0; i < VIGIL_NN_WINDOW - 1; i++) win[i] = win[i + 1];
            win[VIGIL_NN_WINDOW - 1] = (float)last;

            int cls = world_truth_class(&w);
            if (s >= VIGIL_NN_WINDOW) {
                float *row = &x[(size_t)count * VIGIL_NN_INPUTS];
                for (int i = 0; i < VIGIL_NN_WINDOW; i++) row[i] = win[i];
                row[VIGIL_NN_WINDOW] = (float)speed;
                y[count] = cls;
                counts[cls]++;
                count++;
            }

            /* The driver: an oracle policy (or a random walk) so the data
             * covers every combination of ego speed and obstacle motion. */
            if (random_driver) {
                cmd += (world_rand(&w) - 0.5) * 0.2;
            } else {
                float p[VIGIL_CLS_COUNT] = {0};
                p[cls] = 1.0f;
                cmd = vigil_policy_speed(p, (float)last);
                cmd += (world_rand(&w) - 0.5) * 0.1;
            }
            if (cmd < 0.0) cmd = 0.0;
            if (cmd > 1.0) cmd = 1.0;
            /* a crude stand-in for the guardian so the data has few bumps */
            if (last < 0.35) cmd = 0.0;
        }
    }

    int32_t hdr[2] = { (int32_t)n, VIGIL_NN_INPUTS };
    fwrite(hdr, sizeof hdr, 1, f);
    fwrite(x, sizeof(float), (size_t)n * VIGIL_NN_INPUTS, f);
    fwrite(y, sizeof(int32_t), (size_t)n, f);
    fclose(f);
    fprintf(stderr, "wrote %ld samples: clear=%d obstacle=%d closing=%d\n",
            n, counts[0], counts[1], counts[2]);
    free(x); free(y);
    return 0;
}
