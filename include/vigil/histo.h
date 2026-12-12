/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * vigil/histo.h - fixed-bucket latency histogram (no allocation, O(buckets)).
 */
#ifndef VIGIL_HISTO_H
#define VIGIL_HISTO_H

#include <stdint.h>
#include "vigil/proto.h"

extern const uint32_t vigil_hist_bounds_us[VIGIL_HIST_BUCKETS];

static inline void vigil_hist_add(uint32_t h[VIGIL_HIST_BUCKETS], float us)
{
    for (int i = 0; i < VIGIL_HIST_BUCKETS - 1; i++) {
        if (us < (float)vigil_hist_bounds_us[i]) {
            h[i]++;
            return;
        }
    }
    h[VIGIL_HIST_BUCKETS - 1]++;
}

#endif /* VIGIL_HISTO_H */
