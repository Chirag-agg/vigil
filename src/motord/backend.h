/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 */
#ifndef MOTORD_BACKEND_H
#define MOTORD_BACKEND_H

#include <stdint.h>

typedef struct {
    const char *name;
    int   (*init)(void);
    /* Apply a command. speed in [0..1], brake overrides speed. Must be
     * bounded-time: called with the motor mutex held. */
    int   (*apply)(float speed, int brake, uint64_t now_ns);
    /* Speed actually reached (simulated plant, or = command without encoder). */
    float (*applied)(uint64_t now_ns);
    void  (*shutdown)(void);
} motor_backend_t;

extern const motor_backend_t motor_backend_sim;
#ifdef VIGIL_HAVE_RPI_GPIO
extern const motor_backend_t motor_backend_rpi;
#endif

#endif
