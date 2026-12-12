/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * Simulated drive train: first-order response when speeding up, a fixed
 * deceleration when slowing down, a harder one on an emergency brake.
 * The numbers match tools/closed_loop so host and target behave alike.
 */
#include "backend.h"

#define VMAX_MPS   0.6f
#define BRAKE_MPS2 1.6f
#define TAU_S      0.15f

static float g_cmd, g_speed;
static int g_brake;
static uint64_t g_last_ns;

static void integrate(uint64_t now)
{
    if (g_last_ns == 0 || now <= g_last_ns) { g_last_ns = now; return; }
    float t = (float)(now - g_last_ns) * 1e-9f;
    g_last_ns = now;
    if (t > 0.5f) t = 0.5f;
    while (t > 0.0f) {                       /* 1 ms integration steps */
        float dt = t > 0.001f ? 0.001f : t;
        t -= dt;
        float target = g_brake ? 0.0f : g_cmd;
        if (g_brake || target < g_speed) {
            float dec = (g_brake ? BRAKE_MPS2 : 0.75f * BRAKE_MPS2) / VMAX_MPS * dt;
            g_speed = (g_speed - dec > target) ? g_speed - dec : target;
        } else {
            g_speed += (target - g_speed) * (dt / TAU_S);
        }
        if (g_speed < 0.0f) g_speed = 0.0f;
    }
}

static int sim_init(void) { g_cmd = g_speed = 0.0f; g_brake = 0; g_last_ns = 0; return 0; }

static int sim_apply(float speed, int brake, uint64_t now)
{
    integrate(now);
    g_cmd = speed;
    g_brake = brake;
    return 0;
}

static float sim_applied(uint64_t now)
{
    integrate(now);
    return g_speed;
}

static void sim_shutdown(void) { g_cmd = 0.0f; g_brake = 1; }

const motor_backend_t motor_backend_sim = {
    "sim", sim_init, sim_apply, sim_applied, sim_shutdown
};
