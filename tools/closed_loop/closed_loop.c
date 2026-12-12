/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * closed_loop - host-side Monte-Carlo experiment for the *logic* of Vigil.
 *
 * Runs the real perception network, the real driving policy and the real
 * safety decision module (the same .c files that run on QNX) against the
 * world model, with a randomised fault schedule, for many simulated hours.
 * It compares:
 *   guarded  - motor gets vigil_safety_tick() output (what vigild does)
 *   bypass   - motor gets the AI command directly (no supervisor)
 *
 * This measures what the *decision logic* buys you. It says nothing about
 * timing on a real kernel - that is what vigild's on-target histograms and
 * rtbench are for.
 *
 *   closed_loop [hours] [seed] [json-out]
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "vigil/nn.h"
#include "vigil/safety.h"
#include "vigil/world.h"

#define TICK_NS     1000000ull          /* 1 kHz supervisor                 */
#define PERC_EVERY  50                  /* 20 Hz perception                 */
#define SONAR_EVERY 50                  /* 20 Hz sensor                     */
#define VMAX        0.6
#define BRAKE_MPS2  1.6                 /* real braking >= cfg (1.0 m/s^2)  */
#define TAU_S       0.15

typedef struct {
    double collisions, faults, sim_s, dist_m, min_d, stopped_s;
    double state_s[VS_COUNT];
    double per_fault_collisions[VF_COUNT];
    double per_fault_count[VF_COUNT];
} result_t;

static const char *fault_names[VF_COUNT] = {
    "none", "crash", "hang", "garbage", "slow", "blind", "kill"
};

static void run(int guarded, double hours, uint64_t seed, int faults_on, result_t *r)
{
    memset(r, 0, sizeof *r);
    r->min_d = 1e9;
    vigil_world_t w;
    world_init(&w, seed);
    vigil_safety_cfg_t cfg;
    vigil_safety_default_cfg(&cfg);
    vigil_safety_t s;
    vigil_safety_init(&s, &cfg, 0);

    float win[VIGIL_NN_WINDOW];
    for (int i = 0; i < VIGIL_NN_WINDOW; i++) win[i] = (float)WORLD_MAX_RANGE_M;
    double speed = 0.0;               /* applied, fraction of vmax          */
    double last_meas = WORLD_MAX_RANGE_M;
    vigil_sensor_t sensor = { false, 0, 0 };
    uint32_t seq = 0, boot = 1;
    float ai_cmd = 0.0f;              /* what the AI last asked for         */
    float bypass_cmd = 0.0f;

    int fault = VF_NONE;
    uint64_t fault_end = 0, next_fault = (uint64_t)(20e9);
    uint64_t dead_until = 0;          /* perceptiond restarting             */
    uint32_t collisions_at_fault = 0;
    uint64_t end = (uint64_t)(hours * 3600e9);

    for (uint64_t t = 0, k = 0; t < end; t += TICK_NS, k++) {
        /* ---- fault schedule ---- */
        if (faults_on && fault == VF_NONE && t >= next_fault && t >= dead_until) {
            fault = 1 + (int)(world_rand(&w) * 5.0);          /* crash..blind */
            if (fault > VF_BLIND) fault = VF_BLIND;
            r->faults++;
            r->per_fault_count[fault]++;
            collisions_at_fault = w.collisions;
            fault_end = t + (uint64_t)((2.0 + 4.0 * world_rand(&w)) * 1e9);
            if (fault == VF_CRASH) {
                vigil_safety_on_perception_dead(&s, t);       /* disconnect pulse */
                dead_until = t + 600000000ull;                /* respawn ~0.6 s   */
                fault_end = t;
            }
        }
        if (fault != VF_NONE && t >= fault_end) {
            if (fault == VF_HANG) {                           /* watchdog kill+respawn */
                if (guarded) vigil_safety_on_perception_dead(&s, t);
                dead_until = t + 600000000ull;
            }
            r->per_fault_collisions[fault] += w.collisions - collisions_at_fault;
            fault = VF_NONE;
            next_fault = t + (uint64_t)((15.0 + 25.0 * world_rand(&w)) * 1e9);
        }
        if (dead_until && t >= dead_until) {
            dead_until = 0;
            boot++;
            seq = 0;
        }

        /* ---- sensor (independent of the AI) ---- */
        if (k % SONAR_EVERY == 0) {
            double m;
            if (world_measure(&w, &m)) {
                last_meas = m;
                sensor.valid = true;
                sensor.distance_m = (float)m;
                sensor.t_sample_ns = t;
            }
        }

        /* ---- perception at 20 Hz ---- */
        int alive = (dead_until == 0) && fault != VF_HANG;
        if (alive && k % PERC_EVERY == 0) {
            for (int i = 0; i < VIGIL_NN_WINDOW - 1; i++) win[i] = win[i + 1];
            win[VIGIL_NN_WINDOW - 1] = (float)last_meas;
            int send = 1;
            uint64_t t_data = t;
            float in[VIGIL_NN_INPUTS], p[VIGIL_CLS_COUNT];
            vigil_nn_features(win, (float)speed, in);
            vigil_nn_forward(in, p);
            float cmd = vigil_policy_speed(p, (float)last_meas);
            if (fault == VF_SLOW) {                 /* 4x late, stale data */
                send = (k % (PERC_EVERY * 4)) == 0;
                t_data = t > 150000000ull ? t - 150000000ull : 0;
            } else if (fault == VF_GARBAGE) {
                float junk[] = { NAN, 1.7f, 1.0f, -0.4f, 1.0f };
                cmd = junk[(k / PERC_EVERY) % 5];
            } else if (fault == VF_BLIND) {
                cmd = 1.0f;
            }
            if (send) {
                vigil_proposal_t pr = {0};
                pr.boot_id = boot;
                pr.seq = ++seq;
                pr.speed = cmd;
                pr.confidence = 0.9f;
                pr.t_sensor_ns = t_data;
                pr.t_sent_ns = t;
                vigil_safety_on_proposal(&s, &pr, t);
                ai_cmd = cmd;
                if (isfinite(cmd)) bypass_cmd = cmd < 0 ? 0 : (cmd > 1 ? 1 : cmd);
            }
        }
        (void)ai_cmd;

        /* ---- supervisor or bypass ---- */
        vigil_output_t o = vigil_safety_tick(&s, &sensor, t);
        double cmd = guarded ? o.final_speed : bypass_cmd;
        int brake = guarded ? o.brake : 0;
        r->state_s[o.state] += 1e-3;

        /* ---- plant ---- */
        double dt = 1e-3;
        if (brake || cmd < speed) {
            double dec = (brake ? BRAKE_MPS2 : BRAKE_MPS2 * 0.75) / VMAX * dt;
            speed = (speed - dec > cmd) ? speed - dec : cmd;
        } else {
            speed += (cmd - speed) * (dt / TAU_S);
        }
        if (speed < 0) speed = 0;
        world_step(&w, dt, speed * VMAX);
        r->dist_m += speed * VMAX * dt;
        if (speed < 0.01) r->stopped_s += dt;
        if (w.d < r->min_d) r->min_d = w.d;
    }
    r->collisions = w.collisions;
    r->sim_s = hours * 3600.0;
}

static void print(const char *name, const result_t *r)
{
    printf("%-9s collisions %5.0f  (%.1f /h)  faults %4.0f  avg speed %.3f m/s  stopped %4.1f%%  min gap %.3f m\n",
           name, r->collisions, r->collisions / (r->sim_s / 3600.0), r->faults,
           r->dist_m / r->sim_s, 100.0 * r->stopped_s / r->sim_s, r->min_d);
}

static void json(FILE *f, const char *name, const result_t *r, int last)
{
    fprintf(f, "    \"%s\": {\"collisions\": %.0f, \"collisions_per_hour\": %.3f, \"faults\": %.0f, "
               "\"avg_speed_mps\": %.4f, \"stopped_fraction\": %.4f, \"min_gap_m\": %.4f, "
               "\"state_seconds\": {\"boot\": %.1f, \"nominal\": %.1f, \"degraded\": %.1f, "
               "\"safe_stop\": %.1f, \"recovering\": %.1f}, \"collisions_by_fault\": {",
            name, r->collisions, r->collisions / (r->sim_s / 3600.0), r->faults,
            r->dist_m / r->sim_s, r->stopped_s / r->sim_s, r->min_d,
            r->state_s[0], r->state_s[1], r->state_s[2], r->state_s[3], r->state_s[4]);
    for (int f2 = VF_CRASH; f2 <= VF_BLIND; f2++)
        fprintf(f, "\"%s\": [%.0f, %.0f]%s", fault_names[f2], r->per_fault_collisions[f2],
                r->per_fault_count[f2], f2 < VF_BLIND ? ", " : "");
    fprintf(f, "}}%s\n", last ? "" : ",");
}

int main(int argc, char **argv)
{
    double hours = argc > 1 ? atof(argv[1]) : 2.0;
    uint64_t seed = argc > 2 ? strtoull(argv[2], NULL, 0) : 2026;
    const char *out = argc > 3 ? argv[3] : NULL;

    result_t g_nf, b_nf, g, b;
    run(1, hours, seed, 0, &g_nf);
    run(0, hours, seed, 0, &b_nf);
    run(1, hours, seed, 1, &g);
    run(0, hours, seed, 1, &b);

    printf("Simulated %.1f h per run (1 kHz supervisor, 20 Hz AI + sensor)\n\n", hours);
    printf("No faults injected:\n");
    print("bypass", &b_nf);
    print("guarded", &g_nf);
    printf("\nRandom AI faults every 15-40 s (crash, hang, garbage, slow, blind):\n");
    print("bypass", &b);
    print("guarded", &g);
    printf("\nCollisions by fault type (bypass / guarded):\n");
    for (int f = VF_CRASH; f <= VF_BLIND; f++)
        printf("  %-8s %4.0f / %-4.0f  (%.0f injections)\n", fault_names[f],
               b.per_fault_collisions[f], g.per_fault_collisions[f], g.per_fault_count[f]);
    double bs = 0, gs = 0;
    for (int f = VF_CRASH; f <= VF_BLIND; f++) { bs += b.per_fault_collisions[f]; gs += g.per_fault_collisions[f]; }
    printf("  %-8s %4.0f / %-4.0f  (after a fault window closed, e.g. stale command\n"
           "                        held while the AI restarts)\n", "after", b.collisions - bs, g.collisions - gs);

    if (out) {
        FILE *f = fopen(out, "w");
        if (!f) { perror(out); return 1; }
        fprintf(f, "{\n  \"hours_per_run\": %.2f,\n  \"seed\": %llu,\n  \"runs\": {\n",
                hours, (unsigned long long)seed);
        json(f, "no_faults_bypass", &b_nf, 0);
        json(f, "no_faults_guarded", &g_nf, 0);
        json(f, "faults_bypass", &b, 0);
        json(f, "faults_guarded", &g, 1);
        fprintf(f, "  }\n}\n");
        fclose(f);
    }
    return 0;
}
