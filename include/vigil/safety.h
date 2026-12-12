/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * vigil/safety.h - the "decision module" of a Simplex architecture.
 *
 * A complex, unverified controller (the neural network in perceptiond)
 * proposes a speed. A small, deterministic, testable checker (this file,
 * running in vigild at 1 kHz) decides what the motor really gets:
 *
 *   final = min( AI proposal (validated, fresh, rate limited),
 *                physics envelope from the *independent* sensor,
 *                state cap (NOMINAL 1.0, DEGRADED x, SAFE_STOP 0, ...) )
 *
 * The module is pure: no I/O, no clocks, no OS calls. Time is an input.
 * That is what makes it unit-testable on any host and analysable on target.
 */
#ifndef VIGIL_SAFETY_H
#define VIGIL_SAFETY_H

#include <stdbool.h>
#include <stdint.h>
#include "vigil/proto.h"

typedef struct {
    uint64_t soft_deadline_ns;   /* AI output older than this -> DEGRADED  */
    uint64_t hard_deadline_ns;   /* AI output older than this -> SAFE_STOP */
    uint64_t sensor_deadline_ns; /* sensor older than this   -> SAFE_STOP  */
    uint64_t recovery_ns;        /* healthy time needed to leave SAFE_STOP */
    float    vmax_mps;           /* robot top speed (speed 1.0)             */
    float    brake_decel_mps2;   /* guaranteed braking deceleration         */
    float    stop_margin_m;      /* never plan to stop closer than this     */
    float    react_s;            /* actuation latency budget in the envelope*/
    float    degraded_cap;       /* fraction of envelope allowed in DEGRADED*/
    float    accel_per_s;        /* max speed increase per second (0..1/s)  */
    uint32_t reject_limit;       /* consecutive invalid outputs -> SAFE_STOP */
} vigil_safety_cfg_t;

typedef struct {
    bool     valid;
    float    distance_m;
    uint64_t t_sample_ns;
} vigil_sensor_t;

typedef struct {
    float          final_speed;   /* [0..1] to the motor                    */
    float          envelope;      /* [0..1] physics limit from the sensor   */
    float          proposal;      /* [0..1] last accepted AI proposal       */
    bool           brake;         /* request an emergency stop              */
    bool           intervened;    /* final < what the AI asked for          */
    vigil_state_t  state;
    vigil_reason_t reason;
} vigil_output_t;

typedef struct {
    vigil_safety_cfg_t cfg;
    vigil_state_t  state;
    vigil_reason_t reason;
    uint64_t state_since_ns;
    uint64_t healthy_since_ns;   /* 0 = not currently healthy               */

    bool     have_proposal;
    bool     perception_dead;
    float    proposal;           /* last accepted proposal                  */
    uint64_t proposal_rx_ns;     /* when it was received                    */
    uint32_t last_seq;
    uint32_t last_boot_id;
    uint32_t consecutive_rejects;

    float    out_speed;          /* previous output (for rate limiting)     */
    uint64_t last_tick_ns;

    /* counters */
    uint32_t rejects;
    uint32_t interventions;
    uint32_t safe_stops;
} vigil_safety_t;

void  vigil_safety_default_cfg(vigil_safety_cfg_t *cfg);
void  vigil_safety_init(vigil_safety_t *s, const vigil_safety_cfg_t *cfg,
                        uint64_t now_ns);

/* Physics envelope: largest speed fraction from which the robot can still
 * stop before (distance - stop_margin), given react_s and brake_decel. */
float vigil_envelope(const vigil_safety_cfg_t *cfg, float distance_m);

/* Validate and record a proposal. Returns true if accepted. */
bool  vigil_safety_on_proposal(vigil_safety_t *s, const vigil_proposal_t *p,
                               uint64_t now_ns);

/* The kernel reported that the AI process is gone (disconnect pulse). */
void  vigil_safety_on_perception_dead(vigil_safety_t *s, uint64_t now_ns);

/* Run one control period. */
vigil_output_t vigil_safety_tick(vigil_safety_t *s, const vigil_sensor_t *sensor,
                                 uint64_t now_ns);

const char *vigil_state_name(vigil_state_t st);
const char *vigil_reason_name(vigil_reason_t r);
const char *vigil_fault_name(unsigned f);
const char *vigil_class_name(unsigned c);

#endif /* VIGIL_SAFETY_H */
