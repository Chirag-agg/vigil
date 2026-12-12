/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * Simplex decision module. See include/vigil/safety.h for the contract.
 */
#include <math.h>
#include <stddef.h>
#include "vigil/safety.h"

#define MS(x) ((uint64_t)(x) * 1000000ull)

void vigil_safety_default_cfg(vigil_safety_cfg_t *c)
{
    c->soft_deadline_ns   = MS(120);  /* 20 Hz AI: ~2 missed frames        */
    c->hard_deadline_ns   = MS(250);  /* ~5 missed frames -> stop          */
    c->sensor_deadline_ns = MS(300);  /* HC-SR04 runs at ~15-20 Hz         */
    c->recovery_ns        = MS(1000);
    c->vmax_mps           = 0.60f;
    c->brake_decel_mps2   = 1.00f;
    c->stop_margin_m      = 0.25f;
    c->react_s            = 0.05f;
    c->degraded_cap       = 0.35f;
    c->accel_per_s        = 0.80f;
    c->reject_limit       = 3;
}

void vigil_safety_init(vigil_safety_t *s, const vigil_safety_cfg_t *cfg,
                       uint64_t now_ns)
{
    *s = (vigil_safety_t){0};
    s->cfg = *cfg;
    s->state = VS_BOOT;
    s->reason = VR_STARTUP;
    s->state_since_ns = now_ns;
    s->last_tick_ns = now_ns;
}

float vigil_envelope(const vigil_safety_cfg_t *c, float d)
{
    if (!isfinite(d)) {
        return 0.0f;
    }
    float room = d - c->stop_margin_m;
    if (room <= 0.0f) {
        return 0.0f;
    }
    /* v*t_react + v^2/(2a) <= room  ->  v = -a t + sqrt((a t)^2 + 2 a room) */
    float a = c->brake_decel_mps2;
    float at = a * c->react_s;
    float v = -at + sqrtf(at * at + 2.0f * a * room);
    float frac = v / c->vmax_mps;
    if (frac > 1.0f) frac = 1.0f;
    if (frac < 0.0f) frac = 0.0f;
    return frac;
}

bool vigil_safety_on_proposal(vigil_safety_t *s, const vigil_proposal_t *p,
                              uint64_t now_ns)
{
    if (p->boot_id != s->last_boot_id) {
        /* A new perceptiond instance (first start or restart). */
        s->last_boot_id = p->boot_id;
        s->last_seq = 0;
        s->perception_dead = false;
        s->consecutive_rejects = 0;
    }

    bool ok = true;
    if (!isfinite(p->speed) || p->speed < 0.0f || p->speed > 1.0f) ok = false;
    if (!isfinite(p->confidence) || p->confidence < 0.0f || p->confidence > 1.0f) ok = false;
    if (p->seq <= s->last_seq) ok = false;                     /* replay  */
    if (p->t_sensor_ns > now_ns + MS(1)) ok = false;           /* future  */
    if (now_ns > p->t_sensor_ns &&
        now_ns - p->t_sensor_ns > s->cfg.hard_deadline_ns) ok = false; /* decided on stale data */

    if (!ok) {
        s->rejects++;
        s->consecutive_rejects++;
        return false;
    }
    s->last_seq = p->seq;
    s->consecutive_rejects = 0;
    s->have_proposal = true;
    s->proposal = p->speed;
    s->proposal_rx_ns = now_ns;
    return true;
}

void vigil_safety_on_perception_dead(vigil_safety_t *s, uint64_t now_ns)
{
    (void)now_ns;
    s->perception_dead = true;
    s->have_proposal = false;
}

static void enter(vigil_safety_t *s, vigil_state_t st, vigil_reason_t r,
                  uint64_t now)
{
    if (st != s->state) {
        if (st == VS_SAFE_STOP) {
            s->safe_stops++;
        }
        s->state = st;
        s->state_since_ns = now;
        s->healthy_since_ns = 0;
    }
    s->reason = r;
}

vigil_output_t vigil_safety_tick(vigil_safety_t *s, const vigil_sensor_t *sen,
                                 uint64_t now)
{
    const vigil_safety_cfg_t *c = &s->cfg;
    float dt = (now > s->last_tick_ns) ? (float)(now - s->last_tick_ns) * 1e-9f : 0.0f;
    if (dt > 0.1f) dt = 0.1f;
    s->last_tick_ns = now;

    /* 1. Independent sensor -> physics envelope.
     * `now` is taken when the tick wakes, before the sensor is read, so on a
     * multi-core target the sensor driver can publish a sample stamped a
     * little after `now`. That reading is fresh (age 0), not stale. Only a
     * timestamp far in the future is treated as bad data. */
    bool sensor_ok = false;
    uint64_t sen_age = 0;
    if (sen && sen->valid) {
        if (sen->t_sample_ns <= now) {
            sen_age = now - sen->t_sample_ns;
            sensor_ok = sen_age <= c->sensor_deadline_ns;
        } else {
            sensor_ok = sen->t_sample_ns - now <= MS(5);
        }
    }
    float env = 0.0f;
    if (sensor_ok) {
        /* The reading is up to sensor_deadline old: assume we kept moving
         * at the last commanded speed since it was taken. */
        float age_s = (float)sen_age * 1e-9f;
        float d_now = sen->distance_m - s->out_speed * c->vmax_mps * age_s;
        env = vigil_envelope(c, d_now);
    }

    /* 2. Classify the health of the AI channel. */
    vigil_reason_t hard = VR_NONE, soft = VR_NONE;
    uint64_t age = (s->have_proposal && now > s->proposal_rx_ns)
                   ? now - s->proposal_rx_ns : 0;

    if (s->perception_dead)                              hard = VR_PERCEPTION_DEAD;
    else if (!sensor_ok)                                 hard = VR_SENSOR_STALE;
    else if (s->consecutive_rejects >= c->reject_limit)  hard = VR_INVALID_OUTPUT;
    else if (!s->have_proposal)                          hard = VR_STARTUP;
    else if (age > c->hard_deadline_ns)                  hard = VR_DEADLINE_HARD;
    else if (age > c->soft_deadline_ns)                  soft = VR_DEADLINE_SOFT;
    else if (s->consecutive_rejects > 0)                 soft = VR_INVALID_OUTPUT;

    bool healthy = (hard == VR_NONE && soft == VR_NONE);
    if (healthy) {
        if (s->healthy_since_ns == 0) s->healthy_since_ns = now;
    } else {
        s->healthy_since_ns = 0;
    }

    /* 3. State machine. */
    switch (s->state) {
    case VS_BOOT:
        if (healthy) enter(s, VS_RECOVERING, VR_STARTUP, now);
        else         s->reason = (hard != VR_NONE) ? hard : soft;
        break;
    case VS_NOMINAL:
        if (hard != VR_NONE)      enter(s, VS_SAFE_STOP, hard, now);
        else if (soft != VR_NONE) enter(s, VS_DEGRADED, soft, now);
        else                      s->reason = VR_NONE;
        break;
    case VS_DEGRADED:
        if (hard != VR_NONE)      enter(s, VS_SAFE_STOP, hard, now);
        else if (healthy)         enter(s, VS_NOMINAL, VR_RECOVERED, now);
        else                      s->reason = soft;
        break;
    case VS_SAFE_STOP:
        if (!healthy) {
            s->reason = (hard != VR_NONE) ? hard : soft;
        } else if (now - s->healthy_since_ns >= c->recovery_ns) {
            enter(s, VS_RECOVERING, VR_RECOVERED, now);
        }
        break;
    case VS_RECOVERING:
        if (!healthy)             enter(s, VS_SAFE_STOP, (hard != VR_NONE) ? hard : soft, now);
        else if (now - s->state_since_ns >= c->recovery_ns)
                                  enter(s, VS_NOMINAL, VR_RECOVERED, now);
        break;
    default:
        enter(s, VS_SAFE_STOP, VR_NONE, now);
        break;
    }

    /* 4. Compose the command. */
    float want = s->have_proposal ? s->proposal : 0.0f;
    float cap;
    switch (s->state) {
    case VS_NOMINAL:    cap = env; break;
    case VS_DEGRADED:   cap = env * c->degraded_cap; break;
    case VS_RECOVERING: {
        float ramp = c->recovery_ns ? (float)(now - s->state_since_ns) / (float)c->recovery_ns : 1.0f;
        if (ramp > 1.0f) ramp = 1.0f;
        cap = env * ramp;
        break;
    }
    default:            cap = 0.0f; break;
    }
    float target = want < cap ? want : cap;

    /* Rate limit acceleration only; slowing down is never delayed. */
    float out = target;
    float max_up = s->out_speed + c->accel_per_s * dt;
    if (out > max_up) out = max_up;
    if (out < 0.0f) out = 0.0f;
    s->out_speed = out;

    vigil_output_t o;
    o.final_speed = out;
    o.envelope = env;
    o.proposal = want;
    o.brake = (s->state == VS_SAFE_STOP) || (sensor_ok && env <= 0.0f);
    o.state = s->state;
    o.reason = s->reason;
    o.intervened = (s->state != VS_BOOT) && (want > cap + 0.02f);
    if (o.intervened && s->state == VS_NOMINAL) {
        o.reason = VR_ENVELOPE;
    }
    return o;
}

const char *vigil_state_name(vigil_state_t st)
{
    static const char *n[VS_COUNT] = {
        "BOOT", "NOMINAL", "DEGRADED", "SAFE_STOP", "RECOVERING"
    };
    return (st < VS_COUNT) ? n[st] : "?";
}

const char *vigil_reason_name(vigil_reason_t r)
{
    static const char *n[VR_COUNT] = {
        "none", "startup", "perception_dead", "deadline_soft", "deadline_hard",
        "invalid_output", "sensor_stale", "envelope", "recovered", "bypass"
    };
    return (r < VR_COUNT) ? n[r] : "?";
}

const char *vigil_fault_name(unsigned f)
{
    static const char *n[VF_COUNT] = {
        "none", "crash", "hang", "garbage", "slow", "blind", "kill", "escape"
    };
    return (f < VF_COUNT) ? n[f] : "?";
}

const char *vigil_class_name(unsigned c)
{
    static const char *n[VIGIL_CLS_COUNT] = { "clear", "obstacle", "closing" };
    return (c < VIGIL_CLS_COUNT) ? n[c] : "?";
}
