/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host unit tests for the portable core (safety decision module, network,
 * world model, histogram). Run with `make test`.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "vigil/histo.h"
#include "vigil/nn.h"
#include "vigil/safety.h"
#include "vigil/world.h"
#include "nn_vectors.h"

static int failures, checks;

#define CHECK(cond) do { checks++; if (!(cond)) { failures++; \
    fprintf(stderr, "  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define MS(x) ((uint64_t)(x) * 1000000ull)

static vigil_proposal_t prop(uint32_t seq, float speed, uint64_t t)
{
    vigil_proposal_t p = {0};
    p.boot_id = 42;
    p.seq = seq;
    p.speed = speed;
    p.confidence = 0.9f;
    p.t_sensor_ns = t;
    p.t_sent_ns = t;
    return p;
}

static vigil_sensor_t sensor(float d, uint64_t t)
{
    vigil_sensor_t s = { true, d, t };
    return s;
}

/* Drive the supervisor with healthy 20 Hz proposals until NOMINAL. */
static uint64_t make_nominal(vigil_safety_t *s, uint32_t *seq, float speed, float d)
{
    uint64_t t = MS(10);
    for (int i = 0; i < 3000; i++, t += MS(1)) {
        if (i % 50 == 0) {
            vigil_proposal_t p = prop(++*seq, speed, t);
            vigil_safety_on_proposal(s, &p, t);
        }
        vigil_sensor_t se = sensor(d, t);
        vigil_safety_tick(s, &se, t);
    }
    return t;
}

static void test_envelope(void)
{
    vigil_safety_cfg_t c;
    vigil_safety_default_cfg(&c);
    CHECK(vigil_envelope(&c, 0.0f) == 0.0f);
    CHECK(vigil_envelope(&c, c.stop_margin_m) == 0.0f);
    CHECK(vigil_envelope(&c, NAN) == 0.0f);
    CHECK(vigil_envelope(&c, 10.0f) == 1.0f);
    float prev = 0.0f;
    for (float d = 0.2f; d < 3.0f; d += 0.05f) {      /* monotone */
        float e = vigil_envelope(&c, d);
        CHECK(e >= prev - 1e-6f);
        prev = e;
    }
    /* Physics check: from the envelope speed the robot stops in time. */
    for (float d = 0.3f; d < 2.0f; d += 0.1f) {
        float v = vigil_envelope(&c, d) * c.vmax_mps;
        float stop = v * c.react_s + v * v / (2.0f * c.brake_decel_mps2);
        CHECK(stop <= d - c.stop_margin_m + 1e-4f);
    }
}

static void test_boot_and_recover(void)
{
    vigil_safety_cfg_t c;
    vigil_safety_default_cfg(&c);
    vigil_safety_t s;
    vigil_safety_init(&s, &c, 0);
    vigil_sensor_t se = sensor(3.0f, MS(1));
    vigil_output_t o = vigil_safety_tick(&s, &se, MS(1));
    CHECK(o.state == VS_BOOT && o.final_speed == 0.0f);

    uint32_t seq = 0;
    make_nominal(&s, &seq, 0.5f, 3.0f);
    CHECK(s.state == VS_NOMINAL);
    se = sensor(3.0f, MS(3010));
    o = vigil_safety_tick(&s, &se, MS(3010));
    CHECK(fabsf(o.final_speed - 0.5f) < 1e-3f);   /* AI in charge */
}

static void test_perception_death(void)
{
    vigil_safety_cfg_t c;
    vigil_safety_default_cfg(&c);
    vigil_safety_t s;
    vigil_safety_init(&s, &c, 0);
    uint32_t seq = 0;
    uint64_t t = make_nominal(&s, &seq, 0.5f, 3.0f);
    vigil_safety_on_perception_dead(&s, t);
    vigil_sensor_t se = sensor(3.0f, t);
    vigil_output_t o = vigil_safety_tick(&s, &se, t);
    CHECK(o.state == VS_SAFE_STOP);                  /* same tick */
    CHECK(o.reason == VR_PERCEPTION_DEAD);
    CHECK(o.final_speed == 0.0f && o.brake);
    CHECK(s.safe_stops == 1);

    /* A restarted perception (new boot id) must be healthy for the whole
     * recovery window before the robot moves again, then ramps up. */
    seq = 0;
    uint64_t t0 = t;
    float first_motion_ms = -1.0f;
    for (int i = 0; i < 4000; i++, t += MS(1)) {
        if (i % 50 == 0) {
            vigil_proposal_t p = prop(++seq, 0.5f, t);
            p.boot_id = 43;
            vigil_safety_on_proposal(&s, &p, t);
        }
        se = sensor(3.0f, t);
        o = vigil_safety_tick(&s, &se, t);
        if (o.final_speed > 0.0f && first_motion_ms < 0.0f)
            first_motion_ms = (float)(t - t0) / 1e6f;
    }
    CHECK(first_motion_ms >= 999.0f);
    CHECK(o.state == VS_NOMINAL);
}

static void test_deadlines(void)
{
    vigil_safety_cfg_t c;
    vigil_safety_default_cfg(&c);
    vigil_safety_t s;
    vigil_safety_init(&s, &c, 0);
    uint32_t seq = 0;
    uint64_t t = make_nominal(&s, &seq, 0.8f, 3.0f);
    uint64_t last = s.proposal_rx_ns;
    vigil_output_t o = {0};
    vigil_state_t at_soft = VS_BOOT, at_hard = VS_BOOT;
    for (; t < last + MS(400); t += MS(1)) {
        vigil_sensor_t se = sensor(3.0f, t);
        o = vigil_safety_tick(&s, &se, t);
        if (t == last + c.soft_deadline_ns + MS(1)) at_soft = o.state;
        if (t == last + c.hard_deadline_ns + MS(1)) at_hard = o.state;
        if (o.state == VS_DEGRADED) CHECK(o.final_speed <= c.degraded_cap + 1e-4f);
    }
    CHECK(at_soft == VS_DEGRADED);
    CHECK(at_hard == VS_SAFE_STOP);
    CHECK(o.final_speed == 0.0f);
}

static void test_invalid_outputs(void)
{
    vigil_safety_cfg_t c;
    vigil_safety_default_cfg(&c);
    vigil_safety_t s;
    vigil_safety_init(&s, &c, 0);
    uint32_t seq = 0;
    uint64_t t = make_nominal(&s, &seq, 0.5f, 3.0f);

    vigil_proposal_t p = prop(++seq, NAN, t);
    CHECK(!vigil_safety_on_proposal(&s, &p, t));
    p = prop(++seq, 1.7f, t);
    CHECK(!vigil_safety_on_proposal(&s, &p, t));
    p = prop(seq - 5, 0.3f, t);                    /* replayed sequence */
    CHECK(!vigil_safety_on_proposal(&s, &p, t));
    p = prop(++seq, 0.3f, t + MS(50));             /* timestamp from the future */
    CHECK(!vigil_safety_on_proposal(&s, &p, t));
    p = prop(++seq, 0.3f, t - MS(900));            /* decided on stale data */
    CHECK(!vigil_safety_on_proposal(&s, &p, t));
    vigil_sensor_t se = sensor(3.0f, t);
    vigil_output_t o = vigil_safety_tick(&s, &se, t);
    CHECK(o.state == VS_SAFE_STOP && o.reason == VR_INVALID_OUTPUT);
    CHECK(s.rejects == 5);
}

static void test_envelope_override(void)
{
    vigil_safety_cfg_t c;
    vigil_safety_default_cfg(&c);
    vigil_safety_t s;
    vigil_safety_init(&s, &c, 0);
    uint32_t seq = 0;
    uint64_t t = make_nominal(&s, &seq, 1.0f, 3.0f);
    /* The AI keeps asking for full speed while the obstacle is 0.4 m away. */
    vigil_proposal_t p = prop(++seq, 1.0f, t);
    vigil_safety_on_proposal(&s, &p, t);
    vigil_sensor_t se = sensor(0.32f, t);
    vigil_output_t o = vigil_safety_tick(&s, &se, t);
    CHECK(o.state == VS_NOMINAL);
    CHECK(o.intervened && o.reason == VR_ENVELOPE);
    CHECK(o.final_speed <= vigil_envelope(&c, 0.32f) + 1e-6f);
    se = sensor(0.15f, t + MS(1));
    o = vigil_safety_tick(&s, &se, t + MS(1));
    CHECK(o.final_speed == 0.0f && o.brake);
}

static void test_sensor_stale(void)
{
    vigil_safety_cfg_t c;
    vigil_safety_default_cfg(&c);
    vigil_safety_t s;
    vigil_safety_init(&s, &c, 0);
    uint32_t seq = 0;
    uint64_t t = make_nominal(&s, &seq, 0.5f, 3.0f);
    vigil_sensor_t se = sensor(3.0f, t - c.sensor_deadline_ns - MS(1));
    vigil_output_t o = vigil_safety_tick(&s, &se, t);
    CHECK(o.state == VS_SAFE_STOP && o.reason == VR_SENSOR_STALE);

    /* A sample published by another core just after the tick started is
     * fresh, not stale; one stamped far in the future is bad data. */
    vigil_safety_init(&s, &c, 0);
    seq = 0;
    t = make_nominal(&s, &seq, 0.5f, 3.0f);
    se = sensor(3.0f, t + MS(2));
    o = vigil_safety_tick(&s, &se, t);
    CHECK(o.state == VS_NOMINAL && o.reason != VR_SENSOR_STALE);
    se = sensor(3.0f, t + MS(500));
    o = vigil_safety_tick(&s, &se, t + MS(1));
    CHECK(o.state == VS_SAFE_STOP && o.reason == VR_SENSOR_STALE);
}

static void test_rate_limit(void)
{
    vigil_safety_cfg_t c;
    vigil_safety_default_cfg(&c);
    vigil_safety_t s;
    vigil_safety_init(&s, &c, 0);
    uint32_t seq = 0;
    uint64_t t = make_nominal(&s, &seq, 0.0f, 3.0f);
    vigil_proposal_t p = prop(++seq, 1.0f, t);
    vigil_safety_on_proposal(&s, &p, t);
    vigil_sensor_t se = sensor(3.0f, t + MS(1));
    vigil_output_t o = vigil_safety_tick(&s, &se, t + MS(1));
    CHECK(o.final_speed <= c.accel_per_s * 0.002f + 1e-6f);   /* ramps up */
    p = prop(++seq, 0.0f, t + MS(2));
    vigil_safety_on_proposal(&s, &p, t + MS(2));
    se = sensor(3.0f, t + MS(2));
    o = vigil_safety_tick(&s, &se, t + MS(2));
    CHECK(o.final_speed == 0.0f);                              /* stops now */
}

static void test_nn_matches_numpy(void)
{
    for (int i = 0; i < NN_VECTORS; i++) {
        float in[VIGIL_NN_INPUTS], probs[VIGIL_CLS_COUNT];
        vigil_nn_features(nn_vec_raw[i], nn_vec_raw[i][VIGIL_NN_WINDOW], in);
        vigil_nn_forward(in, probs);
        for (int k = 0; k < VIGIL_CLS_COUNT; k++)
            CHECK(fabsf(probs[k] - nn_vec_probs[i][k]) < 1e-4f);
    }
}

static void test_nn_behaviour(void)
{
    float w[VIGIL_NN_WINDOW], in[VIGIL_NN_INPUTS], p[VIGIL_CLS_COUNT];
    /* Robot stopped, something walks toward it at 0.5 m/s from 2.0 m. */
    for (int i = 0; i < VIGIL_NN_WINDOW; i++) w[i] = 2.0f - 0.5f * 0.05f * (float)i;
    vigil_nn_features(w, 0.0f, in);
    CHECK(vigil_nn_forward(in, p) == VIGIL_CLS_CLOSING);
    CHECK(vigil_policy_speed(p, w[VIGIL_NN_WINDOW - 1]) < 0.15f);
    /* Same distance change but caused by our own motion at 0.5 m/s (0.83 of
     * vmax): a static box. Not "closing" - the network compensates ego-motion. */
    vigil_nn_features(w, 0.5f / 0.6f, in);
    CHECK(vigil_nn_forward(in, p) != VIGIL_CLS_CLOSING);
    /* Nothing in range. */
    for (int i = 0; i < VIGIL_NN_WINDOW; i++) w[i] = 4.0f;
    vigil_nn_features(w, 0.5f, in);
    CHECK(vigil_nn_forward(in, p) == VIGIL_CLS_CLEAR);
    CHECK(vigil_policy_speed(p, 4.0f) > 0.8f);
}

static void test_world(void)
{
    vigil_world_t w;
    world_init(&w, 123);
    double d0 = w.d;
    world_spawn(&w, 1.0, 0.0);
    world_step(&w, 0.1, 0.5);
    CHECK(fabs(w.d - 0.95) < 1e-9);
    (void)d0;
    world_spawn(&w, 0.1, 0.0);
    for (int i = 0; i < 100; i++) world_step(&w, 0.01, 0.6);
    CHECK(w.collisions == 1);
    int valid = 0;
    for (int i = 0; i < 1000; i++) { double m; valid += world_measure(&w, &m); }
    CHECK(valid > 900 && valid < 1000);
}

static void test_histo(void)
{
    uint32_t h[VIGIL_HIST_BUCKETS] = {0};
    vigil_hist_add(h, 0.5f);
    vigil_hist_add(h, 1.5f);
    vigil_hist_add(h, 7.0f);
    vigil_hist_add(h, 99999.0f);
    CHECK(h[0] == 1 && h[1] == 1 && h[3] == 1 && h[VIGIL_HIST_BUCKETS - 1] == 1);
}

int main(void)
{
    struct { const char *name; void (*fn)(void); } tests[] = {
        { "envelope physics",        test_envelope },
        { "boot and recovery",       test_boot_and_recover },
        { "perception death",        test_perception_death },
        { "soft/hard deadlines",     test_deadlines },
        { "invalid AI outputs",      test_invalid_outputs },
        { "envelope override",       test_envelope_override },
        { "sensor stale",            test_sensor_stale },
        { "rate limit",              test_rate_limit },
        { "nn C == numpy",           test_nn_matches_numpy },
        { "nn ego-motion behaviour", test_nn_behaviour },
        { "world model",             test_world },
        { "histogram",               test_histo },
    };
    for (size_t i = 0; i < sizeof tests / sizeof tests[0]; i++) {
        int before = failures;
        tests[i].fn();
        printf("%-26s %s\n", tests[i].name, failures == before ? "ok" : "FAILED");
    }
    printf("\n%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
