/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * vigil/qnx_util.h - small helpers shared by the QNX processes.
 */
#ifndef VIGIL_QNX_UTIL_H
#define VIGIL_QNX_UTIL_H

#include <stdint.h>
#include <stdio.h>
#include <time.h>

/* devctl() command codes for the Vigil resource managers. */
#include <devctl.h>
#include "vigil/proto.h"

#define DCMD_VIGIL_MOTOR_SET   __DIOT(_DCMD_MISC, 0x56, vigil_motor_cmd_t)
#define DCMD_VIGIL_MOTOR_GET   __DIOF(_DCMD_MISC, 0x57, vigil_motor_state_t)
#define DCMD_VIGIL_SONAR_GET   __DIOF(_DCMD_MISC, 0x60, vigil_sonar_reading_t)
#define DCMD_VIGIL_SONAR_SPAWN __DIOT(_DCMD_MISC, 0x61, vigil_sonar_spawn_t)

/* Pulse codes used on our own channels (must be in _PULSE_CODE_MINAVAIL..MAXAVAIL). */
#define VIGIL_PULSE_TICK      (1)
#define VIGIL_PULSE_KICK      (2)

static inline uint64_t vigil_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

/* Set the calling thread's scheduling policy and priority. */
int  vigil_set_my_priority(int policy, int priority);

/* Create a periodic timer that delivers a pulse with `code` to channel `chid`.
 * Returns the timer id or -1. `prio` is the pulse priority. */
int  vigil_pulse_timer(int chid, int prio, int code, uint64_t period_ns);

/* Ask the kernel for a finer clock tick (needs privileges; best effort). */
void vigil_clock_period_us(unsigned us);

/* Logging with a monotonic timestamp and the process tag. */
void vigil_log_init(const char *tag, int verbose);
void vigil_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void vigil_dbg(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#endif /* VIGIL_QNX_UTIL_H */
