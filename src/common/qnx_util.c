/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 */
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <string.h>
#include <sys/neutrino.h>
#include "vigil/qnx_util.h"

static const char *g_tag = "vigil";
static int g_verbose;

void vigil_log_init(const char *tag, int verbose)
{
    g_tag = tag;
    g_verbose = verbose;
}

static void vlog(const char *fmt, va_list ap)
{
    uint64_t t = vigil_now_ns();
    fprintf(stderr, "[%6llu.%03llu] %s: ", (unsigned long long)(t / 1000000000ull),
            (unsigned long long)((t / 1000000ull) % 1000ull), g_tag);
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
}

void vigil_log(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vlog(fmt, ap);
    va_end(ap);
}

void vigil_dbg(const char *fmt, ...)
{
    if (!g_verbose) return;
    va_list ap;
    va_start(ap, fmt);
    vlog(fmt, ap);
    va_end(ap);
}

int vigil_set_my_priority(int policy, int priority)
{
    struct sched_param sp;
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = priority;
    int rc = pthread_setschedparam(pthread_self(), policy, &sp);
    if (rc != EOK) {
        vigil_log("pthread_setschedparam(%d): %s", priority, strerror(rc));
        return -1;
    }
    return 0;
}

int vigil_pulse_timer(int chid, int prio, int code, uint64_t period_ns)
{
    /* A private connection to our own channel; the kernel delivers the
     * timer expiry as a pulse on it - no signals, no extra thread. */
    int coid = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    if (coid == -1) {
        vigil_log("ConnectAttach: %s", strerror(errno));
        return -1;
    }
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, coid, prio, code, 0);

    timer_t tid;
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1) {
        vigil_log("timer_create: %s", strerror(errno));
        return -1;
    }
    struct itimerspec its;
    memset(&its, 0, sizeof its);
    its.it_value.tv_sec = (time_t)(period_ns / 1000000000ull);
    its.it_value.tv_nsec = (long)(period_ns % 1000000000ull);
    its.it_interval = its.it_value;
    if (timer_settime(tid, 0, &its, NULL) == -1) {
        vigil_log("timer_settime: %s", strerror(errno));
        return -1;
    }
    return (int)tid;
}

void vigil_clock_period_us(unsigned us)
{
    if (us == 0) return;
    struct _clockperiod cur, want;
    memset(&want, 0, sizeof want);
    want.nsec = us * 1000u;
    if (ClockPeriod(CLOCK_REALTIME, NULL, &cur, 0) == 0 && cur.nsec <= want.nsec) {
        vigil_log("clock period already %lu us", (unsigned long)(cur.nsec / 1000u));
        return;
    }
    if (ClockPeriod(CLOCK_REALTIME, &want, NULL, 0) == -1) {
        vigil_log("ClockPeriod(%u us) failed: %s (continuing with default)", us, strerror(errno));
    } else {
        vigil_log("clock period set to %u us", us);
    }
}
