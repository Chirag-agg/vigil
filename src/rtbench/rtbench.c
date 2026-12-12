/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * rtbench - portable periodic-wake-up latency benchmark (cyclictest-style).
 *
 * Pure POSIX: the *same source* builds for QNX 8.0 (qcc) and Linux (gcc),
 * so the two kernels can be compared on the same board under the same load.
 *
 *   rtbench [-p prio] [-i interval_us] [-d seconds] [-l load_threads]
 *           [-L load_prio] [-n label] [-o hist.csv]
 *
 * A SCHED_FIFO thread sleeps until absolute deadlines (clock_nanosleep,
 * TIMER_ABSTIME) and records how late it actually woke up. Optional load
 * threads run busy memcpy loops on every core (at SCHED_FIFO load_prio, or
 * SCHED_OTHER if load_prio is 0).
 */
#define _GNU_SOURCE
#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/utsname.h>
#include <time.h>
#include <unistd.h>

#define BINS 10000                      /* 1 us bins up to 10 ms */

static uint64_t g_hist[BINS + 1];
static volatile int g_run = 1;

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static const char *set_prio(int prio)
{
    struct sched_param sp;
    memset(&sp, 0, sizeof sp);
    if (prio <= 0) return "SCHED_OTHER";
    sp.sched_priority = prio;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        return "SCHED_OTHER (no permission for SCHED_FIFO)";
    }
    return "SCHED_FIFO";
}

static void *load_thread(void *arg)
{
    set_prio(*(int *)arg);
    size_t n = 1 << 20;
    char *a = malloc(n), *b = malloc(n);
    if (!a || !b) return NULL;
    memset(b, 1, n);
    while (g_run) {
        memcpy(a, b, n);
        b[a[0] % n] ^= 1;
    }
    free(a); free(b);
    return NULL;
}

static uint64_t percentile(uint64_t total, double p)
{
    uint64_t want = (uint64_t)((double)total * p), acc = 0;
    for (int i = 0; i <= BINS; i++) {
        acc += g_hist[i];
        if (acc > want) return (uint64_t)i;
    }
    return BINS;
}

int main(int argc, char **argv)
{
    int prio = 60, interval_us = 1000, secs = 60, nload = 0, load_prio = 0, opt;
    const char *label = "rtbench", *out = NULL;
    while ((opt = getopt(argc, argv, "p:i:d:l:L:n:o:h")) != -1) {
        switch (opt) {
        case 'p': prio = atoi(optarg); break;
        case 'i': interval_us = atoi(optarg); break;
        case 'd': secs = atoi(optarg); break;
        case 'l': nload = atoi(optarg); break;
        case 'L': load_prio = atoi(optarg); break;
        case 'n': label = optarg; break;
        case 'o': out = optarg; break;
        default:
            fprintf(stderr, "usage: %s [-p prio] [-i interval_us] [-d secs] [-l load_threads|-1=all cpus]"
                            " [-L load_prio] [-n label] [-o hist.csv]\n", argv[0]);
            return opt == 'h' ? 0 : 2;
        }
    }
    if (nload < 0) nload = (int)sysconf(_SC_NPROCESSORS_ONLN);
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        fprintf(stderr, "rtbench: mlockall: %s (continuing)\n", strerror(errno));
    }

    pthread_t lt[256];
    if (nload > 256) nload = 256;
    for (int i = 0; i < nload; i++) pthread_create(&lt[i], NULL, load_thread, &load_prio);

    const char *policy = set_prio(prio);
    struct utsname un;
    uname(&un);
    printf("rtbench: %s on %s %s (%s), %s prio %d, period %d us, %d s, %d load threads (prio %d)\n",
           label, un.sysname, un.release, un.machine, policy, prio, interval_us, secs, nload, load_prio);
    fflush(stdout);

    uint64_t period = (uint64_t)interval_us * 1000ull;
    uint64_t end = now_ns() + (uint64_t)secs * 1000000000ull;
    uint64_t n = 0, sum = 0, max = 0, min = UINT64_MAX;
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);
    for (;;) {
        next.tv_nsec += (long)period;
        while (next.tv_nsec >= 1000000000L) { next.tv_nsec -= 1000000000L; next.tv_sec++; }
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL) == EINTR) { }
        uint64_t t = now_ns();
        uint64_t want = (uint64_t)next.tv_sec * 1000000000ull + (uint64_t)next.tv_nsec;
        uint64_t lat = t > want ? t - want : 0;
        uint64_t us = lat / 1000ull;
        g_hist[us > BINS ? BINS : us]++;
        n++;
        sum += lat;
        if (lat > max) max = lat;
        if (lat < min) min = lat;
        if (t >= end) break;
    }
    g_run = 0;
    for (int i = 0; i < nload; i++) pthread_join(lt[i], NULL);

    double avg = n ? (double)sum / (double)n / 1000.0 : 0.0;
    uint64_t p99 = percentile(n, 0.99), p999 = percentile(n, 0.999), p99999 = percentile(n, 0.99999);
    printf("samples %llu  min %.2f us  avg %.2f us  p99 %llu us  p99.9 %llu us  p99.999 %llu us  max %.2f us\n",
           (unsigned long long)n, (double)min / 1000.0, avg, (unsigned long long)p99,
           (unsigned long long)p999, (unsigned long long)p99999, (double)max / 1000.0);

    if (out) {
        FILE *f = fopen(out, "w");
        if (!f) { perror(out); return 1; }
        fprintf(f, "# label=%s\n# os=%s %s %s\n# policy=%s prio=%d period_us=%d secs=%d load_threads=%d load_prio=%d\n",
                label, un.sysname, un.release, un.machine, policy, prio, interval_us, secs, nload, load_prio);
        fprintf(f, "# samples=%llu min_us=%.3f avg_us=%.3f p99_us=%llu p999_us=%llu p99999_us=%llu max_us=%.3f\n",
                (unsigned long long)n, (double)min / 1000.0, avg, (unsigned long long)p99,
                (unsigned long long)p999, (unsigned long long)p99999, (double)max / 1000.0);
        fprintf(f, "latency_us,count\n");
        for (int i = 0; i <= BINS; i++) if (g_hist[i]) fprintf(f, "%d,%llu\n", i, (unsigned long long)g_hist[i]);
        fclose(f);
        printf("histogram written to %s\n", out);
    }
    return 0;
}
