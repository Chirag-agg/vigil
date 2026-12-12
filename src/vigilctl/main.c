/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * vigilctl - command-line control, fault injection and load generation.
 *
 *   vigilctl status [-w]            supervisor status (watch with -w)
 *   vigilctl fault <kind>           crash | hang | garbage | slow | blind | escape | clear
 *   vigilctl kill                   SIGKILL the AI process
 *   vigilctl hog [-n N] [-p prio] [-t s]   CPU + memory load at a priority
 *   vigilctl obstacle [dist] [speed]       (simulator) someone steps out
 *   vigilctl bypass on|off          disable / enable the guardian (A/B demo)
 *   vigilctl deadline soft|hard <ms>
 *   vigilctl reset                  clear statistics
 */
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include "vigil/histo.h"
#include "vigil/qnx_util.h"
#include "vigil/safety.h"

static int open_vigil(void)
{
    int coid = name_open(VIGIL_NAME, 0);
    if (coid == -1) {
        fprintf(stderr, "vigilctl: cannot reach vigild (/dev/name/local/%s): %s\n",
                VIGIL_NAME, strerror(errno));
        exit(1);
    }
    return coid;
}

static int get_status(int coid, vigil_status_t *st)
{
    vigil_status_req_t rq = { { VIGIL_MSG_STATUS, 0 } };
    return MsgSend(coid, &rq, sizeof rq, st, sizeof *st) == -1 ? -1 : 0;
}

static void mark(int coid, unsigned fault)
{
    vigil_mark_msg_t m;
    memset(&m, 0, sizeof m);
    m.hdr.type = VIGIL_MSG_MARK;
    m.fault = fault;
    m.t_inject_ns = vigil_now_ns();
    MsgSend(coid, &m, sizeof m, NULL, 0);
}

static void print_status(const vigil_status_t *s)
{
    static const uint32_t bounds[VIGIL_HIST_BUCKETS] = VIGIL_HIST_BOUNDS_US;
    printf("state      %-11s reason %-16s guardian %s\n",
           vigil_state_name((vigil_state_t)s->state), vigil_reason_name((vigil_reason_t)s->reason),
           s->bypass ? "BYPASSED" : "engaged");
    printf("AI         pid %-6d restarts %-4u class %-9s conf %.2f  infer %.0f us  age %.0f ms  fault %s\n",
           s->perception_pid, s->perception_restarts, vigil_class_name(s->cls), s->confidence,
           s->infer_us, s->proposal_age_ms, vigil_fault_name(s->perception_fault));
    if (s->ai_period_us)
        printf("AI budget  %.1f ms per %.1f ms, then prio %d   now: %s prio %d   throttled %u  re-imposed %u\n",
               s->ai_budget_us / 1000.0, s->ai_period_us / 1000.0, s->ai_low_prio,
               s->ai_policy == SCHED_SPORADIC ? "sporadic" : s->ai_policy == SCHED_FIFO ? "FIFO" :
               s->ai_policy == SCHED_RR ? "RR" : "other", s->ai_prio, s->ai_throttled, s->ai_repairs);
    printf("speed      AI asks %.2f  envelope %.2f  motor gets %.2f   distance %.2f m\n",
           s->proposed_speed, s->envelope_speed, s->final_speed, s->distance_m);
    printf("loop       %u Hz prio %d  ticks %llu  jitter avg %.2f us max %.2f us  work max %.1f us  overruns %u\n",
           s->period_us ? 1000000u / s->period_us : 0, s->priority, (unsigned long long)s->ticks,
           s->jitter_avg_us, s->jitter_max_us, s->loop_work_max_us, s->overruns);
    printf("safety     safe-stops %u  interventions %u  rejected %u  proposals %u  motor errors %u\n",
           s->safe_stops, s->interventions, s->rejects, s->proposals, s->motor_errors);
    if (s->last_reaction_us > 0)
        printf("last fault %-8s detected in %.1f us, motor reacted in %.1f us\n",
               vigil_fault_name(s->last_fault), s->last_detect_us, s->last_reaction_us);
    printf("jitter histogram (us):");
    for (int i = 0; i < VIGIL_HIST_BUCKETS; i++) {
        if (i < VIGIL_HIST_BUCKETS - 1) printf(" <%u:%u", bounds[i], s->jitter_hist[i]);
        else printf(" >=%u:%u", bounds[i - 1], s->jitter_hist[i]);
    }
    printf("\n");
}

/* ---------------------------------------------------------------- hog -- */
static volatile int g_hog_run = 1;
static uint64_t g_hog_end;

static void *hog_thread(void *arg)
{
    int prio = *(int *)arg;
    vigil_set_my_priority(SCHED_FIFO, prio);
    static char a[1 << 20], b[1 << 20];
    uint64_t n = 0;
    while (g_hog_run && vigil_now_ns() < g_hog_end) {
        memcpy(a, b, sizeof a);        /* thrash the caches too */
        b[n++ % sizeof b] ^= 1;
    }
    return NULL;
}

static int cmd_hog(int argc, char **argv)
{
    int n = (int)sysconf(_SC_NPROCESSORS_ONLN), prio = 15, secs = 20, opt;
    if (n < 1) n = 4;
    optind = 1;
    while ((opt = getopt(argc, argv, "n:p:t:")) != -1) {
        if (opt == 'n') n = atoi(optarg);
        else if (opt == 'p') prio = atoi(optarg);
        else if (opt == 't') secs = atoi(optarg);
    }
    printf("hog: %d busy threads at SCHED_FIFO %d for %d s (Ctrl-C to stop)\n", n, prio, secs);
    printf("     anything below priority %d - the AI included - is starved;\n", prio);
    printf("     vigild (priority 60) keeps its 1 kHz loop.\n");
    fflush(stdout);
    g_hog_end = vigil_now_ns() + (uint64_t)secs * 1000000000ull;
    pthread_t th[64];
    if (n > 64) n = 64;
    for (int i = 0; i < n; i++) pthread_create(&th[i], NULL, hog_thread, &prio);
    for (int i = 0; i < n; i++) pthread_join(th[i], NULL);
    printf("hog: done\n");
    return 0;
}

static unsigned parse_fault(const char *s)
{
    for (unsigned f = 0; f < VF_COUNT; f++)
        if (strcmp(s, vigil_fault_name(f)) == 0) return f;
    if (strcmp(s, "clear") == 0) return VF_NONE;
    return VF_COUNT;
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr,
            "usage: vigilctl status [-w] | fault <crash|hang|garbage|slow|blind|escape|clear> | kill |\n"
            "                hog [-n threads] [-p prio] [-t secs] | obstacle [dist_m] [speed_mps] |\n"
            "                bypass on|off | deadline soft|hard <ms> | reset\n");
        return 2;
    }
    const char *cmd = argv[1];

    if (strcmp(cmd, "status") == 0) {
        int coid = open_vigil();
        int watch = argc > 2 && strcmp(argv[2], "-w") == 0;
        do {
            vigil_status_t st;
            if (get_status(coid, &st) == -1) { perror("MsgSend"); return 1; }
            if (watch) printf("\033[H\033[J");
            print_status(&st);
            fflush(stdout);
            if (watch) usleep(500000);
        } while (watch);
        return 0;
    }
    if (strcmp(cmd, "fault") == 0 && argc > 2) {
        unsigned f = parse_fault(argv[2]);
        if (f >= VF_COUNT || f == VF_KILL) { fprintf(stderr, "unknown fault %s\n", argv[2]); return 2; }
        int pc = name_open(VIGIL_PERCEPTION_NAME, 0);
        if (pc == -1) { perror("name_open(vigil-perception)"); return 1; }
        int vc = name_open(VIGIL_NAME, 0);
        if (vc != -1 && f != VF_NONE) mark(vc, f);
        perc_fault_msg_t m;
        memset(&m, 0, sizeof m);
        m.hdr.type = PERC_MSG_FAULT;
        m.fault = f;
        if (MsgSend(pc, &m, sizeof m, NULL, 0) == -1 && f != VF_CRASH) {
            perror("MsgSend(fault)");
            return 1;
        }
        printf("injected: %s\n", vigil_fault_name(f));
        if (vc != -1 && f != VF_NONE) {
            usleep(1500000);
            vigil_status_t st;
            if (get_status(vc, &st) == 0) print_status(&st);
        }
        return 0;
    }
    if (strcmp(cmd, "kill") == 0) {
        int vc = open_vigil();
        vigil_status_t st;
        if (get_status(vc, &st) == -1 || st.perception_pid <= 0) {
            fprintf(stderr, "no perceptiond connected\n");
            return 1;
        }
        mark(vc, VF_KILL);
        if (kill(st.perception_pid, SIGKILL) == -1) { perror("kill"); return 1; }
        printf("SIGKILL -> perceptiond pid %d\n", st.perception_pid);
        usleep(200000);
        if (get_status(vc, &st) == 0) print_status(&st);
        return 0;
    }
    if (strcmp(cmd, "hog") == 0) {
        return cmd_hog(argc - 1, argv + 1);
    }
    if (strcmp(cmd, "obstacle") == 0) {
        vigil_sonar_spawn_t sp = { argc > 2 ? (float)atof(argv[2]) : 1.2f,
                                   argc > 3 ? (float)atof(argv[3]) : 0.5f };
        int fd = open(VIGIL_SONAR_PATH, O_RDWR);
        if (fd == -1) { perror(VIGIL_SONAR_PATH); return 1; }
        int rc = devctl(fd, DCMD_VIGIL_SONAR_SPAWN, &sp, sizeof sp, NULL);
        if (rc != EOK) { fprintf(stderr, "spawn: %s\n", strerror(rc)); return 1; }
        printf("obstacle at %.2f m moving %.2f m/s toward the robot\n", sp.distance_m, sp.speed_mps);
        return 0;
    }
    if (strcmp(cmd, "bypass") == 0 && argc > 2) {
        int vc = open_vigil();
        vigil_config_msg_t m = { { VIGIL_MSG_CONFIG, 0 }, VCFG_BYPASS,
                                 strcmp(argv[2], "on") == 0 ? 1.0f : 0.0f };
        if (MsgSend(vc, &m, sizeof m, NULL, 0) == -1) { perror("MsgSend"); return 1; }
        printf("guardian %s\n", m.value != 0.0f ? "BYPASSED" : "engaged");
        return 0;
    }
    if (strcmp(cmd, "deadline") == 0 && argc > 3) {
        int vc = open_vigil();
        vigil_config_msg_t m = { { VIGIL_MSG_CONFIG, 0 },
                                 strcmp(argv[2], "hard") == 0 ? VCFG_HARD_DEADLINE_MS : VCFG_SOFT_DEADLINE_MS,
                                 (float)atof(argv[3]) };
        if (MsgSend(vc, &m, sizeof m, NULL, 0) == -1) { perror("MsgSend"); return 1; }
        return 0;
    }
    if (strcmp(cmd, "reset") == 0) {
        int vc = open_vigil();
        vigil_hdr_t h = { VIGIL_MSG_RESET_STATS, 0 };
        if (MsgSend(vc, &h, sizeof h, NULL, 0) == -1) { perror("MsgSend"); return 1; }
        return 0;
    }
    fprintf(stderr, "vigilctl: unknown command '%s'\n", cmd);
    return 2;
}
