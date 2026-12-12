/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * vigild - the real-time safety supervisor.
 *
 * One SCHED_FIFO thread, one channel, one MsgReceive() loop. Everything
 * that can wake it is a message or a pulse:
 *
 *   timer pulse (1 kHz)        -> read the sensor, run the Simplex decision
 *                                 module, command the motor, record jitter
 *   VIGIL_MSG_PROPOSAL         <- the AI's speed proposal (20 Hz)
 *   _PULSE_CODE_DISCONNECT     <- the kernel: the AI process is gone
 *   VIGIL_MSG_STATUS/MARK/...  <- dashboard and CLI tools
 *
 * The channel is created with _NTO_CHF_FIXED_PRIORITY so a message from the
 * low-priority AI never drags the supervisor down to the AI's priority, and
 * with _NTO_CHF_DISCONNECT so the microkernel tells us - in the same tick -
 * when the AI process dies, instead of us discovering it by timeout.
 *
 * A second, low-priority thread spawns perceptiond and restarts it when it
 * exits. If the AI hangs, the control thread SIGKILLs it after --hang-kill
 * so it can be restarted.
 *
 * The AI is spawned under SCHED_SPORADIC: it may run at its normal priority
 * for a fixed CPU budget per replenishment period, after which the kernel
 * drops it to a low priority until the budget is replenished. The budget is
 * imposed from outside, by vigild. Ten times a second vigild reads the AI's
 * scheduling back with SchedGet(); if the AI has changed it (say, to
 * SCHED_FIFO), vigild puts the budget back with SchedSet().
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <spawn.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/dispatch.h>
#include <sys/mman.h>
#include <sys/neutrino.h>
#include <sys/wait.h>
#include "vigil/histo.h"
#include "vigil/qnx_util.h"
#include "vigil/safety.h"

_Static_assert(VIGIL_MSG_BASE > _IO_MAX, "private messages must be above _IO_MAX");

extern char **environ;

typedef union {
    vigil_hdr_t            hdr;
    struct _pulse          pulse;
    vigil_proposal_t       prop;
    vigil_mark_msg_t       mark;
    vigil_config_msg_t     cfg;
    vigil_status_req_t     sreq;
    char                   raw[256];
} vigil_msg_t;

/* ---------------------------------------------------------------- state -- */
static struct {
    int      chid;
    int      prio;
    uint64_t period_ns;
    uint64_t hang_kill_ns;
    int      motor_fd, sonar_fd;

    vigil_safety_t safety;
    vigil_output_t out;
    bool     bypass;
    float    bypass_cmd;

    /* the AI process as seen by the kernel */
    int      perc_scoid;
    int      perc_pid;
    bool     perc_killed;
    float    last_infer_us;
    float    last_conf;
    uint8_t  last_cls;
    uint8_t  perc_fault;

    /* motor command bookkeeping */
    float    sent_speed;
    int      sent_brake;
    uint64_t sent_ns;
    uint32_t motor_seq;

    /* timing */
    uint64_t t0_ns, prev_wake_ns;
    uint64_t ticks;
    double   jitter_sum_us;
    float    jitter_max_us, work_max_us;
    uint32_t overruns, interventions, proposals, motor_errors;
    bool     was_intervening;
    uint32_t hist[VIGIL_HIST_BUCKETS];
    vigil_sensor_t sensor;

    /* fault -> reaction measurement */
    uint64_t mark_ns;
    uint32_t mark_fault;
    uint64_t detect_ns;
    float    last_detect_us, last_reaction_us;
    uint8_t  last_fault;
} V;

static _Atomic int g_child_pid;
static _Atomic uint32_t g_restarts;
static const char *g_perc_path = "./perceptiond";
static int g_perc_prio = 10;

/* The AI's CPU budget: g_ai_budget_us per g_ai_period_us at g_perc_prio,
 * otherwise g_ai_low_prio. A budget of 0 disables it (plain SCHED_RR). */
static unsigned g_ai_budget_us = 10000, g_ai_period_us = 50000;
static int g_ai_low_prio = 2;
static struct {
    int32_t  policy, prio;
    uint32_t throttled, repairs;
} AI;

static void ai_sched_param(struct sched_param *sp)
{
    memset(sp, 0, sizeof *sp);
    sp->sched_priority = g_perc_prio;
    sp->sched_ss_low_priority = g_ai_low_prio;
    sp->sched_ss_max_repl = 8;
    sp->sched_ss_repl_period.tv_sec = g_ai_period_us / 1000000u;
    sp->sched_ss_repl_period.tv_nsec = (long)(g_ai_period_us % 1000000u) * 1000L;
    sp->sched_ss_init_budget.tv_sec = g_ai_budget_us / 1000000u;
    sp->sched_ss_init_budget.tv_nsec = (long)(g_ai_budget_us % 1000000u) * 1000L;
}

/* Called at 10 Hz from the control loop: observe the AI's threads and put
 * the budget back on any thread that has escaped it. */
static void watch_ai_sched(void)
{
    int pid = atomic_load(&g_child_pid);
    if (pid <= 0) return;
    for (int tid = 1; tid <= 8; tid++) {
        struct sched_param sp;
        int pol = SchedGet(pid, tid, &sp);
        if (pol == -1) {
            if (tid == 1) return;            /* process gone */
            continue;                        /* no such thread */
        }
        if (tid == 1) {
            AI.policy = pol;
            AI.prio = sp.sched_curpriority;
            if (g_ai_budget_us && pol == SCHED_SPORADIC && sp.sched_curpriority == g_ai_low_prio)
                AI.throttled++;
        }
        if (g_ai_budget_us && pol != SCHED_SPORADIC) {
            struct sched_param want;
            ai_sched_param(&want);
            if (SchedSet(pid, tid, SCHED_SPORADIC, &want) == -1) {
                vigil_log("SchedSet(perceptiond %d/%d): %s", pid, tid, strerror(errno));
            } else {
                AI.repairs++;
                vigil_log("perceptiond pid %d thread %d left its CPU budget (policy %d, prio %d)"
                          " -> SCHED_SPORADIC re-imposed", pid, tid, pol, sp.sched_curpriority);
            }
        }
    }
}

/* ------------------------------------------------------------- launcher -- */
static void *launcher_thread(void *arg)
{
    (void)arg;
    vigil_set_my_priority(SCHED_RR, 20);
    char prio[16];
    snprintf(prio, sizeof prio, "%d", g_perc_prio);
    char *const argv[] = { (char *)g_perc_path, "-P", prio, NULL };

    posix_spawnattr_t attr;
    posix_spawnattr_init(&attr);
    if (g_ai_budget_us) {
        struct sched_param sp;
        ai_sched_param(&sp);
        posix_spawnattr_setschedpolicy(&attr, SCHED_SPORADIC);
        posix_spawnattr_setschedparam(&attr, &sp);
        posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETSCHEDULER | POSIX_SPAWN_SETSCHEDPARAM);
        vigil_log("launcher: AI CPU budget %u us per %u us at priority %d, then priority %d",
                  g_ai_budget_us, g_ai_period_us, g_perc_prio, g_ai_low_prio);
    }

    for (;;) {
        pid_t pid;
        int rc = posix_spawn(&pid, g_perc_path, NULL, &attr, argv, environ);
        if (rc != 0) {
            vigil_log("launcher: spawn %s failed: %s (retrying)", g_perc_path, strerror(rc));
            sleep(1);
            continue;
        }
        atomic_store(&g_child_pid, pid);
        vigil_log("launcher: perceptiond started, pid %d", pid);
        int status = 0;
        while (waitpid(pid, &status, 0) == -1 && errno == EINTR) { }
        atomic_store(&g_child_pid, 0);
        if (WIFSIGNALED(status)) {
            vigil_log("launcher: perceptiond pid %d killed by signal %d", pid, WTERMSIG(status));
        } else {
            vigil_log("launcher: perceptiond pid %d exited %d", pid, WEXITSTATUS(status));
        }
        atomic_fetch_add(&g_restarts, 1);
        struct timespec backoff = { 0, 300 * 1000000 };
        nanosleep(&backoff, NULL);
    }
    return NULL;
}

/* ------------------------------------------------------------ helpers -- */
static void reopen_devices(void)
{
    if (V.motor_fd == -1) {
        V.motor_fd = open(VIGIL_MOTOR_PATH, O_RDWR);
        if (V.motor_fd != -1) vigil_log("connected to %s", VIGIL_MOTOR_PATH);
    }
    if (V.sonar_fd == -1) {
        V.sonar_fd = open(VIGIL_SONAR_PATH, O_RDONLY);
        if (V.sonar_fd != -1) vigil_log("connected to %s", VIGIL_SONAR_PATH);
    }
}

static void read_sensor(void)
{
    if (V.sonar_fd == -1) { V.sensor.valid = false; return; }
    vigil_sonar_reading_t r;
    int rc = devctl(V.sonar_fd, DCMD_VIGIL_SONAR_GET, &r, sizeof r, NULL);
    if (rc != EOK) {
        vigil_log("sonar devctl: %s", strerror(rc));
        close(V.sonar_fd);
        V.sonar_fd = -1;
        V.sensor.valid = false;
        return;
    }
    V.sensor.valid = r.valid != 0;
    V.sensor.distance_m = r.distance_m;
    V.sensor.t_sample_ns = r.t_sample_ns;
}

/* Returns the time the motor acknowledged, or 0 if nothing was sent. */
static uint64_t command_motor(float speed, int brake, uint64_t now)
{
    bool changed = fabsf(speed - V.sent_speed) > 0.001f || brake != V.sent_brake;
    bool keepalive = now - V.sent_ns >= 10ull * 1000000ull;
    if (!changed && !keepalive) return 0;
    if (V.motor_fd == -1) return 0;

    vigil_motor_cmd_t cmd = { speed, (uint32_t)brake, ++V.motor_seq, 0 };
    int rc = devctl(V.motor_fd, DCMD_VIGIL_MOTOR_SET, &cmd, sizeof cmd, NULL);
    if (rc != EOK) {
        V.motor_errors++;
        vigil_log("motor devctl: %s", strerror(rc));
        close(V.motor_fd);
        V.motor_fd = -1;
        return 0;
    }
    V.sent_speed = speed;
    V.sent_brake = brake;
    V.sent_ns = now;
    return vigil_now_ns();       /* motord replies after applying it */
}

/* ------------------------------------------------------------ the tick -- */
static void on_tick(bool from_timer)
{
    uint64_t now = vigil_now_ns();

    if (from_timer) {
        /* Period jitter: |actual interval - nominal period|. Measured
         * between consecutive wake-ups so it is immune to drift between
         * the kernel timer grid and CLOCK_MONOTONIC. */
        if (V.prev_wake_ns != 0) {
            uint64_t interval = now - V.prev_wake_ns;
            int64_t dev = (int64_t)interval - (int64_t)V.period_ns;
            if (dev < 0) dev = -dev;
            float jit_us = (float)dev / 1000.0f;
            vigil_hist_add(V.hist, jit_us);
            V.jitter_sum_us += jit_us;
            if (jit_us > V.jitter_max_us) V.jitter_max_us = jit_us;
            if (interval >= 2 * V.period_ns) V.overruns++;
        }
        V.prev_wake_ns = now;
        V.ticks++;
    }

    if ((V.motor_fd == -1 || V.sonar_fd == -1) && V.ticks % 100 == 1) reopen_devices();
    if (from_timer && V.ticks % 100 == 50) watch_ai_sched();
    read_sensor();

    vigil_output_t o = vigil_safety_tick(&V.safety, &V.sensor, now);
    float speed = o.final_speed;
    int brake = o.brake;
    if (V.bypass) {
        speed = V.bypass_cmd;      /* the AI drives the motor directly */
        brake = 0;
        o.reason = VR_BYPASS;
    }
    V.out = o;
    if (o.intervened && !V.was_intervening) V.interventions++;
    V.was_intervening = o.intervened;

    /* Hung AI: still holding a connection but silent. Kill it so the
     * launcher can restart it. */
    uint64_t age = V.safety.have_proposal ? now - V.safety.proposal_rx_ns : 0;
    if (!V.perc_killed && V.perc_pid > 0 && V.safety.have_proposal && age > V.hang_kill_ns) {
        vigil_log("perceptiond pid %d silent for %.0f ms -> SIGKILL", V.perc_pid, (double)age / 1e6);
        kill(V.perc_pid, SIGKILL);
        V.perc_killed = true;
    }

    /* Fault-reaction timing: detection = first tick the supervisor
     * overrides the AI after a MARK; reaction = motor acknowledged it. */
    bool overriding = !V.bypass && (o.state != VS_NOMINAL || o.intervened);
    if (V.mark_ns && !V.detect_ns && overriding) V.detect_ns = now;

    uint64_t ack = command_motor(speed, brake, now);
    if (V.mark_ns && V.detect_ns && ack) {
        V.last_detect_us = (float)(V.detect_ns - V.mark_ns) / 1000.0f;
        V.last_reaction_us = (float)(ack - V.mark_ns) / 1000.0f;
        V.last_fault = (uint8_t)V.mark_fault;
        vigil_log("fault '%s': detected in %.1f us, motor stopped/limited in %.1f us (%s)",
                  vigil_fault_name(V.mark_fault), V.last_detect_us, V.last_reaction_us,
                  vigil_reason_name(o.reason));
        V.mark_ns = 0;
    } else if (V.mark_ns && now - V.mark_ns > 10ull * 1000000000ull) {
        V.mark_ns = 0;                                /* nothing happened */
    }

    if (from_timer) {
        float work = (float)(vigil_now_ns() - now) / 1000.0f;
        if (work > V.work_max_us) V.work_max_us = work;
    }

    static vigil_state_t last_state = VS_BOOT;
    if (o.state != last_state) {
        vigil_log("state %s -> %s (%s)", vigil_state_name(last_state),
                  vigil_state_name(o.state), vigil_reason_name(V.safety.reason));
        last_state = o.state;
    }
}

/* ----------------------------------------------------------- messages -- */
static void fill_status(vigil_status_t *st)
{
    memset(st, 0, sizeof *st);
    uint64_t now = vigil_now_ns();
    st->state = (uint8_t)V.out.state;
    st->reason = (uint8_t)V.out.reason;
    st->bypass = V.bypass;
    st->perception_alive = !V.safety.perception_dead && V.safety.have_proposal;
    st->cls = V.last_cls;
    st->last_fault = V.last_fault;
    st->perception_fault = V.perc_fault;
    st->perception_pid = V.perc_pid;
    st->perception_restarts = atomic_load(&g_restarts);
    st->period_us = (uint32_t)(V.period_ns / 1000u);
    st->priority = V.prio;
    st->proposed_speed = V.bypass ? V.bypass_cmd : V.out.proposal;
    st->final_speed = V.bypass ? V.bypass_cmd : V.out.final_speed;
    st->envelope_speed = V.out.envelope;
    st->distance_m = V.sensor.valid ? V.sensor.distance_m : -1.0f;
    st->confidence = V.last_conf;
    st->proposal_age_ms = V.safety.have_proposal
        ? (float)(now - V.safety.proposal_rx_ns) / 1e6f : -1.0f;
    st->infer_us = V.last_infer_us;
    st->soft_deadline_ms = (float)V.safety.cfg.soft_deadline_ns / 1e6f;
    st->hard_deadline_ms = (float)V.safety.cfg.hard_deadline_ns / 1e6f;
    st->jitter_max_us = V.jitter_max_us;
    st->jitter_avg_us = V.ticks ? (float)(V.jitter_sum_us / (double)V.ticks) : 0.0f;
    st->last_detect_us = V.last_detect_us;
    st->last_reaction_us = V.last_reaction_us;
    st->loop_work_max_us = V.work_max_us;
    st->ticks = V.ticks;
    st->uptime_ns = now - V.t0_ns;
    st->overruns = V.overruns;
    st->interventions = V.interventions;
    st->rejects = V.safety.rejects;
    st->safe_stops = V.safety.safe_stops;
    st->proposals = V.proposals;
    st->motor_errors = V.motor_errors;
    st->ai_budget_us = g_ai_budget_us;
    st->ai_period_us = g_ai_budget_us ? g_ai_period_us : 0;
    st->ai_policy = AI.policy;
    st->ai_prio = AI.prio;
    st->ai_low_prio = g_ai_low_prio;
    st->ai_throttled = AI.throttled;
    st->ai_repairs = AI.repairs;
    memcpy(st->jitter_hist, V.hist, sizeof V.hist);
}

static void reset_stats(void)
{
    V.ticks = 0;
    V.jitter_sum_us = 0;
    V.jitter_max_us = V.work_max_us = 0;
    V.overruns = V.interventions = V.motor_errors = 0;
    V.safety.rejects = V.safety.safe_stops = 0;
    memset(V.hist, 0, sizeof V.hist);
    V.last_detect_us = V.last_reaction_us = 0;
    AI.throttled = AI.repairs = 0;
}

static void handle_message(rcvid_t rcvid, vigil_msg_t *m, const struct _msg_info *info)
{
    uint64_t now = vigil_now_ns();
    switch (m->hdr.type) {
    case VIGIL_MSG_PROPOSAL: {
        V.proposals++;
        if (V.perc_scoid != info->scoid) {
            V.perc_scoid = info->scoid;            /* new AI instance */
            V.perc_pid = info->pid;
            V.perc_killed = false;
            vigil_log("perceptiond pid %d connected (scoid %d)", info->pid, info->scoid);
        }
        const vigil_proposal_t *p = &m->prop;
        bool ok = vigil_safety_on_proposal(&V.safety, p, now);
        if (isfinite(p->speed)) {
            V.bypass_cmd = p->speed < 0.0f ? 0.0f : (p->speed > 1.0f ? 1.0f : p->speed);
        }
        V.last_infer_us = p->infer_us;
        V.last_conf = isfinite(p->confidence) ? p->confidence : 0.0f;
        V.last_cls = p->cls;
        V.perc_fault = p->fault;

        vigil_proposal_reply_t r;
        memset(&r, 0, sizeof r);
        r.state = (uint8_t)V.out.state;
        r.reason = (uint8_t)V.out.reason;
        r.accepted = ok;
        r.final_speed = V.bypass ? V.bypass_cmd : V.out.final_speed;
        r.applied_speed = V.sent_brake ? 0.0f : V.sent_speed;
        MsgReply(rcvid, EOK, &r, sizeof r);
        break;
    }
    case VIGIL_MSG_STATUS: {
        vigil_status_t st;
        fill_status(&st);
        MsgReply(rcvid, EOK, &st, sizeof st);
        break;
    }
    case VIGIL_MSG_MARK:
        V.mark_ns = m->mark.t_inject_ns ? m->mark.t_inject_ns : now;
        V.mark_fault = m->mark.fault;
        V.detect_ns = 0;
        MsgReply(rcvid, EOK, NULL, 0);
        break;
    case VIGIL_MSG_CONFIG:
        switch (m->cfg.key) {
        case VCFG_BYPASS:
            V.bypass = m->cfg.value != 0.0f;
            vigil_log("guardian %s", V.bypass ? "BYPASSED (AI drives the motor directly)" : "ENGAGED");
            break;
        case VCFG_SOFT_DEADLINE_MS:
            if (m->cfg.value >= 10.0f && m->cfg.value < 5000.0f)
                V.safety.cfg.soft_deadline_ns = (uint64_t)(m->cfg.value * 1e6f);
            break;
        case VCFG_HARD_DEADLINE_MS:
            if (m->cfg.value >= 10.0f && m->cfg.value < 5000.0f)
                V.safety.cfg.hard_deadline_ns = (uint64_t)(m->cfg.value * 1e6f);
            break;
        default:
            MsgError(rcvid, EINVAL);
            return;
        }
        MsgReply(rcvid, EOK, NULL, 0);
        break;
    case VIGIL_MSG_RESET_STATS:
        reset_stats();
        MsgReply(rcvid, EOK, NULL, 0);
        break;
    default:
        MsgError(rcvid, ENOSYS);
        break;
    }
}

static void handle_pulse(const struct _pulse *p)
{
    switch (p->code) {
    case VIGIL_PULSE_TICK:
        on_tick(true);
        break;
    case _PULSE_CODE_DISCONNECT: {
        /* The kernel: every connection from some client process is gone. */
        int scoid = p->scoid;
        if (scoid == V.perc_scoid) {
            uint64_t now = vigil_now_ns();
            vigil_safety_on_perception_dead(&V.safety, now);
            vigil_log("kernel: perceptiond (pid %d) disconnected -> SAFE_STOP", V.perc_pid);
            V.perc_scoid = 0;
            V.perc_pid = 0;
            on_tick(false);                 /* act now, not at the next tick */
        }
        ConnectDetach(scoid);
        break;
    }
    default:
        break;
    }
}

static void usage(const char *argv0)
{
    fprintf(stderr,
        "usage: %s [options]\n"
        "  -p path   perceptiond to spawn and supervise ('-' = don't spawn) [./perceptiond]\n"
        "  -A prio   priority for the spawned perceptiond [10]\n"
        "  -b us     perceptiond CPU budget per period, SCHED_SPORADIC (0 = none) [10000]\n"
        "  -q us     budget replenishment period [50000]\n"
        "  -l prio   priority perceptiond drops to when its budget is spent [2]\n"
        "  -r us     control period in microseconds [1000]\n"
        "  -P prio   SCHED_FIFO priority of the control thread [60]\n"
        "  -c us     request this kernel clock period (best effort) [0 = leave]\n"
        "  -k ms     SIGKILL a silent (hung) perceptiond after this long [1500]\n"
        "  -B        start with the guardian bypassed (demo)\n"
        "  -v        verbose\n", argv0);
}

int main(int argc, char **argv)
{
    int opt, verbose = 0;
    unsigned clock_us = 0;
    V.prio = 60;
    V.period_ns = 1000000ull;
    V.hang_kill_ns = 1500ull * 1000000ull;
    V.motor_fd = V.sonar_fd = -1;

    while ((opt = getopt(argc, argv, "p:A:b:q:l:r:P:c:k:Bvh")) != -1) {
        switch (opt) {
        case 'p': g_perc_path = optarg; break;
        case 'A': g_perc_prio = atoi(optarg); break;
        case 'b': g_ai_budget_us = (unsigned)strtoul(optarg, NULL, 0); break;
        case 'q': g_ai_period_us = (unsigned)strtoul(optarg, NULL, 0); break;
        case 'l': g_ai_low_prio = atoi(optarg); break;
        case 'r': V.period_ns = strtoull(optarg, NULL, 0) * 1000ull; break;
        case 'P': V.prio = atoi(optarg); break;
        case 'c': clock_us = (unsigned)atoi(optarg); break;
        case 'k': V.hang_kill_ns = strtoull(optarg, NULL, 0) * 1000000ull; break;
        case 'B': V.bypass = true; break;
        case 'v': verbose = 1; break;
        default: usage(argv[0]); return opt == 'h' ? 0 : 1;
        }
    }
    vigil_log_init("vigild", verbose);
    if (V.period_ns < 100000ull) {
        vigil_log("period too short");
        return 1;
    }
    if (g_ai_budget_us && (g_ai_budget_us > g_ai_period_us || g_ai_low_prio < 1 ||
                           g_ai_low_prio >= g_perc_prio)) {
        vigil_log("bad AI budget: need budget <= period and 1 <= low prio < AI prio");
        return 1;
    }

    if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1) {
        vigil_log("mlockall: %s (continuing)", strerror(errno));
    }
    vigil_clock_period_us(clock_us);

    vigil_safety_cfg_t cfg;
    vigil_safety_default_cfg(&cfg);
    V.t0_ns = vigil_now_ns();
    vigil_safety_init(&V.safety, &cfg, V.t0_ns);
    V.out.state = VS_BOOT;

    /* Our own channel, with the flags we need, then publish its name. */
    V.chid = ChannelCreate(_NTO_CHF_FIXED_PRIORITY | _NTO_CHF_DISCONNECT);
    if (V.chid == -1) { vigil_log("ChannelCreate: %s", strerror(errno)); return 1; }
    dispatch_t *dpp = dispatch_create_channel(V.chid, 0);
    name_attach_t *att = dpp ? name_attach(dpp, VIGIL_NAME, 0) : NULL;
    if (!att) {
        vigil_log("name_attach(%s): %s (is another vigild running?)", VIGIL_NAME, strerror(errno));
        return 1;
    }

    /* Spawn and supervise the AI from a low-priority thread. */
    if (strcmp(g_perc_path, "-") != 0) {
        pthread_attr_t pa;
        pthread_attr_init(&pa);
        pthread_attr_setdetachstate(&pa, PTHREAD_CREATE_DETACHED);
        pthread_t th;
        pthread_create(&th, &pa, launcher_thread, NULL);
    }

    if (vigil_set_my_priority(SCHED_FIFO, V.prio) != 0) {
        vigil_log("warning: running without real-time priority");
    }
    reopen_devices();
    if (vigil_pulse_timer(V.chid, V.prio, VIGIL_PULSE_TICK, V.period_ns) == -1) return 1;
    vigil_log("supervising at %llu Hz, priority %d, /dev/name/local/%s",
              (unsigned long long)(1000000000ull / V.period_ns), V.prio, VIGIL_NAME);

    for (;;) {
        vigil_msg_t msg;
        struct _msg_info info;
        rcvid_t rcvid = MsgReceive(V.chid, &msg, sizeof msg, &info);
        if (rcvid == -1) {
            if (errno != EINTR) vigil_log("MsgReceive: %s", strerror(errno));
            continue;
        }
        if (rcvid == 0) {
            handle_pulse(&msg.pulse);
            continue;
        }
        if (msg.hdr.type == _IO_CONNECT) {          /* from name_open() */
            MsgReply(rcvid, EOK, NULL, 0);
            continue;
        }
        if (msg.hdr.type > _IO_BASE && msg.hdr.type <= _IO_MAX) {
            MsgError(rcvid, ENOSYS);
            continue;
        }
        handle_message(rcvid, &msg, &info);
    }
    return 0;
}
