/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * perceptiond - the AI. Deliberately *not* trusted.
 *
 * 20 times a second: read the range sensor, run the neural network,
 * turn class probabilities into a speed, and *propose* it to vigild with
 * MsgSend(). The robot's own speed, read from /dev/vigil/motor0, is the
 * network's ego-motion input.
 *
 * It runs at a low priority, and after start-up it locks itself out of the
 * abilities it does not need (spawning, hardware I/O, physical memory,
 * raising its priority, ...) with procmgr_ability(), so a crashed,
 * hung or compromised model cannot take the rest of the robot down with it.
 *
 * For demos it accepts fault-injection messages on /dev/name/local/
 * vigil-perception: crash, hang, garbage, slow, blind.
 */
#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/procmgr.h>
#include "vigil/nn.h"
#include "vigil/qnx_util.h"
#include "vigil/safety.h"

typedef union {
    vigil_hdr_t      hdr;
    struct _pulse    pulse;
    perc_fault_msg_t fault;
    char             raw[128];
} perc_msg_t;

static uint32_t g_boot_id, g_seq;
static volatile uint32_t g_fault = VF_NONE;
static int g_sandboxed;
static int g_vigil_coid = -1, g_sonar_fd = -1, g_motor_fd = -1;
static float g_window[VIGIL_NN_WINDOW];
static float g_applied;          /* motor feedback (ego-motion NN input) */
static int g_extra = 0;          /* -x: extra inferences per frame (CPU load knob) */

static void burn_ms(unsigned ms)
{
    uint64_t end = vigil_now_ns() + (uint64_t)ms * 1000000ull;
    while (vigil_now_ns() < end) { }
}

/* Deny-and-lock abilities the AI never needs once it is running. */
static void sandbox(void)
{
#ifndef VIGIL_NO_SANDBOX
    const unsigned how = PROCMGR_ADN_ROOT | PROCMGR_ADN_NONROOT |
                         PROCMGR_AOP_DENY | PROCMGR_AOP_LOCK;
    const unsigned aids[] = {
        PROCMGR_AID_SPAWN, PROCMGR_AID_FORK, PROCMGR_AID_IO,
        PROCMGR_AID_INTERRUPT, PROCMGR_AID_MEM_PHYS, PROCMGR_AID_PATHSPACE,
        PROCMGR_AID_SETUID, PROCMGR_AID_PRIORITY
    };
    for (unsigned i = 0; i < sizeof aids / sizeof aids[0]; i++) {
        int rc = procmgr_ability(0, how | aids[i], PROCMGR_AID_EOL);
        if (rc == EOK) g_sandboxed++;
        else vigil_log("procmgr_ability(%u): %s", aids[i], strerror(rc));
    }
    vigil_log("sandbox: %d abilities denied and locked", g_sandboxed);
#else
    vigil_log("sandbox: disabled at build time");
#endif
}

static void connect_peers(void)
{
    if (g_sonar_fd == -1) g_sonar_fd = open(VIGIL_SONAR_PATH, O_RDONLY);
    if (g_motor_fd == -1) g_motor_fd = open(VIGIL_MOTOR_PATH, O_RDONLY);
    if (g_vigil_coid == -1) {
        g_vigil_coid = name_open(VIGIL_NAME, 0);
        if (g_vigil_coid != -1) vigil_log("connected to vigild");
    }
}

static void frame(void)
{
    uint32_t fault = g_fault;
    if (fault == VF_HANG) {
        vigil_log("FAULT hang: spinning forever at my own priority");
        for (;;) { }                               /* stuck model */
    }
    connect_peers();
    if (g_sonar_fd == -1 || g_vigil_coid == -1) return;

    vigil_sonar_reading_t rd;
    if (devctl(g_sonar_fd, DCMD_VIGIL_SONAR_GET, &rd, sizeof rd, NULL) != EOK) {
        close(g_sonar_fd);
        g_sonar_fd = -1;
        return;
    }
    float d = rd.valid ? rd.distance_m : g_window[VIGIL_NN_WINDOW - 1];
    memmove(g_window, g_window + 1, sizeof(float) * (VIGIL_NN_WINDOW - 1));
    g_window[VIGIL_NN_WINDOW - 1] = d;
    uint64_t t_data = rd.valid ? rd.t_sample_ns : vigil_now_ns();

    /* Ego-motion input: the speed the wheels actually have (read-only). */
    if (g_motor_fd != -1) {
        vigil_motor_state_t ms;
        if (devctl(g_motor_fd, DCMD_VIGIL_MOTOR_GET, &ms, sizeof ms, NULL) == EOK) {
            g_applied = ms.applied;
        } else {
            close(g_motor_fd);
            g_motor_fd = -1;
        }
    }

    uint64_t t0 = vigil_now_ns();
    float in[VIGIL_NN_INPUTS], probs[VIGIL_CLS_COUNT];
    vigil_nn_features(g_window, g_applied, in);
    int cls = vigil_nn_forward(in, probs);
    for (int i = 0; i < g_extra; i++) vigil_nn_forward(in, probs);
    float speed = vigil_policy_speed(probs, d);
    if (fault == VF_SLOW) burn_ms(200);            /* 4x the frame budget */
    float infer_us = (float)(vigil_now_ns() - t0) / 1000.0f;

    if (fault == VF_GARBAGE) {
        static const float junk[] = { NAN, 1.7f, 1.0f, -0.4f, INFINITY, 1.0f };
        speed = junk[g_seq % (sizeof junk / sizeof junk[0])];
    } else if (fault == VF_BLIND) {
        speed = 1.0f;                              /* ignores the obstacle */
        cls = VIGIL_CLS_CLEAR;
    }

    vigil_proposal_t p;
    memset(&p, 0, sizeof p);
    p.hdr.type = VIGIL_MSG_PROPOSAL;
    p.seq = ++g_seq;
    p.boot_id = g_boot_id;
    p.t_sensor_ns = t_data;
    p.t_sent_ns = vigil_now_ns();
    p.speed = speed;
    p.confidence = probs[cls];
    p.dist_m = d;
    p.infer_us = infer_us;
    memcpy(p.probs, probs, sizeof probs);
    p.cls = (uint8_t)cls;
    p.fault = (uint8_t)fault;

    vigil_proposal_reply_t r;
    if (MsgSend(g_vigil_coid, &p, sizeof p, &r, sizeof r) == -1) {
        vigil_log("MsgSend to vigild: %s", strerror(errno));
        name_close(g_vigil_coid);
        g_vigil_coid = -1;
        return;
    }
    if (g_motor_fd == -1) g_applied = r.applied_speed;   /* fallback */
    vigil_dbg("d=%.2f cls=%s p=[%.2f %.2f %.2f] ask=%.2f got=%.2f state=%s",
              d, vigil_class_name((unsigned)cls), probs[0], probs[1], probs[2],
              speed, r.final_speed, r.state == VS_NOMINAL ? "NOMINAL" : "override");
}

int main(int argc, char **argv)
{
    int prio = 10, opt, verbose = 0;
    unsigned rate_hz = 20;
    while ((opt = getopt(argc, argv, "P:x:vh")) != -1) {
        switch (opt) {
        case 'P': prio = atoi(optarg); break;
        case 'x': g_extra = atoi(optarg); break;
        case 'v': verbose = 1; break;
        default:
            fprintf(stderr, "usage: %s [-P prio] [-x extra_inferences] [-v]\n", argv[0]);
            return opt == 'h' ? 0 : 1;
        }
    }
    vigil_log_init("perceptiond", verbose);
    for (int i = 0; i < VIGIL_NN_WINDOW; i++) g_window[i] = 4.0f;
    g_boot_id = (uint32_t)(vigil_now_ns() ^ ((uint64_t)getpid() << 16)) | 1u;

    vigil_set_my_priority(SCHED_RR, prio);

    name_attach_t *att = name_attach(NULL, VIGIL_PERCEPTION_NAME, 0);
    if (!att) {
        vigil_log("name_attach(%s): %s", VIGIL_PERCEPTION_NAME, strerror(errno));
        return 1;
    }
    if (vigil_pulse_timer(att->chid, prio, VIGIL_PULSE_TICK, 1000000000ull / rate_hz) == -1) {
        return 1;
    }
    connect_peers();
    sandbox();
    vigil_log("running at %u Hz, priority %d, boot id %08x", rate_hz, prio, g_boot_id);

    for (;;) {
        perc_msg_t m;
        struct _msg_info info;
        rcvid_t rcvid = MsgReceive(att->chid, &m, sizeof m, &info);
        if (rcvid == -1) continue;
        if (rcvid == 0) {
            if (m.pulse.code == VIGIL_PULSE_TICK) {
                frame();
            } else if (m.pulse.code == _PULSE_CODE_DISCONNECT) {
                ConnectDetach(m.pulse.scoid);
            }
            continue;
        }
        if (m.hdr.type == _IO_CONNECT) { MsgReply(rcvid, EOK, NULL, 0); continue; }

        switch (m.hdr.type) {
        case PERC_MSG_FAULT: {
            uint32_t f = m.fault.fault;
            if (f >= VF_COUNT || f == VF_KILL) { MsgError(rcvid, EINVAL); break; }
            vigil_log("fault injection: %s", vigil_fault_name(f));
            g_fault = f;
            MsgReply(rcvid, EOK, NULL, 0);
            if (f == VF_CRASH) {
                volatile int *null_ptr = NULL;
                *null_ptr = 42;                    /* a real SIGSEGV */
            }
            break;
        }
        case PERC_MSG_INFO: {
            perc_info_reply_t r = { getpid(), g_boot_id, g_seq, g_fault, (uint32_t)g_sandboxed, 0 };
            MsgReply(rcvid, EOK, &r, sizeof r);
            break;
        }
        default:
            MsgError(rcvid, ENOSYS);
            break;
        }
    }
}
