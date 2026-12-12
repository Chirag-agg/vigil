/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * Codelab: a self-healing watchdog with QNX message passing.
 * supervisor: names a channel, watches heartbeats from a worker process,
 * notices instantly when the worker dies and starts a new one.
 */
#include <errno.h>
#include <spawn.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>
#include <sys/wait.h>

#define NAME          "codelab-supervisor"
#define MSG_HEARTBEAT 0x7701          /* private messages live above _IO_MAX */
#define PULSE_TICK    1
#define DEADLINE_NS   (100ull * 1000000ull)

typedef struct { uint16_t type, subtype; uint32_t seq; } heartbeat_t;

typedef union {
    uint16_t      type;               /* first field of every message */
    struct _pulse pulse;
    heartbeat_t   hb;
} sup_msg_t;

extern char **environ;

static uint64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

static pid_t start_worker(const char *path, const char *crash_after)
{
    char *const argv[] = { (char *)path, (char *)crash_after, NULL };
    pid_t pid;
    int rc = posix_spawn(&pid, path, NULL, NULL, argv, environ);
    if (rc != 0) {
        fprintf(stderr, "posix_spawn: %s\n", strerror(rc));
        exit(1);
    }
    printf("supervisor: started worker pid %d\n", pid);
    return pid;
}

int main(int argc, char **argv)
{
    const char *worker = argc > 1 ? argv[1] : "./worker";
    const char *crash_after = argc > 2 ? argv[2] : "100";

    /* 1. A channel that reports client disconnects, published by name. */
    int chid = ChannelCreate(_NTO_CHF_DISCONNECT);
    dispatch_t *dpp = dispatch_create_channel(chid, 0);
    name_attach_t *att = name_attach(dpp, NAME, 0);
    if (chid == -1 || att == NULL) {
        perror("channel/name_attach");
        return 1;
    }

    /* 2. A 10 ms timer that delivers a pulse to that same channel. */
    int self = ConnectAttach(0, 0, chid, _NTO_SIDE_CHANNEL, 0);
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, self, SIGEV_PULSE_PRIO_INHERIT, PULSE_TICK, 0);
    timer_t tid;
    struct itimerspec its = { { 0, 10000000 }, { 0, 10000000 } };
    if (timer_create(CLOCK_MONOTONIC, &ev, &tid) == -1 || timer_settime(tid, 0, &its, NULL) == -1) {
        perror("timer");
        return 1;
    }

    pid_t pid = start_worker(worker, crash_after);
    int worker_scoid = -1;
    uint64_t last_beat = now_ns();
    int late_reported = 0;

    /* 3. One loop handles everything: messages, timer pulses, kernel pulses. */
    for (;;) {
        sup_msg_t msg;
        struct _msg_info info;
        rcvid_t rcvid = MsgReceive(chid, &msg, sizeof msg, &info);
        if (rcvid == -1) continue;

        if (rcvid == 0) {                                   /* a pulse */
            if (msg.pulse.code == PULSE_TICK) {
                if (!late_reported && now_ns() - last_beat > DEADLINE_NS) {
                    printf("supervisor: worker missed its deadline (%.0f ms)\n",
                           (double)(now_ns() - last_beat) / 1e6);
                    late_reported = 1;
                }
            } else if (msg.pulse.code == _PULSE_CODE_DISCONNECT) {
                uint64_t t = now_ns();
                if (msg.pulse.scoid == worker_scoid) {
                    printf("supervisor: kernel says worker is gone "
                           "(%.0f us after its last heartbeat) - restarting\n",
                           (double)(t - last_beat) / 1e3);
                    waitpid(pid, NULL, 0);                  /* reap it */
                    pid = start_worker(worker, crash_after);
                    worker_scoid = -1;
                    last_beat = now_ns();
                    late_reported = 0;
                }
                ConnectDetach(msg.pulse.scoid);
            }
            continue;
        }

        if (msg.type == _IO_CONNECT) {                      /* name_open() */
            MsgReply(rcvid, EOK, NULL, 0);
            continue;
        }
        if (msg.type == MSG_HEARTBEAT) {
            worker_scoid = info.scoid;
            last_beat = now_ns();
            late_reported = 0;
            MsgReply(rcvid, EOK, NULL, 0);
            continue;
        }
        MsgError(rcvid, ENOSYS);
    }
}
