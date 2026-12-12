/*
 * Copyright (c) 2026 Chirag Aggarwal
 * SPDX-License-Identifier: Apache-2.0
 *
 * Codelab worker: sends a heartbeat to the supervisor every 20 ms and,
 * to make the point, crashes after N heartbeats.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>

#define NAME          "codelab-supervisor"
#define MSG_HEARTBEAT 0x7701

typedef struct { uint16_t type, subtype; uint32_t seq; } heartbeat_t;

int main(int argc, char **argv)
{
    int crash_after = argc > 1 ? atoi(argv[1]) : 100;
    int coid = name_open(NAME, 0);
    if (coid == -1) {
        perror("name_open");
        return 1;
    }
    for (uint32_t seq = 1;; seq++) {
        heartbeat_t hb = { MSG_HEARTBEAT, 0, seq };
        if (MsgSend(coid, &hb, sizeof hb, NULL, 0) == -1) {
            perror("MsgSend");
            return 1;
        }
        if (crash_after > 0 && (int)seq == crash_after) {
            printf("worker %d: crashing now\n", getpid());
            fflush(stdout);
            volatile int *p = NULL;
            *p = 1;                                      /* SIGSEGV */
        }
        usleep(20000);
    }
}
