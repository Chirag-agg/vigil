#!/bin/sh
# Copyright (c) 2026 Chirag Aggarwal
# SPDX-License-Identifier: Apache-2.0
#
# What the AI's CPU budget protects. Pins a SCHED_FIFO priority-5 rtbench
# (a stand-in for any lower-priority real-time work) to every CPU, then makes
# the AI misbehave N times. Run as root with Vigil already started, once with
# the budget (default) and once without (VIGILD_ARGS="-b 0" ./vigil-start.sh).
#
#   ./budget_ab.sh <label> [hang|escape] [repeats]
#
# Writes victim_<label>_cpu<N>.csv and prints each victim's latency summary.

LABEL=${1:?label}
FAULT=${2:-hang}
N=${3:-3}
CPUS=$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 2)
SECS=$((N * 3 + 3))

c=0
while [ "$c" -lt "$CPUS" ]; do
    on -C "$c" ./rtbench -p 5 -i 1000 -d "$SECS" -n "$LABEL victim cpu$c" \
        -o "victim_${LABEL}_cpu$c.csv" > "victim_${LABEL}_cpu$c.txt" 2>&1 &
    c=$((c + 1))
done
sleep 1
i=0
while [ "$i" -lt "$N" ]; do
    ./vigilctl fault "$FAULT" > /dev/null
    sleep 1.5
    i=$((i + 1))
done
wait
cat victim_"${LABEL}"_cpu*.txt
./vigilctl status | sed -n 3p
