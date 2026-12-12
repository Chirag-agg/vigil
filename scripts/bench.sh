#!/bin/sh
# Copyright (c) 2026 Chirag Aggarwal
# SPDX-License-Identifier: Apache-2.0
#
# Periodic wake-up latency, idle and under full load, on this machine.
# Runs unchanged on QNX 8.0 and on Linux (build rtbench with `make host`).
#   ./bench.sh [seconds] [label-prefix]
# Copy the CSVs to your laptop and plot with tools/plot_latency.py.

SECS=${1:-60}
OS=$(uname -s)
NAME=${2:-$OS}
BIN=./rtbench
[ -x "$BIN" ] || BIN=./build/host/rtbench

echo "== idle"
$BIN -p 60 -i 1000 -d "$SECS" -n "$NAME idle" -o "rtbench_${OS}_idle.csv"
echo "== all cores busy at a lower real-time priority (SCHED_FIFO 50)"
$BIN -p 60 -i 1000 -d "$SECS" -l -1 -L 50 -n "$NAME + RT load" -o "rtbench_${OS}_rtload.csv"
echo "== all cores busy with normal (SCHED_OTHER) work"
$BIN -p 60 -i 1000 -d "$SECS" -l -1 -L 0 -n "$NAME + load" -o "rtbench_${OS}_load.csv"
ls -l rtbench_${OS}_*.csv
