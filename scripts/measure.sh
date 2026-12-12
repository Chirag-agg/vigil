#!/bin/sh
# Copyright (c) 2026 Chirag Aggarwal
# SPDX-License-Identifier: Apache-2.0
#
# docs/RESULTS.md sections A and B in one go, on the QNX target, with
# Vigil already running (./vigil-start.sh). Run as root (kill needs it).
#   ./measure.sh [jitter-seconds] [fault-repeats]

SECS=${1:-120}
N=${2:-10}
LOG=${VIGIL_LOG:-/tmp/vigil}

echo "== A. vigild jitter, idle ($SECS s)"
./vigilctl reset; sleep "$SECS"; ./vigilctl status | grep -E "^loop|histogram"

echo "== A. vigild jitter, CPU hog on every core at priority 15 ($SECS s)"
./vigilctl reset; ./vigilctl hog -t "$SECS"; sleep 2
./vigilctl status | grep -E "^loop|histogram"

echo "== B. fault -> motor stop ($N x crash, $N x kill)"
i=0; while [ $i -lt "$N" ]; do ./vigilctl fault crash >/dev/null; sleep 5; i=$((i+1)); done
i=0; while [ $i -lt "$N" ]; do ./vigilctl kill >/dev/null; sleep 5; i=$((i+1)); done
./vigilctl fault garbage >/dev/null; sleep 3; ./vigilctl fault clear >/dev/null; sleep 4
./vigilctl fault hang >/dev/null; sleep 6
grep "fault '" "$LOG/vigild.log" | tail -$((2 * N + 2))
./vigilctl status | head -1
