#!/bin/sh
# Copyright (c) 2026 Chirag Aggarwal
# SPDX-License-Identifier: Apache-2.0
#
# Start Vigil on a QNX 8.0 target.
#   ./vigil-start.sh          simulator backends (no hardware needed; QEMU or Pi)
#   ./vigil-start.sh rpi      real DRV8833 motor + HC-SR04 sonar on a Raspberry Pi
#   VIGILD_ARGS="-b 0" ./vigil-start.sh   extra vigild options (here: no AI CPU budget)
#
# Start order matters: the resource managers first (waitfor blocks until
# their /dev entries exist), then the supervisor, which spawns the AI.

BACKEND=${1:-sim}
DIR=$(cd "$(dirname "$0")" && pwd)
LOG=${VIGIL_LOG:-/tmp/vigil}
cd "$DIR" || exit 1
mkdir -p "$LOG"

if [ "$(id -u)" != "0" ]; then
    echo "Resource managers need root. Run:  su -c '$DIR/vigil-start.sh $BACKEND'"
    exit 1
fi

./motord -b "$BACKEND" > "$LOG/motord.log" 2>&1 &
./sonard -b "$BACKEND" > "$LOG/sonard.log" 2>&1 &
if ! waitfor /dev/vigil/motor0 5 || ! waitfor /dev/vigil/sonar0 5; then
    echo "motord/sonard did not come up - see $LOG/*.log"
    exit 1
fi

./vigild -p ./perceptiond $VIGILD_ARGS > "$LOG/vigild.log" 2>&1 &
if ! waitfor /dev/name/local/vigil 5; then
    echo "vigild did not come up - see $LOG/vigild.log"
    exit 1
fi

./vigil-dash -p 8080 > "$LOG/dash.log" 2>&1 &

IP=$(ifconfig 2>/dev/null | awk '/inet / && $2 != "127.0.0.1" { print $2; exit }')
echo
echo "Vigil is running ($BACKEND backends). Logs in $LOG"
echo "  dashboard:  http://${IP:-<target-ip>}:8080/"
echo "  status:     ./vigilctl status -w"
echo "  break it:   ./vigilctl fault crash | hang | garbage | slow | blind ; ./vigilctl kill"
echo "  load it:    ./vigilctl hog -t 20"
echo "  devices:    cat /dev/vigil/motor0 /dev/vigil/sonar0"
