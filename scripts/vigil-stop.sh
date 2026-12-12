#!/bin/sh
# Copyright (c) 2026 Chirag Aggarwal
# SPDX-License-Identifier: Apache-2.0
# Stop Vigil. The supervisor goes first; motord's own watchdog then brakes
# the motor within 50 ms, and motord brakes again on its way out.
slay -f vigil-dash vigild perceptiond 2>/dev/null
sleep 1
slay -f sonard motord 2>/dev/null
echo "Vigil stopped."
