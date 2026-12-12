#!/usr/bin/env python3
# Copyright (c) 2026 Chirag Aggarwal
# SPDX-License-Identifier: Apache-2.0
"""Embed a file as a C byte array: embed.py <in> <out.h> <symbol>"""
import sys

src, dst, sym = sys.argv[1:4]
data = open(src, "rb").read()
with open(dst, "w") as f:
    f.write(f"/* Generated from {src} by tools/embed.py - do not edit. */\n")
    f.write(f"static const unsigned char {sym}[] = {{\n")
    for i in range(0, len(data), 16):
        f.write("  " + ", ".join(f"0x{b:02x}" for b in data[i:i + 16]) + ",\n")
    f.write("};\n")
    f.write(f"static const unsigned int {sym}_len = {len(data)}u;\n")
