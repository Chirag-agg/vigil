#!/usr/bin/env python3
# Copyright (c) 2026 Chirag Aggarwal
# SPDX-License-Identifier: Apache-2.0
"""
Compare rtbench histograms (e.g. QNX 8.0 vs Linux on the same Raspberry Pi).

    python3 tools/plot_latency.py results/qnx_load.csv results/linux_load.csv \
        -o docs/img/latency.png -t "Pi 5, all cores loaded"

Writes a log-scale histogram PNG and prints a Markdown summary table.
"""
import argparse
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def load(path):
    meta, xs, ys = {}, [], []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line.startswith("#"):
                for tok in line[1:].split():
                    if "=" in tok:
                        k, v = tok.split("=", 1)
                        meta[k] = v
                if line.startswith("# os="):
                    meta["os"] = line[5:]
                if line.startswith("# label="):
                    meta["label"] = line[8:]
            elif line and line[0].isdigit():
                x, y = line.split(",")
                xs.append(int(x))
                ys.append(int(y))
    return meta, xs, ys


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    ap.add_argument("-o", "--out", default="latency.png")
    ap.add_argument("-t", "--title", default="Periodic wake-up latency (rtbench)")
    args = ap.parse_args()

    fig, ax = plt.subplots(figsize=(9, 4.8), dpi=130)
    rows = []
    for path in args.csv:
        meta, xs, ys = load(path)
        label = meta.get("label", path)
        ax.step([x + 0.5 for x in xs], ys, where="mid", linewidth=1.6,
                label=f"{label}  (max {float(meta.get('max_us', 0)):.0f} µs)")
        rows.append((label, meta))
    ax.set_xscale("symlog", linthresh=10)
    ax.set_yscale("log")
    ax.set_xlabel("wake-up latency (µs)")
    ax.set_ylabel("samples")
    ax.set_title(args.title)
    ax.grid(True, which="both", alpha=0.25)
    ax.legend()
    fig.tight_layout()
    fig.savefig(args.out)
    print(f"wrote {args.out}\n")
    print("| run | OS | policy | samples | avg (µs) | p99.9 (µs) | p99.999 (µs) | max (µs) |")
    print("|---|---|---|---:|---:|---:|---:|---:|")
    for label, m in rows:
        print(f"| {label} | {m.get('os', '?')} | {m.get('policy', '?')} | {m.get('samples', '?')} | "
              f"{float(m.get('avg_us', 0)):.1f} | {m.get('p999_us', '?')} | {m.get('p99999_us', '?')} | "
              f"{float(m.get('max_us', 0)):.0f} |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
