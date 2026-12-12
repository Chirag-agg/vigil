#!/usr/bin/env python3
# Copyright (c) 2026 Chirag Aggarwal
# SPDX-License-Identifier: Apache-2.0
"""Plot results/closed_loop.json (from `make sim`) -> docs/img/closed_loop.png"""
import json
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

src = sys.argv[1] if len(sys.argv) > 1 else "results/closed_loop.json"
dst = sys.argv[2] if len(sys.argv) > 2 else "docs/img/closed_loop.png"
r = json.load(open(src))
runs = r["runs"]
faults = ["crash", "hang", "garbage", "slow", "blind"]
b = [runs["faults_bypass"]["collisions_by_fault"][f][0] for f in faults]
g = [runs["faults_guarded"]["collisions_by_fault"][f][0] for f in faults]
b.append(runs["faults_bypass"]["collisions"] - sum(b))
g.append(runs["faults_guarded"]["collisions"] - sum(g))
labels = faults + ["after\nfault"]

plt.rcParams.update({"font.size": 11})
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.2), dpi=140, gridspec_kw={"width_ratios": [2.3, 1]})
x = range(len(labels))
ax1.bar([i - 0.2 for i in x], b, 0.4, label="AI drives motor directly", color="#e5534b")
ax1.bar([i + 0.2 for i in x], g, 0.4, label="Vigil supervisor engaged", color="#3fb950")
for i, (bb, gg) in enumerate(zip(b, g)):
    ax1.text(i - 0.2, bb + 0.8, str(bb), ha="center", fontsize=9)
    ax1.text(i + 0.2, gg + 0.8, str(gg), ha="center", fontsize=9)
ax1.set_xticks(list(x))
ax1.set_xticklabels(labels)
ax1.set_ylabel("collisions")
h = r["hours_per_run"]
nf = runs["faults_guarded"]["faults"]
ax1.set_title(f"Collisions by injected AI fault ({h:.0f} h simulated, {nf:.0f} faults)")
ax1.legend(frameon=False, loc="upper right")
ax1.spines[["top", "right"]].set_visible(False)

names = ["no faults\nAI only", "no faults\n+ Vigil", "faults\nAI only", "faults\n+ Vigil"]
keys = ["no_faults_bypass", "no_faults_guarded", "faults_bypass", "faults_guarded"]
sp = [runs[k]["avg_speed_mps"] for k in keys]
ax2.bar(names, sp, color=["#8b949e", "#3fb950", "#e5534b", "#3fb950"])
for i, v in enumerate(sp):
    ax2.text(i, v + 0.005, f"{v:.3f}", ha="center", fontsize=9)
ax2.set_ylabel("average speed (m/s)")
ax2.set_title("Cost of safety: average speed")
ax2.spines[["top", "right"]].set_visible(False)
fig.text(0.01, 0.01, "Host simulation of the decision logic (same C code as the QNX build). "
         "Timing on QNX is measured separately on the target.", fontsize=8, color="#666")
fig.tight_layout(rect=(0, 0.03, 1, 1))
fig.savefig(dst)
print("wrote", dst)
