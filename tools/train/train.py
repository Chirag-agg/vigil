#!/usr/bin/env python3
# Copyright (c) 2026 Chirag Aggarwal
# SPDX-License-Identifier: Apache-2.0
"""
Train Vigil's perception network (17 -> 32 -> 16 -> 3 MLP) with plain numpy
and export it as a C header that is compiled into perceptiond.

    python3 tools/train/train.py --train train.bin --val val.bin \
        --out src/core/model_weights.h --vectors tests/nn_vectors.h

Data comes from tools/gen_dataset (same world model as the simulator).
No deep-learning framework is needed, on the host or on the QNX target.
"""
import argparse
import json
import struct
import sys
import time

import numpy as np

CLASSES = ["clear", "obstacle", "closing"]


def load(path):
    with open(path, "rb") as f:
        n, d = struct.unpack("<ii", f.read(8))
        x = np.frombuffer(f.read(4 * n * d), dtype="<f4").reshape(n, d).astype(np.float32)
        y = np.frombuffer(f.read(4 * n), dtype="<i4").astype(np.int64)
    return x, y


def init(rng, sizes):
    params = []
    for fan_in, fan_out in zip(sizes[:-1], sizes[1:]):
        w = rng.normal(0, np.sqrt(2.0 / fan_in), size=(fan_out, fan_in)).astype(np.float32)
        b = np.zeros(fan_out, dtype=np.float32)
        params += [w, b]
    return params


def forward(params, x):
    w1, b1, w2, b2, w3, b3 = params
    z1 = x @ w1.T + b1
    h1 = np.maximum(z1, 0)
    z2 = h1 @ w2.T + b2
    h2 = np.maximum(z2, 0)
    z3 = h2 @ w3.T + b3
    z3 = z3 - z3.max(axis=1, keepdims=True)
    p = np.exp(z3)
    p /= p.sum(axis=1, keepdims=True)
    return p, (x, z1, h1, z2, h2)


def backward(params, cache, p, y, class_w, l2):
    w1, b1, w2, b2, w3, b3 = params
    x, z1, h1, z2, h2 = cache
    n = x.shape[0]
    sw = class_w[y]
    g3 = p.copy()
    g3[np.arange(n), y] -= 1.0
    g3 *= (sw / sw.sum())[:, None]
    gw3 = g3.T @ h2 + l2 * w3
    gb3 = g3.sum(0)
    g2 = (g3 @ w3) * (z2 > 0)
    gw2 = g2.T @ h1 + l2 * w2
    gb2 = g2.sum(0)
    g1 = (g2 @ w2) * (z1 > 0)
    gw1 = g1.T @ x + l2 * w1
    gb1 = g1.sum(0)
    return [gw1, gb1, gw2, gb2, gw3, gb3]


def confusion(p, y):
    pred = p.argmax(1)
    m = np.zeros((3, 3), dtype=np.int64)
    for t, q in zip(y, pred):
        m[t, q] += 1
    return m


def c_array(name, a, fmt="{:.8e}f"):
    a = np.asarray(a, dtype=np.float32)
    if a.ndim == 1:
        body = ", ".join(fmt.format(v) for v in a)
        return f"static const float {name}[{a.shape[0]}] = {{ {body} }};\n"
    rows = []
    for r in a:
        rows.append("    { " + ", ".join(fmt.format(v) for v in r) + " }")
    return f"static const float {name}[{a.shape[0]}][{a.shape[1]}] = {{\n" + ",\n".join(rows) + "\n};\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--train", required=True)
    ap.add_argument("--val", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--vectors", required=True)
    ap.add_argument("--metrics", default=None)
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--seed", type=int, default=7)
    args = ap.parse_args()

    xtr, ytr = load(args.train)
    xva, yva = load(args.val)
    mean = xtr.mean(0)
    std = xtr.std(0) + 1e-3
    ntr = (xtr - mean) / std
    nva = (xva - mean) / std

    counts = np.bincount(ytr, minlength=3)
    class_w = (counts.sum() / (3.0 * np.maximum(counts, 1))).astype(np.float32)
    print(f"train={len(ytr)} val={len(yva)} class counts={counts.tolist()} weights={class_w.round(2).tolist()}")

    rng = np.random.default_rng(args.seed)
    sizes = [ntr.shape[1], 32, 16, 3]
    params = init(rng, sizes)
    m = [np.zeros_like(p) for p in params]
    v = [np.zeros_like(p) for p in params]
    lr, b1, b2, eps, l2 = 2e-3, 0.9, 0.999, 1e-8, 1e-5
    t = 0
    bs = 256
    best = (-1.0, None)
    t0 = time.time()
    for ep in range(args.epochs):
        order = rng.permutation(len(ytr))
        for i in range(0, len(order), bs):
            idx = order[i:i + bs]
            p, cache = forward(params, ntr[idx])
            grads = backward(params, cache, p, ytr[idx], class_w, l2)
            t += 1
            for k in range(len(params)):
                m[k] = b1 * m[k] + (1 - b1) * grads[k]
                v[k] = b2 * v[k] + (1 - b2) * grads[k] ** 2
                mh = m[k] / (1 - b1 ** t)
                vh = v[k] / (1 - b2 ** t)
                params[k] -= lr * mh / (np.sqrt(vh) + eps)
        if ep == int(args.epochs * 0.6):
            lr *= 0.3
        pv, _ = forward(params, nva)
        acc = (pv.argmax(1) == yva).mean()
        cm = confusion(pv, yva)
        recall = cm.diagonal() / np.maximum(cm.sum(1), 1)
        bal = recall.mean()
        if bal > best[0]:
            best = (bal, [p.copy() for p in params])
        print(f"epoch {ep + 1:2d}  val acc {acc:.4f}  balanced {bal:.4f}  recall {recall.round(3).tolist()}")
    params = best[1]
    pv, _ = forward(params, nva)
    cm = confusion(pv, yva)
    acc = float((pv.argmax(1) == yva).mean())
    recall = (cm.diagonal() / np.maximum(cm.sum(1), 1)).tolist()
    print(f"best balanced acc {best[0]:.4f}  ({time.time() - t0:.0f}s)")
    print("confusion (rows=truth clear/obstacle/closing, cols=pred):")
    print(cm)

    w1, bb1, w2, bb2, w3, bb3 = params
    with open(args.out, "w") as f:
        f.write("/* Generated by tools/train/train.py - do not edit.\n")
        f.write(f" * Validation accuracy {acc:.4f}, per-class recall "
                f"clear={recall[0]:.3f} obstacle={recall[1]:.3f} closing={recall[2]:.3f}\n")
        f.write(f" * Trained on {len(ytr)} samples, validated on {len(yva)}.\n */\n")
        f.write("#ifndef VIGIL_MODEL_WEIGHTS_H\n#define VIGIL_MODEL_WEIGHTS_H\n\n")
        f.write(f"#define VIGIL_MODEL_INPUTS {sizes[0]}\n#define VIGIL_MODEL_H1 {sizes[1]}\n")
        f.write(f"#define VIGIL_MODEL_H2 {sizes[2]}\n#define VIGIL_MODEL_OUTPUTS {sizes[3]}\n\n")
        f.write(c_array("vigil_model_in_mean", mean))
        f.write(c_array("vigil_model_in_std", std))
        f.write(c_array("vigil_model_w1", w1))
        f.write(c_array("vigil_model_b1", bb1))
        f.write(c_array("vigil_model_w2", w2))
        f.write(c_array("vigil_model_b2", bb2))
        f.write(c_array("vigil_model_w3", w3))
        f.write(c_array("vigil_model_b3", bb3))
        f.write("\n#endif\n")

    # Golden vectors so the C implementation can be checked against numpy.
    sel = np.random.default_rng(1).choice(len(yva), 24, replace=False)
    with open(args.vectors, "w") as f:
        f.write("/* Generated by tools/train/train.py - do not edit. */\n")
        f.write(f"#define NN_VECTORS {len(sel)}\n")
        f.write(c_array("nn_vec_raw", xva[sel]))
        f.write(c_array("nn_vec_probs", pv[sel]))

    if args.metrics:
        with open(args.metrics, "w") as f:
            json.dump({"val_accuracy": acc, "recall": dict(zip(CLASSES, recall)),
                       "confusion": cm.tolist(), "train_samples": int(len(ytr)),
                       "val_samples": int(len(yva)), "arch": sizes}, f, indent=2)
    return 0


if __name__ == "__main__":
    sys.exit(main())
