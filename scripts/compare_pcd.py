#!/usr/bin/env python3
"""对比多组 FAST-LIVO2 赋色点云的赋色质量。

指标：同一体素内各点 RGB 到体素均值的距离（越小说明同一位置的
颜色越一致，时间/外参错位会造成颜色“涂抹”）。在多个体素尺度上计算，
避免单一尺度受纹理本身影响。

用法:
  ./scripts/compare_pcd.py DIR1 DIR2 [--label A --label B]
  ./scripts/compare_pcd.py DIR1 DIR2 --render --out /tmp/pcd_cmp
  ./scripts/compare_pcd.py DIR1 --cells 0.02,0.05

每个 DIR 里需要有 all_raw_points.pcd（save_pcd.sh 的 offset_* 目录）。
"""
import argparse
import json
import os
import re
import sys

import numpy as np


def load_pcd(path):
    with open(path, "rb") as f:
        data = f.read()
    i = data.find(b"DATA binary\n")
    if i < 0:
        sys.exit(f"{path}: 只支持 binary PCD")
    i += len(b"DATA binary\n")
    hdr = data[:i].decode("ascii", "ignore")
    m = re.search(r"POINTS (\d+)", hdr)
    if not m:
        sys.exit(f"{path}: 头里没有 POINTS")
    n = int(m.group(1))
    fields = re.search(r"FIELDS (.*)", hdr).group(1).split()
    if fields[:4] != ["x", "y", "z", "rgb"]:
        sys.exit(f"{path}: 需要 x y z rgb，实际 {fields}")
    a = np.frombuffer(data[i:i + n * 16], dtype="<f4").reshape(-1, 4)
    u = a[:, 3].view("<u4")
    rgb = np.stack([(u >> 16) & 255, (u >> 8) & 255, u & 255], 1).astype(np.float32)
    return a[:, :3].astype(np.float32), rgb


def voxel_dev(xyz, rgb, cell, minp):
    q = np.floor(xyz / cell).astype(np.int64) + (1 << 20)
    key = (q[:, 0] << 42) | (q[:, 1] << 21) | q[:, 2]
    uniq, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
    nv = len(uniq)
    sums = np.stack([np.bincount(inv, rgb[:, k], minlength=nv) for k in range(3)], 1)
    mean = sums / cnt[:, None]
    dev = np.linalg.norm(rgb - mean[inv], axis=1)
    vmean = np.bincount(inv, dev, minlength=nv) / cnt
    m = cnt >= minp
    return {
        "cell_m": cell,
        "voxels": int(nv),
        "voxels_ge_minp": int(m.sum()),
        "point_dev_mean": round(float(dev.mean()), 3),
        "point_dev_median": round(float(np.median(dev)), 3),
        "voxel_dev_mean": round(float(vmean[m].mean()), 3) if m.any() else None,
        "voxel_dev_median": round(float(np.median(vmean[m])), 3) if m.any() else None,
    }, dev


def load_run(d):
    raw = os.path.join(d, "all_raw_points.pcd")
    if not os.path.isfile(raw):
        sys.exit(f"{d}: 找不到 all_raw_points.pcd")
    xyz, rgb = load_pcd(raw)
    return xyz, rgb


def render(runs, outdir, sample):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    n = len(runs)
    xyz0 = runs[0][1]
    sub = xyz0[:: max(1, len(xyz0) // 400000)]
    lo = np.percentile(sub, 1, axis=0)
    hi = np.percentile(sub, 99, axis=0)
    lim_top = (float(lo[0]), float(hi[0]), float(lo[1]), float(hi[1]))
    lim_z = (float(lo[2]), float(hi[2]))
    q = (np.floor(sub[:, :2] / 3.0).astype(np.int64) + 10000)
    key = q[:, 0] * 100000 + q[:, 1]
    uniq, cnt = np.unique(key, return_counts=True)
    best = int(uniq[np.argmax(cnt)])
    cx = (best // 100000 - 10000) * 3.0 + 1.5
    cy = (best % 100000 - 10000) * 3.0 + 1.5
    lim_close = (cx - 5, cx + 5, cy - 5, cy + 5)

    rng = np.random.default_rng(0)
    picks = []
    for lab, xyz, rgb, dev in runs:
        k = min(sample, len(xyz))
        picks.append((lab, rng.choice(len(xyz), k, replace=False)))

    fig, axs = plt.subplots(n, 3, figsize=(19, 4.2 * n), dpi=150, squeeze=False)
    for r, ((lab, xyz, rgb, dev), (_, idx)) in enumerate(zip(runs, picks)):
        x = xyz[idx]
        c = np.clip(rgb[idx] * 1.7, 0, 255) / 255.0
        panels = [
            ((0, 1), f"{lab}  top x-y", lim_top),
            ((0, 2), f"{lab}  side x-z", (lim_top[0], lim_top[1], lim_z[0], lim_z[1])),
            ((0, 1), f"{lab}  close-up", lim_close),
        ]
        for col, ((i, j), title, lim) in enumerate(panels):
            ax = axs[r, col]
            ax.scatter(x[:, i], x[:, j], c=c, s=1.2, linewidths=0)
            ax.set_xlim(lim[0], lim[1])
            ax.set_ylim(lim[2], lim[3])
            ax.set_title(title)
            ax.set_aspect("equal")
            ax.set_facecolor("white")
            ax.grid(alpha=.2)
    plt.tight_layout()
    p = os.path.join(outdir, "compare_color.png")
    plt.savefig(p)
    plt.close()

    fig, axs = plt.subplots(n, 2, figsize=(13, 6 * n), dpi=150, squeeze=False)
    sc = None
    for r, ((lab, xyz, rgb, dev), (_, idx)) in enumerate(zip(runs, picks)):
        x = xyz[idx]
        d = dev[idx]
        for col, (lim, title) in enumerate([(lim_top, "all"), (lim_close, "close-up")]):
            ax = axs[r, col]
            sc = ax.scatter(x[:, 0], x[:, 1], c=d, s=1.2, cmap="inferno",
                            vmin=0, vmax=60, linewidths=0)
            ax.set_xlim(lim[0], lim[1])
            ax.set_ylim(lim[2], lim[3])
            ax.set_aspect("equal")
            ax.set_title(f"{lab}  dev {title}")
    fig.colorbar(sc, ax=axs, shrink=.7, label="RGB distance to voxel mean")
    p2 = os.path.join(outdir, "compare_dev.png")
    plt.savefig(p2)
    plt.close()
    return p, p2


def main():
    ap = argparse.ArgumentParser(description="对比多组赋色 PCD 的颜色一致性")
    ap.add_argument("dirs", nargs="+", help="包含 all_raw_points.pcd 的目录")
    ap.add_argument("--label", action="append", default=None,
                    help="每个目录的显示名，可重复；默认用目录名")
    ap.add_argument("--cells", default="0.01,0.02,0.03,0.05",
                    help="体素尺度，逗号分隔，默认 0.01,0.02,0.03,0.05")
    ap.add_argument("--render", action="store_true", help="生成对比 PNG（需要 matplotlib）")
    ap.add_argument("--out", default=None, help="PNG/JSON 输出目录（默认第一个目录的上级）")
    ap.add_argument("--sample", type=int, default=250000, help="渲染时每组采样的点数")
    args = ap.parse_args()

    labels = args.label or [os.path.basename(os.path.normpath(d)) for d in args.dirs]
    if len(labels) != len(args.dirs):
        sys.exit("--label 的数量必须和目录数量一致")

    cells = [float(c) for c in args.cells.split(",") if c.strip()]
    outdir = args.out or os.path.dirname(os.path.abspath(args.dirs[0]))
    os.makedirs(outdir, exist_ok=True)

    results = []
    renders = []
    for lab, d in zip(labels, args.dirs):
        xyz, rgb = load_run(d)
        scales = []
        dev = None
        for c in cells:
            st, dev = voxel_dev(xyz, rgb, c, max(3, int(round(0.5 / c))))
            scales.append(st)
        st5 = next((s for s in scales if abs(s["cell_m"] - 0.05) < 1e-6), scales[-1])
        results.append({
            "label": lab,
            "dir": d,
            "points": int(len(xyz)),
            "bbox_min": xyz.min(0).round(3).tolist(),
            "bbox_max": xyz.max(0).round(3).tolist(),
            "distinct_rgb": int(len(np.unique(
                rgb[:, 0].astype(np.uint32) << 16 |
                rgb[:, 1].astype(np.uint32) << 8 |
                rgb[:, 2].astype(np.uint32)))),
            "scales": scales,
            "_dev": dev,
            "_xyz": xyz,
            "_rgb": rgb,
            "_st5": st5,
        })

    print(f"{'label':<16}{'points':>10}{'voxels(5cm)':>13}"
          f"{'dev_mean':>10}{'dev_med':>9}{'vdev_mean':>11}")
    for r in results:
        s = r["_st5"]
        print(f"{r['label']:<16}{r['points']:>10}{s['voxels']:>13}"
              f"{s['point_dev_mean']:>10.2f}{s['point_dev_median']:>9.2f}"
              f"{(s['voxel_dev_mean'] or 0):>11.2f}")

    print("\n多尺度（point_dev_mean / point_dev_median）:")
    print(f"{'label':<16}" + "".join(f"{'cell ' + str(c):>24}" for c in cells))
    for r in results:
        line = f"{r['label']:<16}"
        for s in r["scales"]:
            line += f"{s['point_dev_mean']:>14.2f}/{s['point_dev_median']:<8.2f}"
        print(line)

    if args.render:
        runs = [(r["label"], r["_xyz"], r["_rgb"], r["_dev"]) for r in results]
        renders = list(render(runs, outdir, args.sample))

    for r in results:
        for k in ("_dev", "_xyz", "_rgb", "_st5"):
            r.pop(k, None)
    payload = {"cells": cells, "runs": results, "renders": renders}
    jp = os.path.join(outdir, "compare_pcd.json")
    with open(jp, "w") as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)
    print(f"\nJSON: {jp}")
    if renders:
        for p in renders:
            print(f"PNG : {p}")


if __name__ == "__main__":
    main()
