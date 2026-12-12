#!/usr/bin/env python3
"""Évalue ORB-SLAM3 (RGB-D) : ATE par rapport à la vérité terrain + CPU/RAM, même format que evaluate.py.

Usage (dans le container rlai-bot:gazebo) :
    python3 evaluate_orb.py --bag /bags/bag_cam --dir /work/results/orbslam3 --data /work/orb_data

Lit : <dir>/CameraTrajectory.txt (sortie d'ORB-SLAM3, format TUM : t tx ty tz qx qy qz qw, pose de la caméra
      dans le repère de la 1re image), <data>/T_base_cam.json, <data>/associations.txt, <dir>/resources.csv.
Écrit : <dir>/trajectory.csv, metrics.json, trajectory_plot.png.

Conversion : ORB-SLAM3 donne la pose de la CAMERA dans son repère initial. On la ramène à la pose du ROBOT
(base_footprint) exprimée dans le repère du robot à t0 :  T = T_base_cam . T_cam0_camt . T_cam_base,
ce qui est comparable à la vérité terrain (après alignement SE(2), comme pour les autres algorithmes).
"""
import argparse
import csv
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import evaluate as ev  # noqa: E402


def quat_to_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def read_tum(path):
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            v = line.split()
            if len(v) >= 8:
                rows.append([float(x) for x in v[:8]])
    return np.array(rows, dtype=float)


def orb_to_base_traj(tum, T_base_cam):
    """tum (N,8) -> tableau (N,4) [t, x, y, yaw] du robot dans son repère initial."""
    T_cam_base = np.linalg.inv(T_base_cam)
    out = []
    for t, tx, ty, tz, qx, qy, qz, qw in tum:
        T_cam0_camt = np.eye(4)
        T_cam0_camt[:3, :3] = quat_to_matrix(qx, qy, qz, qw)
        T_cam0_camt[:3, 3] = [tx, ty, tz]
        T = T_base_cam @ T_cam0_camt @ T_cam_base
        out.append([t, T[0, 3], T[1, 3], math.atan2(T[1, 0], T[0, 0])])
    return np.array(out, dtype=float)


def split_segments(est, max_speed=0.6, base_jump=0.25):
    """Découpe la trajectoire estimée en segments cohérents.
    ORB-SLAM3 recommence une NOUVELLE carte (nouveau repère) quand il perd le tracking : la position
    saute alors d'un coup. Un saut > base_jump + max_speed*dt marque le début d'un nouveau segment."""
    starts = [0]
    for i in range(1, len(est)):
        dt = est[i, 0] - est[i - 1, 0]
        jump = float(np.hypot(est[i, 1] - est[i - 1, 1], est[i, 2] - est[i - 1, 2]))
        if jump > base_jump + max_speed * max(dt, 0.0):
            starts.append(i)
    ends = starts[1:] + [len(est)]
    return [(a, b) for a, b in zip(starts, ends)]


def plot_segments(path, name, gt, est, segs, longest):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    gt = gt[np.argsort(gt[:, 0])]
    fig, ax = plt.subplots(figsize=(6.5, 6.5))
    ax.plot(gt[:, 1], gt[:, 2], "k-", lw=2, label="Vérité terrain")
    cols = ["#d62728", "#1f77b4", "#2ca02c", "#9467bd", "#ff7f0e", "#8c564b"]
    for k, (a, b) in enumerate(segs):
        seg = est[a:b]
        if len(seg) < 3:
            continue
        m = (seg[:, 0] >= gt[0, 0]) & (seg[:, 0] <= gt[-1, 0])
        seg = seg[m]
        if len(seg) < 3:
            continue
        g = ev.interp_positions(gt[:, 0], gt[:, 1:3], seg[:, 0])
        r, t = ev.align_se2(seg[:, 1:3], g)
        al = seg[:, 1:3] @ r.T + t
        lw = 2.4 if (a, b) == longest else 1.1
        ax.plot(al[:, 0], al[:, 1], "--", color=cols[k % len(cols)], lw=lw,
                label=f"segment {k + 1} ({len(seg)} poses){' - le plus long' if (a, b) == longest else ''}")
    ax.set_aspect("equal"); ax.grid(alpha=0.3)
    ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
    ax.set_title(f"{name} : chaque segment (nouvelle carte) aligné séparément")
    ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(path, dpi=150); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--dir", required=True)
    ap.add_argument("--data", required=True)
    ap.add_argument("--name", default="ORB-SLAM3 (RGB-D)")
    args = ap.parse_args()

    traj_file = os.path.join(args.dir, "CameraTrajectory.txt")
    if not os.path.exists(traj_file):
        raise SystemExit("CameraTrajectory.txt absent : ORB-SLAM3 n'a pas produit de trajectoire (voir orbslam3.log).")
    tum = read_tum(traj_file)
    if len(tum) < 3:
        raise SystemExit(f"Seulement {len(tum)} poses : le tracking a échoué (voir orbslam3.log).")

    with open(os.path.join(args.data, "T_base_cam.json")) as f:
        ext = json.load(f)
    T_base_cam = np.array(ext["T_base_cam"], dtype=float)

    est = orb_to_base_traj(tum, T_base_cam)
    with open(os.path.join(args.dir, "trajectory.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "yaw"])
        w.writerows(est.tolist())

    gt = ev.read_ground_truth(args.bag)
    stats, aligned, gt_xy = ev.evaluate(est, gt)

    # ---- segments (nouvelles cartes après perte de tracking) ----
    segs = split_segments(est)
    stats["segments"] = len(segs)
    stats["segment_sizes"] = [int(b - a) for a, b in segs]
    usable = [(a, b) for a, b in segs if b - a >= 10]
    if usable:
        longest = max(usable, key=lambda ab: ab[1] - ab[0])
        try:
            s2, _, _ = ev.evaluate(est[longest[0]:longest[1]], gt)
            stats["longest_segment_poses"] = s2["n_poses"]
            stats["ate_rmse_longest_segment_m"] = s2["ate_rmse_m"]
            stats["ate_max_longest_segment_m"] = s2["ate_max_m"]
            stats["gt_path_length_longest_segment_m"] = s2["gt_path_length_m"]
            stats["ate_longest_segment_percent_of_path"] = s2["ate_rmse_percent_of_path"]
        except ValueError:
            longest = None
    else:
        longest = None
    plot_segments(os.path.join(args.dir, "trajectory_segments.png"), args.name, gt, est, segs, longest)

    n_frames = sum(1 for _ in open(os.path.join(args.data, "associations.txt")))
    stats["frames_total"] = n_frames
    stats["frames_tracked"] = int(len(tum))
    stats["tracked_percent"] = float(100.0 * len(tum) / max(n_frames, 1))
    stats.update(ev.resources_summary(os.path.join(args.dir, "resources.csv")))
    stats["algorithm"] = args.name
    stats["bag"] = os.path.basename(args.bag.rstrip("/"))
    stats["camera_extrinsics_frame"] = ext.get("frame")

    with open(os.path.join(args.dir, "metrics.json"), "w") as f:
        json.dump(stats, f, indent=2, ensure_ascii=False)
    ev.plot(os.path.join(args.dir, "trajectory_plot.png"), args.name, aligned, gt_xy, stats)

    print(f"=== {args.name} (bag {stats['bag']}) ===")
    for k, v in stats.items():
        print(f"{k:32s}: {v:.3f}" if isinstance(v, float) else f"{k:32s}: {v}")


if __name__ == "__main__":
    main()
