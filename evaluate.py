#!/usr/bin/env python3
"""Évalue un SLAM : erreur de trajectoire (ATE) par rapport à la vérité terrain + CPU/RAM.

Usage (dans un container ROS 2 Jazzy) :
    python3 evaluate.py --bag /bags/bag_auto --dir /work/results/cartographer --name Cartographer

ATE = Absolute Trajectory Error : on aligne au mieux la trajectoire estimée sur la vérité
terrain (rotation + translation, sans échelle), puis on mesure l'écart de position.
"""
import argparse
import csv
import json
import math
import os

import numpy as np


def interp_positions(t_ref, xy_ref, t_query):
    x = np.interp(t_query, t_ref, xy_ref[:, 0])
    y = np.interp(t_query, t_ref, xy_ref[:, 1])
    return np.stack([x, y], axis=1)


def align_se2(est, gt):
    mu_e, mu_g = est.mean(axis=0), gt.mean(axis=0)
    e, g = est - mu_e, gt - mu_g
    h = e.T @ g
    u, _, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    s = np.diag([1.0, d])
    r = vt.T @ s @ u.T
    t = mu_g - r @ mu_e
    return r, t


def ate_stats(est_xy, gt_xy):
    r, t = align_se2(est_xy, gt_xy)
    aligned = est_xy @ r.T + t
    err = np.linalg.norm(aligned - gt_xy, axis=1)
    return {
        "ate_rmse_m": float(np.sqrt(np.mean(err ** 2))),
        "ate_mean_m": float(err.mean()),
        "ate_median_m": float(np.median(err)),
        "ate_max_m": float(err.max()),
    }, aligned


def path_length(xy):
    return float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1))) if len(xy) > 1 else 0.0


def evaluate(est, gt):
    gt = gt[np.argsort(gt[:, 0])]
    est = est[np.argsort(est[:, 0])]
    mask = (est[:, 0] >= gt[0, 0]) & (est[:, 0] <= gt[-1, 0])
    est = est[mask]
    if len(est) < 3:
        raise ValueError("Moins de 3 poses estimées dans l'intervalle de la vérité terrain.")
    gt_xy = interp_positions(gt[:, 0], gt[:, 1:3], est[:, 0])
    stats, aligned = ate_stats(est[:, 1:3], gt_xy)
    gt_len = path_length(gt_xy)
    stats.update({
        "n_poses": int(len(est)),
        "gt_path_length_m": gt_len,
        "est_path_length_m": path_length(est[:, 1:3]),
        "ate_rmse_percent_of_path": float(100.0 * stats["ate_rmse_m"] / gt_len) if gt_len > 0 else None,
        "final_error_m": float(np.linalg.norm(aligned[-1] - gt_xy[-1])),
    })
    return stats, aligned, gt_xy


def read_csv_array(path, ncols):
    rows = []
    with open(path) as f:
        rd = csv.reader(f)
        next(rd, None)
        for row in rd:
            try:
                rows.append([float(v) for v in row[:ncols]])
            except ValueError:
                continue
    return np.array(rows, dtype=float)


def read_ground_truth(bag_path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_path, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    cls = get_message(types["/gazebo/ground_truth/odom"])
    out = []
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic != "/gazebo/ground_truth/odom":
            continue
        m = deserialize_message(data, cls)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t <= 0.0:
            t = stamp * 1e-9
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        out.append([t, p.x, p.y, yaw])
    return np.array(out, dtype=float)


def resources_summary(path):
    if not os.path.exists(path):
        return {}
    a = read_csv_array(path, 5)
    if len(a) == 0:
        return {}
    a = a[1:]
    a = a[a[:, 4] > 0]
    if len(a) == 0:
        return {}
    return {
        "cpu_mean_percent_of_one_core": float(a[:, 2].mean()),
        "cpu_peak_percent_of_one_core": float(a[:, 2].max()),
        "ram_mean_mb": float(a[:, 3].mean()),
        "ram_peak_mb": float(a[:, 3].max()),
        "monitored_seconds": int(len(a)),
    }


def plot(path, name, aligned, gt_xy, stats):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib absent : pas de graphique.")
        return
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.plot(gt_xy[:, 0], gt_xy[:, 1], "k-", lw=2, label="Vérité terrain")
    ax.plot(aligned[:, 0], aligned[:, 1], "r--", lw=1.5, label=f"{name} (alignée)")
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"{name} : ATE RMSE = {stats['ate_rmse_m']:.3f} m")
    ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--dir", required=True)
    ap.add_argument("--name", default="SLAM")
    args = ap.parse_args()

    est = read_csv_array(os.path.join(args.dir, "trajectory.csv"), 4)
    if len(est) < 3:
        raise SystemExit("trajectory.csv vide ou trop court : le SLAM n'a pas publié de TF map->base_footprint.")
    gt = read_ground_truth(args.bag)
    stats, aligned, gt_xy = evaluate(est, gt)
    stats.update(resources_summary(os.path.join(args.dir, "resources.csv")))
    stats["algorithm"] = args.name
    stats["bag"] = os.path.basename(args.bag.rstrip("/"))

    with open(os.path.join(args.dir, "metrics.json"), "w") as f:
        json.dump(stats, f, indent=2, ensure_ascii=False)
    plot(os.path.join(args.dir, "trajectory_plot.png"), args.name, aligned, gt_xy, stats)

    print(f"=== {args.name} (bag {stats['bag']}) ===")
    for k, v in stats.items():
        print(f"{k:32s}: {v:.3f}" if isinstance(v, float) else f"{k:32s}: {v}")


if __name__ == "__main__":
    main()
