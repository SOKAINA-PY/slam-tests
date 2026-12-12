#!/usr/bin/env python3
"""Référence "sans SLAM" : erreur de l'odométrie seule par rapport à la vérité terrain."""
import argparse
import json
import math
import os

import numpy as np

import evaluate as ev


def read_odom(bag_path, topic):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_path, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    cls = get_message(types[topic])
    out = []
    while reader.has_next():
        name, data, stamp = reader.read_next()
        if name != topic:
            continue
        m = deserialize_message(data, cls)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t <= 0.0:
            t = stamp * 1e-9
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        out.append([t, p.x, p.y, yaw])
    return np.array(out, dtype=float)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--dir", required=True)
    ap.add_argument("--topic", default="/odometry/filtered")
    args = ap.parse_args()
    os.makedirs(args.dir, exist_ok=True)

    est = read_odom(args.bag, args.topic)
    gt = ev.read_ground_truth(args.bag)
    stats, aligned, gt_xy = ev.evaluate(est, gt)
    stats["algorithm"] = f"Odométrie seule ({args.topic})"
    stats["bag"] = os.path.basename(args.bag.rstrip("/"))

    with open(os.path.join(args.dir, "metrics.json"), "w") as f:
        json.dump(stats, f, indent=2, ensure_ascii=False)
    ev.plot(os.path.join(args.dir, "trajectory_plot.png"), "Odométrie seule", aligned, gt_xy, stats)

    print(f"=== {stats['algorithm']} (bag {stats['bag']}) ===")
    for k, v in stats.items():
        print(f"{k:32s}: {v:.3f}" if isinstance(v, float) else f"{k:32s}: {v}")


if __name__ == "__main__":
    main()
