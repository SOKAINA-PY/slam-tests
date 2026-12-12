#!/usr/bin/env python3
"""Analyse rapide d'un bag rbot : combien le robot a-t-il bougé, et que voit le LiDAR ?

Usage (dans un container ROS 2 Jazzy) :
    python3 analyse_bag.py /bags/bag_lidar
"""
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def main(bag_path):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_path, storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    odom_cls = get_message(types["/gazebo/ground_truth/odom"])
    scan_cls = get_message(types["/scan"])

    poses = []                 # (t, x, y, yaw) vérité terrain
    n_scans = 0
    scan_info = None
    hit_count = 0
    beam_count = 0
    hit_ranges = []

    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic == "/gazebo/ground_truth/odom":
            m = deserialize_message(data, odom_cls)
            p = m.pose.pose.position
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            poses.append((stamp * 1e-9, p.x, p.y, yaw))
        elif topic == "/scan":
            m = deserialize_message(data, scan_cls)
            n_scans += 1
            if scan_info is None:
                scan_info = (m.range_min, m.range_max, len(m.ranges),
                             math.degrees(m.angle_max - m.angle_min))
            for r in m.ranges:
                beam_count += 1
                if math.isfinite(r) and m.range_min < r < m.range_max - 1e-3:
                    hit_count += 1
                    hit_ranges.append(r)

    print("=== VÉRITÉ TERRAIN (/gazebo/ground_truth/odom) ===")
    if len(poses) < 2:
        print("Pas assez de poses.")
    else:
        path = 0.0
        rot = 0.0
        for a, b in zip(poses, poses[1:]):
            path += math.hypot(b[1] - a[1], b[2] - a[2])
            d = b[3] - a[3]
            d = math.atan2(math.sin(d), math.cos(d))
            rot += abs(d)
        x0, y0 = poses[0][1], poses[0][2]
        x1, y1 = poses[-1][1], poses[-1][2]
        far = max(math.hypot(p[1] - x0, p[2] - y0) for p in poses)
        print(f"Durée simulée            : {poses[-1][0] - poses[0][0]:.1f} s")
        print(f"Départ  (x, y)           : ({x0:.2f}, {y0:.2f}) m")
        print(f"Arrivée (x, y)           : ({x1:.2f}, {y1:.2f}) m")
        print(f"Distance parcourue       : {path:.2f} m")
        print(f"Distance max du départ   : {far:.2f} m")
        print(f"Distance départ-arrivée  : {math.hypot(x1 - x0, y1 - y0):.2f} m")
        print(f"Rotation totale          : {math.degrees(rot):.0f} degrés")

    print()
    print("=== LIDAR (/scan) ===")
    if scan_info is None:
        print("Aucun scan.")
    else:
        rmin, rmax, nb, fov = scan_info
        print(f"Scans                    : {n_scans}")
        print(f"Portée du capteur        : {rmin:.2f} à {rmax:.2f} m")
        print(f"Rayons par scan          : {nb} (champ de vue {fov:.0f} degrés)")
        print(f"Rayons qui touchent qqch : {100.0 * hit_count / max(beam_count, 1):.1f} %")
        if hit_ranges:
            hit_ranges.sort()
            print(f"Distance des obstacles   : médiane {hit_ranges[len(hit_ranges) // 2]:.2f} m, "
                  f"max {hit_ranges[-1]:.2f} m")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1])
