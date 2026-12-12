#!/usr/bin/env python3
"""Enregistre, PENDANT le rejeu du bag :
  - la trajectoire estimée par le SLAM (transformation TF  map -> base_footprint)  -> trajectory.csv
  - la consommation CPU / RAM des processus du SLAM                               -> resources.csv

Usage (dans le container) :
    python3 trajectory_logger.py <dossier_sortie> <processus1> [<processus2> ...]
"""
import csv
import math
import os
import signal
import sys
import threading
import time

CLK_TCK = os.sysconf("SC_CLK_TCK")
PAGE = os.sysconf("SC_PAGE_SIZE")


def find_pids(names):
    wanted = {n[:15] for n in names}
    pids = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        try:
            with open(f"/proc/{entry}/comm") as f:
                if f.read().strip() in wanted:
                    pids.append(int(entry))
        except OSError:
            continue
    return pids


def proc_stats(pid):
    try:
        with open(f"/proc/{pid}/stat") as f:
            raw = f.read()
        fields = raw[raw.rindex(")") + 2:].split()
        cpu_s = (int(fields[11]) + int(fields[12])) / CLK_TCK
        with open(f"/proc/{pid}/statm") as f:
            rss_mb = int(f.read().split()[1]) * PAGE / 1e6
        return cpu_s, rss_mb
    except (OSError, ValueError, IndexError):
        return None


class ResourceSampler(threading.Thread):
    def __init__(self, path, names, ros_time):
        super().__init__(daemon=True)
        self.path, self.names, self.ros_time = path, names, ros_time
        self.stop_event = threading.Event()

    def run(self):
        last = {}
        last_wall = time.monotonic()
        with open(self.path, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["wall_s", "sim_s", "cpu_percent", "rss_mb", "n_processes"])
            t0 = last_wall
            while not self.stop_event.wait(1.0):
                now = time.monotonic()
                dt = now - last_wall
                last_wall = now
                cpu_pct, rss, n = 0.0, 0.0, 0
                for pid in find_pids(self.names):
                    st = proc_stats(pid)
                    if st is None:
                        continue
                    cpu_s, rss_mb = st
                    if pid in last and dt > 0:
                        cpu_pct += 100.0 * (cpu_s - last[pid]) / dt
                    last[pid] = cpu_s
                    rss += rss_mb
                    n += 1
                w.writerow([f"{now - t0:.1f}", f"{self.ros_time():.2f}", f"{cpu_pct:.1f}", f"{rss:.1f}", n])
                fh.flush()


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)
    out_dir, names = sys.argv[1], sys.argv[2:]
    os.makedirs(out_dir, exist_ok=True)

    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = Node("trajectory_logger",
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    buf = Buffer()
    TransformListener(buf, node)

    def ros_time():
        return node.get_clock().now().nanoseconds * 1e-9

    sampler = ResourceSampler(os.path.join(out_dir, "resources.csv"), names, ros_time)
    sampler.start()

    fh = open(os.path.join(out_dir, "trajectory.csv"), "w", newline="")
    writer = csv.writer(fh)
    writer.writerow(["t", "x", "y", "yaw"])
    state = {"last_t": None, "n": 0}

    def tick():
        try:
            tf = buf.lookup_transform("map", "base_footprint", Time())
        except Exception:
            return
        t = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
        if t <= 0.0 or t == state["last_t"]:
            return
        state["last_t"] = t
        p, q = tf.transform.translation, tf.transform.rotation
        writer.writerow([f"{t:.4f}", f"{p.x:.5f}", f"{p.y:.5f}", f"{yaw_from_quat(q):.5f}"])
        state["n"] += 1
        if state["n"] % 50 == 0:
            fh.flush()

    node.create_timer(0.2, tick)

    stop = {"flag": False}

    def on_signal(*_):
        stop["flag"] = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    node.get_logger().info(f"Logger démarré. Processus suivis : {names}")
    while rclpy.ok() and not stop["flag"]:
        rclpy.spin_once(node, timeout_sec=0.2)

    sampler.stop_event.set()
    sampler.join(timeout=2.0)
    fh.close()
    print(f"[logger] {state['n']} poses enregistrées dans {out_dir}/trajectory.csv", flush=True)
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
