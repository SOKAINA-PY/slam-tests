#!/usr/bin/env python3
"""Extrait d'un bag ROS 2 un jeu de données RGB-D au format TUM, pour ORB-SLAM3.

Usage (dans le container rlai-bot:gazebo, ROS sourcé) :
    python3 extract_rgbd.py /bags/bag_cam /work/orb_data [fréquence_Hz=10]

Produit dans <sortie> :
    rgb/<t>.png            image couleur
    depth/<t>.png          profondeur en millimètres (PNG 16 bits)
    associations.txt       "t rgb/<t>.png t depth/<t>.png" (format de l'exemple rgbd_tum)
    orbslam3_rgbd.yaml     réglages caméra (fx, fy, cx, cy... lus dans /depth_camera/camera_info)
    T_base_cam.json        pose du repère caméra optique dans base_footprint (lue dans /tf_static)

Les horodatages sont ceux des messages (temps de simulation), donc comparables à la vérité terrain.
"""
import json
import math
import os
import sys

import numpy as np

RGB_TOPIC = "/depth_camera/image_raw"
DEPTH_TOPIC = "/depth_camera/depth"
INFO_TOPIC = "/depth_camera/camera_info"
TF_STATIC = "/tf_static"
BASE_FRAME = "base_footprint"
MAX_DEPTH_M = 12.0
# Rotation du repère "link" (x avant, y gauche, z haut) vers le repère optique (z avant, x droite, y bas)
R_LINK_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])


# --------------------------------------------------------------------- maths (testable sans ROS)
def quat_to_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def make_T(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def chain_to_base(parents, frame, base=BASE_FRAME):
    """parents : {enfant: (parent, T_parent_enfant)}. Retourne T_base_frame ou None."""
    T = np.eye(4)
    cur, guard = frame, 0
    while cur != base and cur in parents and guard < 50:
        parent, T_pc = parents[cur]
        T = T_pc @ T
        cur = parent
        guard += 1
    return T if cur == base else None


def find_camera_extrinsics(parents, info_frame):
    """Retourne (T_base_optique, nom du repère utilisé, remarque)."""
    candidates = []
    if info_frame:
        candidates.append(info_frame.lstrip("/"))
    frames = list(parents.keys()) + [p for p, _ in parents.values()]
    frames = sorted(set(frames))
    candidates += [f for f in frames if "optical" in f and "depth" in f]
    candidates += [f for f in frames if "optical" in f]
    for name in candidates:
        T = chain_to_base(parents, name)
        if T is not None:
            return T, name, "repère optique" if "optical" in name else "repère caméra (supposé optique)"
    # Repli : un repère "caméra" non optique -> on applique la rotation optique standard
    for name in [f for f in frames if "camera" in f or "depth" in f]:
        T = chain_to_base(parents, name)
        if T is not None:
            return T @ make_T(R_LINK_OPTICAL, [0, 0, 0]), name, "repère link + rotation optique ajoutée"
    return None, None, "aucun repère caméra relié à " + BASE_FRAME


# --------------------------------------------------------------------- décodage des images
def decode_rgb(msg):
    h, w, step = msg.height, msg.width, msg.step
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    enc = msg.encoding.lower()
    if enc in ("rgb8", "bgr8"):
        a = raw.reshape(h, step)[:, :w * 3].reshape(h, w, 3)
        return a if enc == "rgb8" else a[:, :, ::-1]
    if enc in ("rgba8", "bgra8"):
        a = raw.reshape(h, step)[:, :w * 4].reshape(h, w, 4)[:, :, :3]
        return a if enc == "rgba8" else a[:, :, ::-1]
    if enc in ("mono8", "8uc1"):
        a = raw.reshape(h, step)[:, :w]
        return np.stack([a, a, a], axis=2)
    raise ValueError(f"Encodage couleur non géré : {msg.encoding}")


def decode_depth_mm(msg):
    h, w, step = msg.height, msg.width, msg.step
    enc = msg.encoding.lower()
    raw = bytes(msg.data)
    if enc == "32fc1":
        d = np.frombuffer(raw, dtype=np.float32).reshape(h, step // 4)[:, :w].astype(np.float64)
        d = np.where(np.isfinite(d) & (d > 0) & (d < MAX_DEPTH_M), d * 1000.0, 0.0)
        return d.astype(np.uint16)
    if enc in ("16uc1", "mono16"):
        return np.frombuffer(raw, dtype=np.uint16).reshape(h, step // 2)[:, :w].copy()
    raise ValueError(f"Encodage profondeur non géré : {msg.encoding}")


def stamp_of(msg, fallback_ns):
    t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    return t if t > 0 else fallback_ns * 1e-9


# --------------------------------------------------------------------- réglages ORB-SLAM3
def write_yaml(path, fx, fy, cx, cy, dist, width, height, fps):
    k1, k2, p1, p2, k3 = (list(dist) + [0.0] * 5)[:5]
    bf = 0.07 * fx                      # "baseline x fx" : valeur type d'une caméra RGB-D
    text = f"""%YAML:1.0
# Généré par extract_rgbd.py à partir de {INFO_TOPIC}
Camera.type: "PinHole"
Camera.fx: {fx:.6f}
Camera.fy: {fy:.6f}
Camera.cx: {cx:.6f}
Camera.cy: {cy:.6f}
Camera.k1: {k1:.6f}
Camera.k2: {k2:.6f}
Camera.p1: {p1:.6f}
Camera.p2: {p2:.6f}
Camera.k3: {k3:.6f}
Camera.width: {width}
Camera.height: {height}
Camera.fps: {fps:.1f}
Camera.bf: {bf:.4f}
Camera.RGB: 0
ThDepth: 60.0
DepthMapFactor: 1000.0
ORBextractor.nFeatures: 1200
ORBextractor.scaleFactor: 1.2
ORBextractor.nLevels: 8
ORBextractor.iniThFAST: 20
ORBextractor.minThFAST: 7
Viewer.KeyFrameSize: 0.05
Viewer.KeyFrameLineWidth: 1.0
Viewer.GraphLineWidth: 0.9
Viewer.PointSize: 2.0
Viewer.CameraSize: 0.08
Viewer.CameraLineWidth: 3.0
Viewer.ViewpointX: 0.0
Viewer.ViewpointY: -0.7
Viewer.ViewpointZ: -1.8
Viewer.ViewpointF: 500.0
"""
    with open(path, "w") as f:
        f.write(text)


# --------------------------------------------------------------------- programme principal
def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(1)
    bag, out = sys.argv[1], sys.argv[2]
    rate = float(sys.argv[3]) if len(sys.argv) > 3 else 10.0
    period = 1.0 / rate

    import rosbag2_py
    from PIL import Image
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    os.makedirs(os.path.join(out, "rgb"), exist_ok=True)
    os.makedirs(os.path.join(out, "depth"), exist_ok=True)

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    for need in (RGB_TOPIC, DEPTH_TOPIC, INFO_TOPIC):
        if need not in types:
            raise SystemExit(f"Topic absent du bag : {need}\nTopics présents : {sorted(types)}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=[RGB_TOPIC, DEPTH_TOPIC, INFO_TOPIC, TF_STATIC]))
    cls = {name: get_message(types[name]) for name in (RGB_TOPIC, DEPTH_TOPIC, INFO_TOPIC, TF_STATIC) if name in types}

    info = None
    parents = {}
    last_rgb = last_depth = None          # (t, msg)
    last_emit = -1e9
    emitted_rgb = None
    assoc = []
    n_seen = 0

    while reader.has_next():
        topic, data, ns = reader.read_next()
        msg = deserialize_message(data, cls[topic])
        if topic == INFO_TOPIC:
            if info is None:
                info = msg
            continue
        if topic == TF_STATIC:
            for tr in msg.transforms:
                q, p = tr.transform.rotation, tr.transform.translation
                parents[tr.child_frame_id.lstrip("/")] = (
                    tr.header.frame_id.lstrip("/"),
                    make_T(quat_to_matrix(q.x, q.y, q.z, q.w), [p.x, p.y, p.z]))
            continue
        t = stamp_of(msg, ns)
        if topic == RGB_TOPIC:
            last_rgb = (t, msg)
            n_seen += 1
        else:
            last_depth = (t, msg)
        if last_rgb is None or last_depth is None:
            continue
        if abs(last_rgb[0] - last_depth[0]) > 0.02 or last_rgb[0] == emitted_rgb:
            continue
        t_pair = last_rgb[0]
        if t_pair - last_emit < period - 1e-6:
            continue
        name = f"{t_pair:.6f}"
        Image.fromarray(np.ascontiguousarray(decode_rgb(last_rgb[1]))).save(os.path.join(out, "rgb", name + ".png"))
        Image.fromarray(decode_depth_mm(last_depth[1])).save(os.path.join(out, "depth", name + ".png"))
        assoc.append(f"{name} rgb/{name}.png {name} depth/{name}.png")
        emitted_rgb, last_emit = t_pair, t_pair
        if len(assoc) % 50 == 0:
            print(f"  {len(assoc)} paires extraites (t = {t_pair:.1f} s)", flush=True)

    if info is None or not assoc:
        raise SystemExit("Aucune paire RGB/profondeur extraite ou camera_info absent.")

    with open(os.path.join(out, "associations.txt"), "w") as f:
        f.write("\n".join(assoc) + "\n")

    k = info.k
    write_yaml(os.path.join(out, "orbslam3_rgbd.yaml"), k[0], k[4], k[2], k[5],
               list(info.d), info.width, info.height, rate)

    T, frame, remark = find_camera_extrinsics(parents, info.header.frame_id)
    if T is None:
        print("ATTENTION : " + remark + ". Repères /tf_static trouvés :", sorted(parents))
        T = np.eye(4)
        frame = "(aucun - identité)"
    with open(os.path.join(out, "T_base_cam.json"), "w") as f:
        json.dump({"frame": frame, "remark": remark, "camera_info_frame": info.header.frame_id,
                   "T_base_cam": T.tolist()}, f, indent=2)

    dur = float(assoc[-1].split()[0]) - float(assoc[0].split()[0])
    print(f"OK : {len(assoc)} paires sur {dur:.1f} s de simulation ({len(assoc) / max(dur, 1e-9):.1f} Hz)")
    print(f"Caméra : fx={k[0]:.1f} fy={k[4]:.1f} cx={k[2]:.1f} cy={k[5]:.1f}  {info.width}x{info.height}")
    print(f"Extrinsèques : {frame} ({remark})")
    print(f"Translation base_footprint -> caméra (m) : {np.round(T[:3, 3], 3).tolist()}")


if __name__ == "__main__":
    main()
