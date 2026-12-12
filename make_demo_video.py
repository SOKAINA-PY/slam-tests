#!/usr/bin/env python3
"""Fabrique une vidéo commentée (sous-titres en français) d'un test SLAM à partir des résultats.

Pour un algorithme déjà évalué (results/<algo>/ avec trajectory.csv, metrics.json, map.pgm...) :
  - à gauche : la carte construite, la vérité terrain (noir) et la trajectoire du SLAM (couleur) qui se dessinent ;
  - à droite : l'erreur instantanée (m) et la consommation CPU (%) ;
  - en bas : une phrase d'explication qui change avec l'avancement.

Usage (dans le container rlai-bot:gazebo, comme evaluate.py) :
    python3 /work/scripts/make_demo_video.py --bag /bags/bag_auto --dir /work/results/slam_toolbox --name "SLAM Toolbox"

Sortie : <dir>/demo.mp4 (si ffmpeg est dispo dans le container) ; sinon <dir>/demo_frames/*.png
et la commande ffmpeg à lancer sur Ubuntu (sudo apt install ffmpeg) est affichée.
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import evaluate as ev  # noqa: E402

COLORS = {"slam_toolbox": "#257de0", "cartographer": "#f47230", "rtabmap_scan": "#00b894",
          "rtabmap": "#f2a600", "orbslam3": "#ee7fac"}


def read_pgm(path):
    with open(path, "rb") as f:
        data = f.read()
    m = re.match(rb"P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s", data)
    w, h = int(m.group(1)), int(m.group(2))
    return np.frombuffer(data[m.end():m.end() + w * h], dtype=np.uint8).reshape(h, w)


def read_map(d):
    pgm, yml = os.path.join(d, "map.pgm"), os.path.join(d, "map.yaml")
    if not (os.path.exists(pgm) and os.path.exists(yml)):
        return None
    txt = open(yml).read()
    res = float(re.search(r"resolution:\s*([-\d.eE]+)", txt).group(1))
    ox, oy = [float(v) for v in re.search(r"origin:\s*\[([^\]]+)\]", txt).group(1).split(",")[:2]]
    img = read_pgm(pgm)
    h, w = img.shape
    return img, [ox, ox + w * res, oy, oy + h * res]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--dir", required=True)
    ap.add_argument("--name", default="SLAM")
    ap.add_argument("--color", default=None)
    ap.add_argument("--frames", type=int, default=480, help="nombre d'images de la vidéo (20 images/s)")
    ap.add_argument("--fps", type=int, default=20)
    ap.add_argument("--gt-csv", default=None, help="vérité terrain déjà extraite (t,x,y,yaw) ; sinon lue dans le bag")
    args = ap.parse_args()

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    algo = os.path.basename(args.dir.rstrip("/"))
    color = args.color or COLORS.get(algo, "#d62728")
    est = ev.read_csv_array(os.path.join(args.dir, "trajectory.csv"), 4)
    gt = ev.read_csv_array(args.gt_csv, 4) if args.gt_csv else ev.read_ground_truth(args.bag)
    stats, aligned, gt_xy = ev.evaluate(est, gt)
    est = est[np.argsort(est[:, 0])]
    est = est[(est[:, 0] >= gt[:, 0].min()) & (est[:, 0] <= gt[:, 0].max())]
    t = est[:, 0]
    err = np.linalg.norm(aligned - gt_xy, axis=1)

    # vérité terrain exprimée dans le repère de la carte du SLAM (inverse de l'alignement)
    r, tr = ev.align_se2(est[:, 1:3], gt_xy)
    gt_map = (gt_xy - tr) @ r          # = R^T (gt - t)
    est_map = est[:, 1:3]

    mp = read_map(args.dir)
    cpu_t = cpu = None
    res = os.path.join(args.dir, "resources.csv")
    if os.path.exists(res):
        a = ev.read_csv_array(res, 5)
        if len(a) > 2:
            a = a[1:]
            cpu, cpu_t = a[:, 2], a[:, 1]
            if cpu_t.max() < t.min() - 1 or cpu_t.max() <= 0:   # horloge simulée absente : on étale sur la durée
                cpu_t = np.linspace(t.min(), t.max(), len(cpu))

    out_frames = os.path.join(args.dir, "demo_frames")
    shutil.rmtree(out_frames, ignore_errors=True)
    os.makedirs(out_frames)

    n = len(t)
    nf = min(args.frames, max(n, 30))
    idx = np.unique(np.linspace(2, n - 1, nf).astype(int))
    hold = args.fps * 3
    allx = np.concatenate([gt_map[:, 0], est_map[:, 0]])
    ally = np.concatenate([gt_map[:, 1], est_map[:, 1]])
    pad = 1.0
    xlim, ylim = (allx.min() - pad, allx.max() + pad), (ally.min() - pad, ally.max() + pad)
    if mp is not None:
        xlim = (min(xlim[0], mp[1][0]), max(xlim[1], mp[1][1]))
        ylim = (min(ylim[0], mp[1][2]), max(ylim[1], mp[1][3]))
    cpu_txt = f"{stats['cpu_mean_percent_of_one_core']:.0f} %" if "cpu_mean_percent_of_one_core" in stats else "n/d"
    dist = stats["gt_path_length_m"]

    def caption(p):
        if p < 0.10:
            return "Départ : la carte est vide, le robot ne connaît pas encore l’environnement."
        if p < 0.50:
            return "Le robot avance : à chaque scan, le SLAM aligne les mesures sur la carte et corrige sa position."
        if p < 0.90:
            return "Trajectoire estimée (couleur) comparée à la vérité terrain de Gazebo (noir)."
        return f"Fin du parcours : ATE RMSE = {stats['ate_rmse_m']:.3f} m sur {dist:.1f} m, CPU moyen {cpu_txt}."

    total = len(idx) + hold
    for k in range(total):
        i = idx[min(k, len(idx) - 1)]
        p = (i + 1) / n if k < len(idx) else 1.0
        fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor="#F6F7F4")
        ax = fig.add_axes([0.04, 0.17, 0.52, 0.72])
        axe = fig.add_axes([0.62, 0.55, 0.35, 0.34])
        axc = fig.add_axes([0.62, 0.15, 0.35, 0.25])
        fig.text(0.04, 0.93, f"{args.name} · {os.path.basename(args.bag.rstrip('/'))}", fontsize=22, fontweight="bold", color="#0F2A3D")
        if mp is not None:
            ax.imshow(mp[0], cmap="gray", extent=mp[1], origin="upper", vmin=0, vmax=255, alpha=0.9)
        ax.plot(gt_map[:i + 1, 0], gt_map[:i + 1, 1], "-", color="black", lw=2.5, label="Vérité terrain")
        ax.plot(est_map[:i + 1, 0], est_map[:i + 1, 1], "-", color=color, lw=2.5, label=args.name)
        ax.plot(est_map[i, 0], est_map[i, 1], "o", color=color, ms=10, mec="black")
        ax.set_xlim(xlim)
        ax.set_ylim(ylim)
        ax.set_aspect("equal")
        ax.grid(alpha=0.3)
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.legend(loc="upper right", fontsize=11)
        axe.plot(t[:i + 1] - t[0], err[:i + 1], color=color, lw=2)
        axe.set_xlim(0, t[-1] - t[0])
        axe.set_ylim(0, max(err.max() * 1.1, 0.01))
        axe.set_title(f"Erreur instantanée : {err[i]:.3f} m", fontsize=14, loc="left")
        axe.set_xlabel("temps (s)")
        axe.set_ylabel("erreur (m)")
        axe.grid(alpha=0.3)
        if cpu is not None:
            sel = cpu_t <= t[i]
            axc.plot(cpu_t[sel] - t[0], cpu[sel], color="#444", lw=2)
            axc.set_xlim(0, t[-1] - t[0])
            axc.set_ylim(0, max(cpu.max() * 1.1, 1))
            axc.set_title(f"CPU (% d’un cœur) : {cpu[sel][-1] if sel.any() else 0:.0f}", fontsize=14, loc="left")
            axc.set_xlabel("temps (s)")
            axc.grid(alpha=0.3)
        else:
            axc.axis("off")
        fig.patches.append(plt.Rectangle((0, 0), 1, 0.09, transform=fig.transFigure, color="#0F2A3D"))
        fig.text(0.02, 0.03, caption(p), fontsize=18, color="white", va="center")
        fig.savefig(os.path.join(out_frames, f"f{k:05d}.png"))
        plt.close(fig)

    mp4 = os.path.join(args.dir, "demo.mp4")
    cmd = ["ffmpeg", "-y", "-framerate", str(args.fps), "-i", os.path.join(out_frames, "f%05d.png"),
           "-c:v", "libx264", "-pix_fmt", "yuv420p", "-preset", "veryfast", "-crf", "23", mp4]
    if shutil.which("ffmpeg"):
        subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        shutil.rmtree(out_frames, ignore_errors=True)
        print(f"Vidéo prête : {mp4}")
    else:
        print(f"ffmpeg absent dans le container : {total} images dans {out_frames}")
        print("Sur Ubuntu (hors container) : sudo apt install -y ffmpeg && " + " ".join(cmd).replace(args.dir, os.path.relpath(args.dir)))


if __name__ == "__main__":
    main()
