#!/usr/bin/env python3
"""Vidéo commentée d'ORB-SLAM3 : image caméra + état du suivi + trajectoire (segments) vs vérité terrain.

Usage (dans le container rlai-bot:gazebo) :
  python3 /work/scripts/make_orb_video.py --bag /bags/bag_cam2 --dir /work/results/orbslam3 --data /work/orb_data
Sortie : <dir>/demo.mp4 (ou <dir>/demo_frames/*.png si ffmpeg est absent du container).
"""
import argparse, os, shutil, subprocess, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import evaluate as ev  # noqa: E402
import evaluate_orb as eo  # noqa: E402

COLS = ["#d62728", "#1f77b4", "#2ca02c", "#9467bd", "#ff7f0e", "#8c564b"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--dir", required=True)
    ap.add_argument("--data", required=True)
    ap.add_argument("--name", default="ORB-SLAM3 (RGB-D)")
    ap.add_argument("--fps", type=int, default=12)
    ap.add_argument("--gt-csv", default=None)
    args = ap.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import matplotlib.image as mpimg

    est = ev.read_csv_array(os.path.join(args.dir, "trajectory.csv"), 4)
    gt = ev.read_csv_array(args.gt_csv, 4) if args.gt_csv else ev.read_ground_truth(args.bag)
    gt = gt[np.argsort(gt[:, 0])]
    tum = eo.read_tum(os.path.join(args.dir, "CameraTrajectory.txt"))
    tracked_t = tum[:, 0]

    frames = []
    with open(os.path.join(args.data, "associations.txt")) as f:
        for line in f:
            v = line.split()
            if len(v) >= 2 and not line.startswith("#"):
                frames.append((float(v[0]), os.path.join(args.data, v[1])))
    n = len(frames)

    # segments alignés séparément sur la vérité terrain
    segs = eo.split_segments(est)
    drawn = []   # (t, aligned_xy, color, k)
    for k, (a, b) in enumerate(segs):
        seg = est[a:b]
        seg = seg[(seg[:, 0] >= gt[0, 0]) & (seg[:, 0] <= gt[-1, 0])]
        if len(seg) < 3:
            continue
        g = ev.interp_positions(gt[:, 0], gt[:, 1:3], seg[:, 0])
        r, t = ev.align_se2(seg[:, 1:3], g)
        drawn.append((seg[:, 0], seg[:, 1:3] @ r.T + t, COLS[k % len(COLS)], k + 1))

    out_frames = os.path.join(args.dir, "demo_frames")
    shutil.rmtree(out_frames, ignore_errors=True)
    os.makedirs(out_frames)
    allxy = np.vstack([gt[:, 1:3]] + [d[1] for d in drawn]) if drawn else gt[:, 1:3]
    xlim = (allxy[:, 0].min() - 0.5, allxy[:, 0].max() + 0.5)
    ylim = (allxy[:, 1].min() - 0.5, allxy[:, 1].max() + 0.5)
    seen_tracked = 0
    nmaps = 1
    prev_ok = True
    fps = args.fps
    total = n + fps * 3
    for k in range(total):
        i = min(k, n - 1)
        ts, path = frames[i]
        ok = bool(np.any(np.abs(tracked_t - ts) < 1e-3))
        if k < n:
            seen_tracked += int(ok)
            if prev_ok is False and ok:
                nmaps += 1
            prev_ok = ok
        fig = plt.figure(figsize=(12.8, 7.2), dpi=100, facecolor="#F6F7F4")
        fig.text(0.03, 0.93, f"{args.name} · {os.path.basename(args.bag.rstrip('/'))}", fontsize=22, fontweight="bold", color="#0F2A3D")
        axi = fig.add_axes([0.03, 0.14, 0.46, 0.74])
        axi.imshow(mpimg.imread(path))
        axi.axis("off")
        col = "#1a9850" if ok else "#d73027"
        axi.text(0.02, 0.96, "SUIVI OK" if ok else "SUIVI PERDU", transform=axi.transAxes, fontsize=20, fontweight="bold",
                 color="white", va="top", bbox=dict(boxstyle="round", fc=col, ec="none"))
        axt = fig.add_axes([0.56, 0.14, 0.41, 0.74])
        g = gt[gt[:, 0] <= ts]
        axt.plot(g[:, 1], g[:, 2], "-", color="black", lw=2.5, label="Vérité terrain")
        for tt, xy, c, kk in drawn:
            m = tt <= ts
            if m.any():
                axt.plot(xy[m, 0], xy[m, 1], "--", color=c, lw=2.2, label=f"ORB-SLAM3 segment {kk}")
                if m[-1] and ok:
                    axt.plot(xy[m][-1, 0], xy[m][-1, 1], "o", color=c, ms=10, mec="black")
        axt.set_xlim(xlim); axt.set_ylim(ylim); axt.set_aspect("equal"); axt.grid(alpha=0.3)
        axt.set_xlabel("x (m)"); axt.set_ylabel("y (m)")
        axt.set_title("Chaque segment (nouvelle carte) aligné séparément", fontsize=13)
        axt.legend(fontsize=10, loc="best")
        fig.patches.append(plt.Rectangle((0, 0), 1, 0.09, transform=fig.transFigure, color="#0F2A3D"))
        p = (i + 1) / n
        if k >= n:
            msg = f"Fin : {100.0 * seen_tracked / n:.0f} % des images suivies, {nmaps} carte(s) créée(s) pendant le parcours."
        elif not ok:
            msg = "Suivi perdu : pas assez de points caractéristiques visibles. ORB-SLAM3 va recommencer sur une nouvelle carte."
        elif p < 0.3:
            msg = "ORB-SLAM3 suit des points caractéristiques (ORB) d’une image à l’autre pour estimer le mouvement."
        else:
            msg = f"Images suivies : {seen_tracked}/{i + 1} · cartes : {nmaps}. Si le décor manque de texture, le suivi est perdu."
        fig.text(0.02, 0.03, msg, fontsize=17, color="white", va="center")
        fig.savefig(os.path.join(out_frames, f"f{k:05d}.png"))
        plt.close(fig)

    mp4 = os.path.join(args.dir, "demo.mp4")
    cmd = ["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(fps), "-i", os.path.join(out_frames, "f%05d.png"),
           "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "23", mp4]
    if shutil.which("ffmpeg"):
        subprocess.run(cmd, check=True)
        shutil.rmtree(out_frames, ignore_errors=True)
        print("Vidéo prête :", mp4)
    else:
        print(f"ffmpeg absent du container : {total} images dans {out_frames}")


if __name__ == "__main__":
    main()
