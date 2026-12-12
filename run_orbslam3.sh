#!/usr/bin/env bash
# ORB-SLAM3 (RGB-D) sur un bag : extraction RGB-D -> ORB-SLAM3 -> évaluation (ATE, CPU, RAM).
#
# Usage : bash scripts/run_orbslam3.sh [bag]        (défaut : bag_cam)
# Prérequis : image Docker orbslam3:22.04 (bash scripts/build_orbslam3.sh), simulation rbot arrêtée.
# Résultats : results/orbslam3/ -> metrics.json, trajectory.csv, trajectory_plot.png, resources.csv, orbslam3.log
set -euo pipefail

BAG="${1:-bag_cam}"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAGS_DIR="${BAGS_DIR:-$HOME/rbot/maps/bags}"
ROS_IMAGE="rlai-bot:gazebo"
ORB_IMAGE="orbslam3:22.04"
DATA="$ROOT/orb_data"
OUT="$ROOT/results/orbslam3"
UIDGID="$(id -u):$(id -g)"

[ -d "$BAGS_DIR/$BAG" ] || { echo "Bag introuvable : $BAGS_DIR/$BAG" >&2; exit 1; }
mkdir -p "$OUT"

if [ -s "$DATA/associations.txt" ] && [ -s "$DATA/T_base_cam.json" ]; then
  echo "[1/3] Jeu de données déjà extrait ($DATA) : on le réutilise. (supprime orb_data/ pour refaire)"
else
  echo "[1/3] Extraction RGB-D du bag $BAG (quelques minutes, ~10 images/s)..."
  rm -rf "$DATA"
  docker run --rm --user "$UIDGID" -v "$ROOT":/work -v "$BAGS_DIR":/bags:ro "$ROS_IMAGE" \
    bash -lc "set +u; source /opt/ros/jazzy/setup.bash; python3 /work/scripts/extract_rgbd.py /bags/$BAG /work/orb_data 10"
fi

docker image inspect "$ORB_IMAGE" >/dev/null 2>&1 || { echo "Image $ORB_IMAGE absente : lance d'abord bash scripts/build_orbslam3.sh" >&2; exit 1; }
echo "[2/3] ORB-SLAM3 (rejeu à vitesse réelle : ~durée du bag + chargement du vocabulaire)..."
rm -f "$OUT/CameraTrajectory.txt" "$OUT/KeyFrameTrajectory.txt" "$OUT/resources.csv"
docker run --rm --user "$UIDGID" -v "$ROOT":/work "$ORB_IMAGE" bash -c '
  cd /work/results/orbslam3
  python3 /work/scripts/resource_monitor.py /work/results/orbslam3/resources.csv rgbd_tum &
  MON=$!
  sleep 2
  /opt/ORB_SLAM3/Examples/RGB-D/rgbd_tum /opt/ORB_SLAM3/Vocabulary/ORBvoc.txt \
      /work/orb_data/orbslam3_rgbd.yaml /work/orb_data /work/orb_data/associations.txt \
      > /work/results/orbslam3/orbslam3.log 2>&1 || echo "rgbd_tum a retourné une erreur (voir orbslam3.log)"
  kill -TERM $MON 2>/dev/null || true
  wait $MON 2>/dev/null || true
'
tail -n 15 "$OUT/orbslam3.log" || true

echo "[3/3] Évaluation (ATE vs vérité terrain)..."
docker run --rm --user "$UIDGID" -v "$ROOT":/work -v "$BAGS_DIR":/bags:ro "$ROS_IMAGE" \
  bash -lc "set +u; source /opt/ros/jazzy/setup.bash; python3 /work/scripts/evaluate_orb.py --bag /bags/$BAG --dir /work/results/orbslam3 --data /work/orb_data"

echo
echo "Terminé. Résultats dans : $OUT"
