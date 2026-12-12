#!/usr/bin/env bash
# Rejoue un bag ROS 2 et lance SLAM Toolbox dessus, puis sauvegarde la carte.
# Gazebo n'est PAS nécessaire : les données viennent du bag.
#
# Usage : bash scripts/run_slam_toolbox.sh [nom_du_bag]      (défaut : bag_lidar)
# Prérequis : la simulation rbot doit être arrêtée (docker compose down).

set -euo pipefail

BAG="${1:-bag_lidar}"
IMAGE="rlai-bot:gazebo"
NAME="slam_test"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"   # dossier slam_tests
BAGS_DIR="${BAGS_DIR:-$HOME/rbot/maps/bags}"
OUT="results/slam_toolbox"

if [ ! -d "$BAGS_DIR/$BAG" ]; then
  echo "Bag introuvable : $BAGS_DIR/$BAG" >&2
  exit 1
fi

mkdir -p "$ROOT/$OUT"
docker rm -f "$NAME" >/dev/null 2>&1 || true

# Container "vide" basé sur l'image de rbot (elle contient ROS 2 Jazzy + SLAM Toolbox)
docker run -d --rm --name "$NAME" --entrypoint sleep \
  -v "$ROOT":/work \
  -v "$BAGS_DIR":/bags:ro \
  "$IMAGE" infinity >/dev/null

docker exec -e BAG="$BAG" -e OUT="$OUT" "$NAME" bash -lc '
source /opt/ros/jazzy/setup.bash
[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash

echo "[1/4] Démarrage de SLAM Toolbox..."
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=/work/config/slam_toolbox_test.yaml use_sim_time:=true \
  > /work/$OUT/slam.log 2>&1 &
sleep 10

echo "[2/4] Rejeu du bag $BAG ..."
ros2 bag play /bags/$BAG --clock 100 \
  --topics /tf /tf_static /scan /imu/data /diff_drive_controller/odom /odometry/filtered /gazebo/ground_truth/odom

echo "[3/4] Pause de 5 s pour laisser SLAM finir..."
sleep 5

echo "[4/4] Sauvegarde de la carte..."
ros2 run nav2_map_server map_saver_cli -f /work/$OUT/map -t /map
'

docker rm -f "$NAME" >/dev/null 2>&1 || true
echo
echo "Terminé. Résultats dans : $ROOT/$OUT  (map.pgm, map.yaml, slam.log)"
