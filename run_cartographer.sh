#!/usr/bin/env bash
# Rejoue un bag ROS 2 et lance Cartographer (2D) dessus, puis sauvegarde la carte.
# Usage : bash scripts/run_cartographer.sh [nom_du_bag]      (défaut : bag_auto)
set -euo pipefail

BAG="${1:-bag_auto}"
IMAGE="rlai-bot:gazebo"
NAME="carto_test"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAGS_DIR="${BAGS_DIR:-$HOME/rbot/maps/bags}"
OUT="results/cartographer"

if [ ! -d "$BAGS_DIR/$BAG" ]; then
  echo "Bag introuvable : $BAGS_DIR/$BAG" >&2
  exit 1
fi

mkdir -p "$ROOT/$OUT"
docker rm -f "$NAME" >/dev/null 2>&1 || true

docker run -d --rm --name "$NAME" --entrypoint sleep \
  -v "$ROOT":/work \
  -v "$BAGS_DIR":/bags:ro \
  "$IMAGE" infinity >/dev/null

docker exec -e BAG="$BAG" -e OUT="$OUT" "$NAME" bash -lc '
source /opt/ros/jazzy/setup.bash
[ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash

echo "[1/5] Démarrage de Cartographer..."
ros2 run cartographer_ros cartographer_node \
  -configuration_directory /work/config -configuration_basename cartographer_2d.lua \
  --ros-args -p use_sim_time:=true -r odom:=/odometry/filtered -r scan:=/scan \
  > /work/$OUT/cartographer.log 2>&1 &

ros2 run cartographer_ros cartographer_occupancy_grid_node \
  -resolution 0.05 -publish_period_sec 1.0 \
  --ros-args -p use_sim_time:=true \
  > /work/$OUT/occupancy_grid.log 2>&1 &
sleep 10

echo "[2/5] Rejeu du bag $BAG ..."
ros2 bag play /bags/$BAG --clock 100 \
  --topics /tf /tf_static /scan /imu/data /diff_drive_controller/odom /odometry/filtered /gazebo/ground_truth/odom

echo "[3/5] Fin de trajectoire (optimisation finale)..."
timeout 30 ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" || true
sleep 15

echo "[4/5] Sauvegarde de la carte..."
ros2 run nav2_map_server map_saver_cli -f /work/$OUT/map -t /map

echo "[5/5] Fait."
'

docker rm -f "$NAME" >/dev/null 2>&1 || true
echo
echo "Terminé. Résultats dans : $ROOT/$OUT  (map.pgm, map.yaml, *.log)"
