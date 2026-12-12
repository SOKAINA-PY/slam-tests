#!/usr/bin/env bash
# Rejoue un bag sur UN algorithme SLAM, sauvegarde la carte, enregistre la trajectoire
# estimée + CPU/RAM, puis calcule l'erreur (ATE) par rapport à la vérité terrain.
# Usage : bash scripts/run_eval.sh <slam_toolbox|cartographer> [bag]     (bag par défaut : bag_auto)
# Prérequis : la simulation rbot doit être arrêtée (docker compose down).
set -euo pipefail

# ======================= PARTIE 2 : exécutée DANS le container =======================
if [ "${1:-}" = "--inner" ]; then
  ALGO="$2"; BAG="$3"
  OUT="/work/results/$ALGO"
  set +u
  source /opt/ros/jazzy/setup.bash
  [ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash

  MAP_TOPIC="/map"
  PLAY_TOPICS="/tf /tf_static /scan /imu/data /diff_drive_controller/odom /odometry/filtered /gazebo/ground_truth/odom"

  case "$ALGO" in
    slam_toolbox)
      NAME="SLAM Toolbox"
      PROCS="async_slam_toolbox_node"
      echo "[1/6] Démarrage de SLAM Toolbox..."
      ros2 launch slam_toolbox online_async_launch.py \
        slam_params_file:=/work/config/slam_toolbox_test.yaml use_sim_time:=true \
        > "$OUT/slam.log" 2>&1 < /dev/null &
      ;;
    cartographer)
      NAME="Cartographer"
      PROCS="cartographer_node cartographer_occupancy_grid_node"
      echo "[1/6] Démarrage de Cartographer..."
      ros2 run cartographer_ros cartographer_node \
        -configuration_directory /work/config -configuration_basename cartographer_2d.lua \
        --ros-args -p use_sim_time:=true -r odom:=/odometry/filtered -r scan:=/scan \
        > "$OUT/cartographer.log" 2>&1 < /dev/null &
      ros2 run cartographer_ros cartographer_occupancy_grid_node \
        -resolution 0.05 -publish_period_sec 1.0 --ros-args -p use_sim_time:=true \
        > "$OUT/occupancy_grid.log" 2>&1 < /dev/null &
      ;;
    rtabmap)
      NAME="RTAB-Map"
      PROCS="rtabmap"
      MAP_TOPIC="/rtabmap/map"
      PLAY_TOPICS="$PLAY_TOPICS /depth_camera/image_raw /depth_camera/depth /depth_camera/camera_info"
      echo "[1/6] Démarrage de RTAB-Map (RGB-D + LiDAR)..."
      ros2 launch rtabmap_launch rtabmap.launch.py \
        use_sim_time:=true frame_id:=base_footprint \
        rgb_topic:=/depth_camera/image_raw depth_topic:=/depth_camera/depth \
        camera_info_topic:=/depth_camera/camera_info \
        subscribe_scan:=true scan_topic:=/scan \
        visual_odometry:=false odom_topic:=/odometry/filtered \
        approx_sync:=true qos:=2 rviz:=false rtabmap_viz:=false \
        database_path:=/work/results/rtabmap/rtabmap.db \
        rtabmap_args:="--delete_db_on_start" \
        > "$OUT/rtabmap.log" 2>&1 < /dev/null &
      ;;
    rtabmap_scan)
      NAME="RTAB-Map (LiDAR seul)"
      PROCS="rtabmap"
      MAP_TOPIC="/rtabmap/map"
      echo "[1/6] Démarrage de RTAB-Map (LiDAR seul, ICP 2D)..."
      ros2 launch rtabmap_launch rtabmap.launch.py \
        use_sim_time:=true frame_id:=base_footprint \
        depth:=false subscribe_rgb:=false \
        subscribe_scan:=true scan_topic:=/scan \
        visual_odometry:=false odom_topic:=/odometry/filtered \
        approx_sync:=true qos:=1 rviz:=false rtabmap_viz:=false \
        database_path:=/work/results/rtabmap_scan/rtabmap.db \
        rtabmap_args:="--delete_db_on_start --Reg/Strategy 1 --Reg/Force3DoF true --Optimizer/Slam2D true --Grid/FromDepth false --Grid/Sensor 0 --Icp/VoxelSize 0.05 --RGBD/NeighborLinkRefining true --RGBD/ProximityBySpace true" \
        > "$OUT/rtabmap.log" 2>&1 < /dev/null &
      ;;
    *)
      echo "Algo inconnu : $ALGO" >&2; exit 1 ;;
  esac
  if [ "$MAP_TOPIC" = "/rtabmap/map" ]; then
    ros2 topic hz /rtabmap/map > /dev/null 2>&1 < /dev/null &
  fi
  sleep 10

  echo "[2/6] Démarrage de l'enregistreur de trajectoire + CPU/RAM..."
  python3 /work/scripts/trajectory_logger.py "$OUT" $PROCS \
    > "$OUT/logger.log" 2>&1 < /dev/null &
  LOGGER_PID=$!
  sleep 5

  echo "[3/6] Rejeu du bag $BAG (durée réelle = durée du bag)..."
  ros2 bag play "/bags/$BAG" --clock 100 --topics $PLAY_TOPICS < /dev/null

  if [ "$ALGO" = "cartographer" ]; then
    echo "[4/6] Fin de trajectoire (optimisation finale)..."
    timeout 30 ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" < /dev/null || true
    sleep 15
  else
    echo "[4/6] Pause de 5 s pour laisser SLAM finir..."
    sleep 5
  fi

  kill -TERM "$LOGGER_PID" 2>/dev/null || true
  wait "$LOGGER_PID" 2>/dev/null || true
  cat "$OUT/logger.log" || true

  if [ "$MAP_TOPIC" = "/rtabmap/map" ]; then
    timeout 30 ros2 service call /rtabmap/publish_map rtabmap_msgs/srv/PublishMap "{global_map: true, optimized: true, graph_only: false}" < /dev/null || true
    sleep 3
  fi

  echo "[5/6] Sauvegarde de la carte..."
  ros2 run nav2_map_server map_saver_cli -f "$OUT/map" -t "$MAP_TOPIC" < /dev/null || echo "ATTENTION : carte non sauvegardée"

  echo "[6/6] Calcul des métriques..."
  python3 /work/scripts/evaluate.py --bag "/bags/$BAG" --dir "$OUT" --name "$NAME"
  exit 0
fi

# ======================= PARTIE 1 : exécutée sur ta machine (Ubuntu) =======================
ALGO="${1:-}"
BAG="${2:-bag_auto}"
if [ "$ALGO" != "slam_toolbox" ] && [ "$ALGO" != "cartographer" ] && [ "$ALGO" != "rtabmap" ] && [ "$ALGO" != "rtabmap_scan" ]; then
  echo "Usage : bash scripts/run_eval.sh <slam_toolbox|cartographer|rtabmap|rtabmap_scan> [bag]" >&2
  exit 1
fi

IMAGE="rlai-bot:gazebo"
CONTAINER="eval_$ALGO"
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BAGS_DIR="${BAGS_DIR:-$HOME/rbot/maps/bags}"

if [ ! -d "$BAGS_DIR/$BAG" ]; then
  echo "Bag introuvable : $BAGS_DIR/$BAG" >&2
  exit 1
fi

mkdir -p "$ROOT/results/$ALGO"
docker rm -f "$CONTAINER" >/dev/null 2>&1 || true
docker run -d --rm --name "$CONTAINER" --entrypoint sleep \
  -v "$ROOT":/work -v "$BAGS_DIR":/bags:ro \
  "$IMAGE" infinity >/dev/null

trap 'docker rm -f "$CONTAINER" >/dev/null 2>&1 || true' EXIT

docker exec "$CONTAINER" bash -l /work/scripts/run_eval.sh --inner "$ALGO" "$BAG"

echo
echo "Terminé. Résultats dans : $ROOT/results/$ALGO"
