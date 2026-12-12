#!/usr/bin/env bash
# Démo EN DIRECT pour la vidéo : ouvre RViz (via WSLg) pendant que le SLAM construit la carte
# en rejouant un bag enregistré. Tu enregistres la fenêtre RViz (Win+Alt+R ou OBS).
#
# Usage : cd ~/slam_tests && bash scripts/demo_live.sh <slam_toolbox|cartographer> [bag]
#   ex  : bash scripts/demo_live.sh slam_toolbox bag_auto
# Prérequis : la simulation rbot doit être arrêtée (docker compose down).
set -euo pipefail

if [ "${1:-}" = "--inner" ]; then
  ALGO="$2"; BAG="$3"
  set +u
  source /opt/ros/jazzy/setup.bash
  [ -f /ros2_ws/install/setup.bash ] && source /ros2_ws/install/setup.bash
  mkdir -p /tmp/demo
  case "$ALGO" in
    slam_toolbox)
      ros2 launch slam_toolbox online_async_launch.py slam_params_file:=/work/config/slam_toolbox_test.yaml use_sim_time:=true > /tmp/demo/slam.log 2>&1 < /dev/null & ;;
    cartographer)
      ros2 run cartographer_ros cartographer_node -configuration_directory /work/config -configuration_basename cartographer_2d.lua \
        --ros-args -p use_sim_time:=true -r odom:=/odometry/filtered -r scan:=/scan > /tmp/demo/carto.log 2>&1 < /dev/null &
      ros2 run cartographer_ros cartographer_occupancy_grid_node -resolution 0.05 -publish_period_sec 1.0 \
        --ros-args -p use_sim_time:=true > /tmp/demo/grid.log 2>&1 < /dev/null & ;;
    *) echo "algo inconnu : $ALGO"; exit 1 ;;
  esac
  RVIZ_CFG=/ros2_ws/install/rlai_mapping/share/rlai_mapping/rviz/mapping.rviz
  if [ -f "$RVIZ_CFG" ]; then
    rviz2 -d "$RVIZ_CFG" --ros-args -p use_sim_time:=true > /tmp/demo/rviz.log 2>&1 < /dev/null &
  else
    rviz2 --ros-args -p use_sim_time:=true > /tmp/demo/rviz.log 2>&1 < /dev/null &
  fi
  echo ">>> Fenêtre RViz ouverte. Prépare l'enregistrement (Win+Alt+R sur la fenêtre RViz)."
  echo ">>> Le rejeu démarre dans 20 s."
  sleep 20
  ros2 bag play "/bags/$BAG" --clock 100 --topics /tf /tf_static /scan /imu/data /diff_drive_controller/odom /odometry/filtered /gazebo/ground_truth/odom < /dev/null
  echo ">>> Rejeu terminé. Attends 5 s puis arrête l'enregistrement."
  sleep 5
  exit 0
fi

ALGO="${1:?usage: demo_live.sh <slam_toolbox|cartographer> [bag]}"; BAG="${2:-bag_auto}"
cd "$(dirname "$0")/.."
docker run --rm --user "$(id -u):$(id -g)" \
  -e DISPLAY="${DISPLAY:-:0}" -e WAYLAND_DISPLAY="${WAYLAND_DISPLAY:-wayland-0}" -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir -e PULSE_SERVER=/mnt/wslg/PulseServer \
  -e LIBGL_ALWAYS_SOFTWARE=1 -e HOME=/tmp \
  -v /tmp/.X11-unix:/tmp/.X11-unix -v /mnt/wslg:/mnt/wslg \
  -v "$PWD:/work" -v "$HOME/rbot/maps/bags:/bags:ro" \
  rlai-bot:gazebo bash /work/scripts/demo_live.sh --inner "$ALGO" "$BAG"
