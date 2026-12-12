#!/usr/bin/env bash
# Enregistre un bag AUTOMATIQUEMENT : active les contrôleurs, conduit le robot
# (explore.py) pendant N secondes simulées, arrête l'enregistrement et copie le bag.
#
# Prérequis : la simulation tourne déjà (terminal 1) :
#   cd ~/rbot && bash scripts/run_sim.sh --headless depth_camera_enabled:=false camera_processing_enabled:=false
# Attendre ~3 minutes après son démarrage.
#
# Usage : bash scripts/record_bag.sh [nom_du_bag] [durée_en_secondes_simulées]
#   ex. : bash scripts/record_bag.sh bag_auto 150

set -uo pipefail

BAG="${1:-bag_auto}"
DURATION="${2:-120}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BAGS_HOST="${BAGS_DIR:-$HOME/rbot/maps/bags}"
IN_BAGS="/ros2_ws/maps/bags"
ROS="source /opt/ros/jazzy/setup.bash"
TOPICS="/clock /tf /tf_static /scan /imu/data /diff_drive_controller/odom /odometry/filtered /gazebo/ground_truth/odom ${EXTRA_TOPICS:-}"

SIM="$(docker ps --format '{{.Names}}' | grep '^rlai_sim' | head -n1 || true)"
if [ -z "$SIM" ]; then
  echo "Aucune simulation en cours. Lance d'abord la simulation (terminal 1)." >&2
  exit 1
fi
echo "Container de simulation : $SIM"

echo "[1/5] Activation des contrôleurs (jusqu'à 5 minutes d'essais)..."
ok=0
for i in $(seq 1 30); do
  if docker exec "$SIM" bash -lc "$ROS; ros2 control switch_controllers --activate joint_state_broadcaster diff_drive_controller" >/dev/null 2>&1; then
    ok=1
    break
  fi
  sleep 10
done
docker exec "$SIM" bash -lc "$ROS; ros2 control list_controllers"
if [ "$ok" != "1" ]; then
  echo "Impossible d'activer les contrôleurs. Arrêt." >&2
  exit 1
fi
sleep 5

echo "[2/5] Démarrage de l'enregistrement : $BAG"
docker exec "$SIM" bash -lc "rm -rf $IN_BAGS/$BAG; mkdir -p $IN_BAGS"
docker exec -d "$SIM" bash -lc "$ROS; cd $IN_BAGS && exec ros2 bag record -o $BAG --use-sim-time --topics $TOPICS > /tmp/bag_record.log 2>&1"
sleep 15

echo "[3/5] Conduite automatique pendant $DURATION s simulées (patience : environ $((DURATION * 10 / 60)) minutes réelles)..."
docker exec -i "$SIM" bash -lc "$ROS; python3 - $DURATION" < "$HERE/explore.py"

echo "[4/5] Arrêt de l'enregistrement..."
docker exec "$SIM" bash -lc "pkill -INT -f 'ros2 bag record'" || true
for i in $(seq 1 30); do
  if docker exec "$SIM" test -f "$IN_BAGS/$BAG/metadata.yaml"; then
    break
  fi
  sleep 2
done
sleep 3

echo "[5/5] Copie du bag vers $BAGS_HOST/$BAG"
mkdir -p "$BAGS_HOST"
rm -rf "${BAGS_HOST:?}/$BAG"
docker cp "$SIM:$IN_BAGS/$BAG" "$BAGS_HOST/"
ls -la "$BAGS_HOST/$BAG"

echo
echo "Terminé. Vérifie le mouvement avec :"
echo "  docker run --rm --entrypoint bash -v $BAGS_HOST:/bags:ro -v $HOME/slam_tests:/work rlai-bot:gazebo -lc 'source /opt/ros/jazzy/setup.bash; python3 /work/scripts/analyse_bag.py /bags/$BAG'"
