#!/usr/bin/env bash
# Fabrique results/<algo>/demo.mp4 (vidéo commentée) pour chaque algorithme déjà évalué.
# Usage : cd ~/slam_tests && bash scripts/make_videos.sh [bag]      (défaut : bag_auto)
# Prérequis : results/<algo>/trajectory.csv existe (run_eval.sh déjà lancé). Pas besoin de Gazebo.
set -euo pipefail
BAG="${1:-bag_auto}"
cd "$(dirname "$0")/.."
docker run --rm --user "$(id -u):$(id -g)" -v "$PWD:/work" -v "$HOME/rbot/maps/bags:/bags:ro" rlai-bot:gazebo bash -lc "
set +u; source /opt/ros/jazzy/setup.bash
for a in slam_toolbox:'SLAM Toolbox' cartographer:'Cartographer' rtabmap_scan:'RTAB-Map (LiDAR)' rtabmap:'RTAB-Map (RGB-D + LiDAR)'; do
  d=\${a%%:*}; n=\${a#*:}
  [ -f /work/results/\$d/trajectory.csv ] || { echo \"(ignoré : \$d)\"; continue; }
  python3 /work/scripts/make_demo_video.py --bag /bags/$BAG --dir /work/results/\$d --name \"\$n\" || echo \"ECHEC \$d\"
done"
# si le container n'a pas ffmpeg : sudo apt install -y ffmpeg, puis la commande affichée ci-dessus
for d in results/*/demo_frames; do
  [ -d "$d" ] || continue
  command -v ffmpeg >/dev/null || sudo apt install -y ffmpeg
  ffmpeg -y -loglevel error -framerate 20 -i "$d/f%05d.png" -c:v libx264 -pix_fmt yuv420p "$(dirname "$d")/demo.mp4" && rm -rf "$d"
done
ls -la results/*/demo.mp4
