#!/usr/bin/env bash
# Compile l'image Docker "orbslam3:22.04" (ORB-SLAM3 + dépendances).
# Usage : bash scripts/build_orbslam3.sh
# Dure 30 à 60 minutes. NE FERME PAS la fenêtre (minimise-la). Le log est dans build_orbslam3.log.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
echo "Build lancé à $(date +%H:%M). Log : $ROOT/build_orbslam3.log"
docker build -t orbslam3:22.04 -f docker/Dockerfile.orbslam3 docker 2>&1 | tee build_orbslam3.log
echo "Terminé à $(date +%H:%M). Vérifie : docker images | grep orbslam3"
