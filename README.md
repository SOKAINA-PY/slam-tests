# slam-tests

SLAM comparison on the simulated robot **rbot** (ROS 2 Jazzy, Gazebo Harmonic).
Project: *Autonomous Mobile Robot with SLAM and Intelligent Navigation* (ENSA Agadir, MTA).

Robot and simulation: https://github.com/SOKAINA-PY/rbot

## Algorithms compared

| Category | Algorithm | Sensors |
|---|---|---|
| A. LiDAR 2D | SLAM Toolbox | LiDAR + odometry |
| A. LiDAR 2D | Cartographer | LiDAR + odometry |
| B. Visual SLAM | ORB-SLAM3 | RGB-D camera |
| C. RGB-D + LiDAR | RTAB-Map | RGB-D camera + LiDAR |

## Method

1. Drive the robot in Gazebo and record a rosbag2 (`scripts/record_bag.sh`).
2. Replay the same bag for each algorithm, so all of them see identical data.
3. Log the estimated trajectory (`scripts/trajectory_logger.py`) and CPU/RAM (`scripts/resource_monitor.py`).
4. Evaluate against the ground truth: ATE RMSE after SE(2) alignment (`scripts/evaluate.py`, `scripts/evaluate_orb.py`).
5. Compare everything (`scripts/compare.py`).

## Main results (ATE RMSE, lower is better)

Dataset `bag_auto` (42.4 m):

| Method | ATE RMSE (m) | CPU (%) | RAM (MB) |
|---|---|---|---|
| Odometry only | 1.020 | - | - |
| SLAM Toolbox | 0.010 | 15.9 | 69 |
| Cartographer | 0.299 | 47.4 | 93 |
| RTAB-Map (LiDAR) | 0.902 | 49.3 | 346 |

Dataset `bag_cam` (about 16 m):

| Method | ATE RMSE (m) | CPU (%) | RAM (MB) |
|---|---|---|---|
| Odometry only | 0.300 | - | - |
| SLAM Toolbox | 0.014 | 14.7 | 68 |
| Cartographer | 0.076 | 33.3 | 80 |
| RTAB-Map (LiDAR) | 0.275 | 45.7 | 212 |
| RTAB-Map (RGB-D) | 0.276 | 40.7 | 285 |

ORB-SLAM3 (dataset `bag_cam2`, 31 s, textured warehouse): longest tracked segment 0.186 m ATE,
82.4 % of frames tracked, 3 maps (tracking lost twice). Evaluated segment by segment because
ORB-SLAM3 starts a new map after each tracking loss.

## Repository layout

```
config/    SLAM Toolbox YAML and Cartographer Lua configuration
docker/    Dockerfile for ORB-SLAM3 (Ubuntu 22.04)
scripts/   run, record, evaluate, compare and video scripts
schemas/   ROS diagrams (architecture, TF tree, pipelines), .dot and .png
results/   trajectories, maps, resource logs, plots
```

## Quick start

```bash
# 1. SLAM Toolbox or Cartographer on a recorded bag
bash scripts/run_slam_toolbox.sh
bash scripts/run_cartographer.sh

# 2. ORB-SLAM3 (builds the Docker image first)
bash scripts/build_orbslam3.sh
bash scripts/run_orbslam3.sh

# 3. Evaluation and comparison
bash scripts/run_eval.sh
python3 scripts/compare.py

# 4. Demo video with RViz (needs WSLg or a display)
bash scripts/demo_live.sh slam_toolbox
```

Rosbags are not included (too large). Record your own with `scripts/record_bag.sh`.

## Requirements

Ubuntu 22.04 (WSL2 works), Docker, ROS 2 Jazzy image of rbot, Python 3 with numpy, matplotlib, ffmpeg.

## Authors

Soukaina and teammate, ENSA Agadir, Mechatronics and Automotive Technologies (MTA).
