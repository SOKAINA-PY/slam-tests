wsl -d Ubuntu-22.04
wsl --install -d Ubuntu-24.04
cd ~
lsb_release -a
sudo apt update && sudo apt upgrade -y
sudo apt install -y software-properties-common curl
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
source ~/.bashrc
echo $ROS_DISTRO
sudo apt install -y x11-apps
sudo apt update
sudo apt install -y ros-humble-desktop ros-dev-tools
source ~/.bashrc
echo $ROS_DISTRO
xeyes
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
cat /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install -y ros-humble-desktop ros-dev-tools
source ~/.bashrc
echo $ROS_DISTRO
rviz2
sudo apt install -y ros-humble-gazebo-ros-pkgs ros-humble-turtlebot3-gazebo
cd ~/slam_ws
rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
mkdir -p ~/slam_ws/src
cd ~/slam_ws/src
git clone https://github.com/SOKAINA-PY/rbot.git
ls ~/slam_ws/src/rbot
cat ~/slam_ws/src/rbot/README.md
find ~/slam_ws/src/rbot -name "*.launch.py"
cd ~/slam_ws
sudo rosdep init
wsl --install -d Ubuntu-24.04
wsl --list --onlinewsl --list --online
wsl --install -d Ubuntu-24.04
cd ~/slam_ws/src/rbot
ls
ls docker scripts 2>/dev/null
docker run hello-world
sudo service docker start
newgrp docker
w
sudo docker run hello-world
sudo usermod -aG docker soukaina
sudo docker ps --format "table {{.Names}}\t{{.Status}}"
sudo docker exec -it rlai_sim_mapping bash -c ". /opt/ros/jazzy/setup.bash && . /ros2_ws/install/setup.bash && timeout 30 ros2 topic echo /diff_drive_controller/odom --field pose.pose.position"
sudo docker exec -it rlai_sim_mapping bash -c ". /opt/ros/jazzy/setup.bash && . /ros2_ws/install/setup.bash && ros2 topic list | grep -E 'odom|cmd_vel' && ros2 topic info /diff_drive_controller/cmd_vel && ros2 lifecycle get /velocity_smoother"
sudo docker exec -it rlai_sim_mapping bash -c ". /opt/ros/jazzy/setup.bash && . /ros2_ws/install/setup.bash && timeout 40 ros2 topic pub -r 20 /diff_drive_controller/cmd_vel geometry_msgs/msg/TwistStamped '{twist: {linear: {x: 0.3}}}'"
sudo docker exec -it rlai_sim_mapping bash -c ". /opt/ros/jazzy/setup.bash && . /ros2_ws/install/setup.bash && timeout 40 ros2 topic echo /diff_drive_controller/odom --field pose.pose.position"
sudo service docker startsudo service docker start
sudo service docker start
sudo docker images
sudo apt install -y docker.io
sudo docker run --user root --name rlai_install rlai-bot:gazebo bash -c "apt-get update && apt-get install -y ros-jazzy-cartographer-ros ros-jazzy-rtabmap-ros"
sudo docker commit rlai_install rlai-bot:gazebo && sudo docker rm rlai_install
sudo docker run --user root --name rlai_install rlai-bot:gazebo bash -c "apt-get update && apt-get install -y ros-jazzy-cartographer-ros ros-jazzy-rtabmap-ros"
sudo docker commit rlai_install rlai-bot:gazebo && sudo docker rm rlai_install
sudo docker run --rm rlai-bot:gazebo bash -c ". /opt/ros/jazzy/setup.bash && ros2 pkg list | grep -i -E 'cartographer|rtabmap'"
cd ~/slam_ws/src/rbot && sudo docker compose -f docker/docker-compose.yml down && sudo RLAI_GZ_HEADLESS=true docker compose -f docker/docker-compose.yml up sim
cat > ~/slam_ws/src/rbot/maps/carto_2d.lua << 'EOF'
include "map_builder.lua"
include "trajectory_builder.lua"
options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  tracking_frame = "base_footprint",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
  use_pose_extrapolator = true,
  use_odometry = false,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,
  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}
MAP_BUILDER.use_trajectory_builder_2d = true
TRAJECTORY_BUILDER_2D.use_imu_data = false
TRAJECTORY_BUILDER_2D.min_range = 0.12
TRAJECTORY_BUILDER_2D.max_range = 12.
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1
return options
EOF

sudo docker run --rm -it --network host --ipc host -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -v ~/slam_ws/src/rbot/maps:/ros2_ws/maps rlai-bot:gazebo bash -c ". /opt/ros/jazzy/setup.bash && (ros2 run cartographer_ros cartographer_occupancy_grid_node -resolution 0.05 --ros-args -p use_sim_time:=true &) && ros2 run cartographer_ros cartographer_node -configuration_directory /ros2_ws/maps -configuration_basename carto_2d.lua --ros-args -p use_sim_time:=true"
sudo docker run --rm -it --network host --ipc host -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -v ~/slam_ws/src/rbot/maps:/ros2_ws/maps rlai-bot:gazebo bash -c ". /opt/ros/jazzy/setup.bash && (ros2 run cartographer_ros cartographer_occupancy_grid_node -resolution 0.05 --ros-args -p use_sim_time:=true &) && ros2 run cartographer_ros cartographer_node -configuration_directory /ros2_ws/maps -configuration_basename carto_2d.lua --ros-args -p use_sim_time:=true"sudo docker run --rm -it --network host --ipc host -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -v ~/slam_ws/src/rbot/maps:/ros2_ws/maps rlai-bot:gazebo bash -c ". /opt/ros/jazzy/setup.bash && (ros2 run cartographer_ros cartographer_occupancy_grid_node -resolution 0.05 --ros-args -p use_sim_time:=true &) && ros2 run cartographer_ros cartographer_node -configuration_directory /ros2_ws/maps -configuration_basename carto_2d.lua --ros-args -p use_sim_time:=true"
cd ~/slam_ws/src/rbot && sudo RLAI_GZ_HEADLESS=true docker compose -f docker/docker-compose.yml up sim
cd ~/rbot
bash scripts/rtf.sh rlai_sim 5
wsl -d Ubuntu-22.04 -u root -e echo ok
cd ~/rbot
docker compose -f docker/docker-compose.yml down
echo "=================== ANALYSE DU BAG ==================="
docker run --rm --entrypoint bash   -v ~/rbot/maps/bags:/bags:ro -v ~/slam_tests:/work   rlai-bot:gazebo -lc 'source /opt/ros/jazzy/setup.bash
python3 /work/scripts/analyse_bag.py /bags/bag_lidar2'
echo "=================== SLAM TOOLBOX ==================="
cd ~/slam_tests
bash scripts/run_slam_toolbox.sh bag_lidar2cd ~/rbot
docker compose -f docker/docker-compose.yml down
echo "=================== ANALYSE DU BAG ==================="
docker run --rm --entrypoint bash   -v ~/rbot/maps/bags:/bags:ro -v ~/slam_tests:/work   rlai-bot:gazebo -lc 'source /opt/ros/jazzy/setup.bash
python3 /work/scripts/analyse_bag.py /bags/bag_lidar2'
echo "=================== SLAM TOOLBOX ==================="
cd ~/slam_tests
bash scripts/run_slam_toolbox.sh bag_lidar2
cd ~/slam_tests/results/slam_toolbox
convert map.pgm -fuzz 1% -trim +repage map_recadree.png
explorer.exe .
docker run --rm --entrypoint bash   -v ~/rbot/maps/bags:/bags:ro -v ~/slam_tests:/work   rlai-bot:gazebo -lc 'source /opt/ros/jazzy/setup.bash
python3 /work/scripts/analyse_bag.py /bags/bag_lidar2'
docker run --rm --entrypoint bash   -v ~/rbot/maps/bags:/bags:ro -v ~/slam_tests:/work   rlai-bot:gazebo -lc 'source /opt/ros/jazzy/setup.bash
python3 /work/scripts/analyse_bag.py /bags/bag_lidar2'
cat > ~/slam_tests/scripts/analyse_bag.py << 'EOF'
#!/usr/bin/env python3
"""Analyse rapide d'un bag rbot : combien le robot a-t-il bougé, et que voit le LiDAR ?

Usage (dans un container ROS 2 Jazzy) :
    python3 analyse_bag.py /bags/bag_lidar
"""
import math
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def main(bag_path):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag_path, storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    odom_cls = get_message(types["/gazebo/ground_truth/odom"])
    scan_cls = get_message(types["/scan"])

    poses = []                 # (t, x, y, yaw) vérité terrain
    n_scans = 0
    scan_info = None
    hit_count = 0
    beam_count = 0
    hit_ranges = []

    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic == "/gazebo/ground_truth/odom":
            m = deserialize_message(data, odom_cls)
            p = m.pose.pose.position
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            poses.append((stamp * 1e-9, p.x, p.y, yaw))
        elif topic == "/scan":
            m = deserialize_message(data, scan_cls)
            n_scans += 1
            if scan_info is None:
                scan_info = (m.range_min, m.range_max, len(m.ranges),
                             math.degrees(m.angle_max - m.angle_min))
            for r in m.ranges:
                beam_count += 1
                if math.isfinite(r) and m.range_min < r < m.range_max - 1e-3:
                    hit_count += 1
                    hit_ranges.append(r)

    print("=== VÉRITÉ TERRAIN (/gazebo/ground_truth/odom) ===")
    if len(poses) < 2:
        print("Pas assez de poses.")
    else:
        path = 0.0
        rot = 0.0
        for a, b in zip(poses, poses[1:]):
            path += math.hypot(b[1] - a[1], b[2] - a[2])
            d = b[3] - a[3]
            d = math.atan2(math.sin(d), math.cos(d))
            rot += abs(d)
        x0, y0 = poses[0][1], poses[0][2]
        x1, y1 = poses[-1][1], poses[-1][2]
        far = max(math.hypot(p[1] - x0, p[2] - y0) for p in poses)
        print(f"Durée simulée            : {poses[-1][0] - poses[0][0]:.1f} s")
        print(f"Départ  (x, y)           : ({x0:.2f}, {y0:.2f}) m")
        print(f"Arrivée (x, y)           : ({x1:.2f}, {y1:.2f}) m")
        print(f"Distance parcourue       : {path:.2f} m")
        print(f"Distance max du départ   : {far:.2f} m")
        print(f"Distance départ-arrivée  : {math.hypot(x1 - x0, y1 - y0):.2f} m")
        print(f"Rotation totale          : {math.degrees(rot):.0f} degrés")

    print()
    print("=== LIDAR (/scan) ===")
    if scan_info is None:
        print("Aucun scan.")
    else:
        rmin, rmax, nb, fov = scan_info
        print(f"Scans                    : {n_scans}")
        print(f"Portée du capteur        : {rmin:.2f} à {rmax:.2f} m")
        print(f"Rayons par scan          : {nb} (champ de vue {fov:.0f} degrés)")
        print(f"Rayons qui touchent qqch : {100.0 * hit_count / max(beam_count, 1):.1f} %")
        if hit_ranges:
            hit_ranges.sort()
            print(f"Distance des obstacles   : médiane {hit_ranges[len(hit_ranges) // 2]:.2f} m, "
                  f"max {hit_ranges[-1]:.2f} m")


if __name__ == "__main__":
    if len(sys.argv) != 2:
        print(__doc__)
        sys.exit(1)
    main(sys.argv[1])
EOF

ls -la ~/slam_tests/scripts/
docker run --rm --entrypoint bash   -v ~/rbot/maps/bags:/bags:ro -v ~/slam_tests:/work   rlai-bot:gazebo -lc 'source /opt/ros/jazzy/setup.bash
python3 /work/scripts/analyse_bag.py /bags/bag_lidar2'
²²²²
tail -n 25 ~/slam_tests/results/slam_toolbox/slam.log
SIM=$(docker ps --format '{{.Names}}' | grep '^rlai_sim' | head -n1)
docker exec "$SIM" bash -lc 'source /opt/ros/jazzy/setup.bash
ros2 control list_controllers
ros2 control switch_controllers --activate joint_state_broadcaster diff_drive_controller
sleep 3
ros2 control list_controllers
echo "Avant :"; ros2 topic echo /gazebo/ground_truth/odom --once --field pose.pose.position
timeout 60 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{header: {frame_id: base_link}, twist: {linear: {x: 0.3}}}" > /dev/null
echo "Après :"; ros2 topic echo /gazebo/ground_truth/odom --once --field pose.pose.position'
cd ~/rbot
docker compose -f docker/docker-compose.yml run --rm teleop
while sleep 20; do   free=$(df -BG --output=avail /mnt/c | tail -1 | tr -dc 0-9);   echo "C: libre = ${free} Go";   if [ "$free" -lt 2 ]; then     docker exec rlai_sim pkill -INT -f 'ros2 bag record';     echo "STOP : disque presque plein"; break;   fi; done
docker exec rlai_sim bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 topic list | grep depth_camera'
docker ps --format '{{.Names}}'
docker exec rlai_sim bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 topic list | grep depth_camera'
sudo service docker start
cd ~/rbot
bash scripts/run_sim.sh --headless depth_camera_enabled:=true camera_processing_enabled:=false
touch ~/test && echo "ECRITURE OK" && rm ~/test
sudo service docker start
ls ~/slam_tests/results ~/rbot/maps/bags
docker ps -a
docker run --rm --entrypoint bash rlai-bot:gazebo -lc 'source /opt/ros/jazzy/setup.bash; ros2 launch rtabmap_launch rtabmap.launch.py -s 2>&1 | grep -iE "rviz|viz|database_path|rtabmap_args|visual_odometry|odom_topic|subscribe_scan|approx_sync|qos|use_sim_time|frame_id"'
mkdir -p ~/rbot/maps/bags
docker cp rlai_sim:/ros2_ws/maps/bags/bag_cam ~/rbot/maps/bags/
ls -la ~/rbot/maps/bags/bag_cam
docker run --rm --entrypoint bash -v ~/rbot/maps/bags:/bags:ro rlai-bot:gazebo -lc 'source /opt/ros/jazzy/setup.bash; ros2 bag info /bags/bag_cam'
rm -rf ~/rbot/maps/bags/bag_cam
docker rm rlai_sim
docker run --rm --entrypoint bash rlai-bot:gazebo -lc 'source /opt/ros/jazzy/setup.bash; ros2 launch rtabmap_launch rtabmap.launch.py -s 2>&1 | grep -iE -A2 "^    .(depth|subscribe_rgb|subscribe_rgbd|rgbd_sync|stereo|icp_odometry|odom_frame_id|namespace)."'
sudo service docker start
bash scripts/run_eval.sh rtabmap_scan bag_auto
cd ~/slam_tests
python3 - <<'PYEOF'
import re
p = "scripts/run_eval.sh"
s = open(p).read()

if "PLAY_TOPICS" not in s:
    s = s.replace('''  case "$ALGO" in
    slam_toolbox)''', '''  PLAY_TOPICS="/tf /tf_static /scan /imu/data /diff_drive_controller/odom /odometry/filtered /gazebo/ground_truth/odom"

  case "$ALGO" in
    slam_toolbox)''', 1)
    s = s.replace('''  ros2 bag play "/bags/$BAG" --clock 100 \\
    --topics /tf /tf_static /scan /imu/data /diff_drive_controller/odom /odometry/filtered /gazebo/ground_truth/odom \\
    < /dev/null''', '''  ros2 bag play "/bags/$BAG" --clock 100 --topics $PLAY_TOPICS < /dev/null''', 1)

new_cases = ""
if "    rtabmap)" not in s:
    new_cases += '''    rtabmap)
      NAME="RTAB-Map"
      PROCS="rtabmap"
      PLAY_TOPICS="$PLAY_TOPICS /depth_camera/image_raw /depth_camera/depth /depth_camera/camera_info"
      echo "[1/6] Démarrage de RTAB-Map (RGB-D + LiDAR)..."
      ros2 launch rtabmap_launch rtabmap.launch.py \\
        use_sim_time:=true frame_id:=base_footprint \\
        rgb_topic:=/depth_camera/image_raw depth_topic:=/depth_camera/depth \\
        camera_info_topic:=/depth_camera/camera_info \\
        subscribe_scan:=true scan_topic:=/scan \\
        visual_odometry:=false odom_topic:=/odometry/filtered \\
        approx_sync:=true qos:=1 rviz:=false rtabmap_viz:=false \\
        database_path:=/work/results/rtabmap/rtabmap.db \\
        rtabmap_args:="--delete_db_on_start" \\
        > "$OUT/rtabmap.log" 2>&1 < /dev/null &
      ;;
'''
if "    rtabmap_scan)" not in s:
    new_cases += '''    rtabmap_scan)
      NAME="RTAB-Map (LiDAR seul)"
      PROCS="rtabmap"
      echo "[1/6] Démarrage de RTAB-Map (LiDAR seul, ICP 2D)..."
      ros2 launch rtabmap_launch rtabmap.launch.py \\
        use_sim_time:=true frame_id:=base_footprint \\
        depth:=false subscribe_rgb:=false \\
        subscribe_scan:=true scan_topic:=/scan \\
        visual_odometry:=false odom_topic:=/odometry/filtered \\
        approx_sync:=true qos:=1 rviz:=false rtabmap_viz:=false \\
        database_path:=/work/results/rtabmap_scan/rtabmap.db \\
        rtabmap_args:="--delete_db_on_start --Reg/Strategy 1 --Reg/Force3DoF true --Optimizer/Slam2D true --Grid/FromDepth false --Icp/VoxelSize 0.05" \\
        > "$OUT/rtabmap.log" 2>&1 < /dev/null &
      ;;
'''
if new_cases:
    s = s.replace('''    *)
      echo "Algo inconnu''', new_cases + '''    *)
      echo "Algo inconnu''', 1)

s = re.sub(r'^if \[ "\$ALGO" != "slam_toolbox" \].*then\n  echo "Usage :.*\n',
           'if [ "$ALGO" != "slam_toolbox" ] && [ "$ALGO" != "cartographer" ] && [ "$ALGO" != "rtabmap" ] && [ "$ALGO" != "rtabmap_scan" ]; then\n'
           '  echo "Usage : bash scripts/run_eval.sh <slam_toolbox|cartographer|rtabmap|rtabmap_scan> [bag]" >&2\n',
           s, count=1, flags=re.M)
open(p, "w").write(s)
PYEOF

sed -i 's|"cartographer", "rtabmap", "orbslam3"\]|"cartographer", "rtabmap_scan", "rtabmap", "orbslam3"]|' scripts/compare.py
bash -n scripts/run_eval.sh && grep -c "rtabmap_scan" scripts/run_eval.sh scripts/compare.py
docker ps
cd ~/slam_tests
bash scripts/run_eval.sh rtabmap_scan bag_auto
head -n 30 ~/slam_tests/results/rtabmap_scan/rtabmap.log
cd ~/slam_tests
sed -i 's|^  PLAY_TOPICS="/tf|  MAP_TOPIC="/map"\n  PLAY_TOPICS="/tf|' scripts/run_eval.sh
sed -i 's|^      PROCS="rtabmap"$|      PROCS="rtabmap"\n      MAP_TOPIC="/rtabmap/map"|' scripts/run_eval.sh
sed -i 's|-f "\$OUT/map" -t /map < /dev/null|-f "$OUT/map" -t "$MAP_TOPIC" < /dev/null \|\| echo "ATTENTION : carte non sauvegardée"|' scripts/run_eval.sh
bash -n scripts/run_eval.sh && grep -n "MAP_TOPIC" scripts/run_eval.sh
bash scripts/run_eval.sh rtabmap_scan bag_auto
cd ~/slam_tests
sed -i 's|--Grid/FromDepth false --Icp/VoxelSize 0.05"|--Grid/FromDepth false --Grid/Sensor 0 --Icp/VoxelSize 0.05 --RGBD/NeighborLinkRefining true --RGBD/ProximityBySpace true"|' scripts/run_eval.sh
bash -n scripts/run_eval.sh && grep -c "NeighborLinkRefining" scripts/run_eval.sh
bash scripts/run_eval.sh rtabmap_scan bag_auto
cd ~/slam_tests/results/rtabmap_scan
ls -la
grep -iE "warn|error|fail|no data|not received|drop" rtabmap.log | sed -E 's/\[[0-9.]+\]//' | sort | uniq -c | sort -rn | head -15
cd ~/slam_tests
python3 - <<'PYEOF'
p = "scripts/run_eval.sh"
s = open(p).read()
if "publish_map" not in s:
    old = '''  sleep 10

  echo "[2/6]'''
    new = '''  if [ "$MAP_TOPIC" = "/rtabmap/map" ]; then
    ros2 topic hz /rtabmap/map > /dev/null 2>&1 < /dev/null &
  fi
  sleep 10

  echo "[2/6]'''
    assert old in s
    s = s.replace(old, new, 1)
    old = '''  echo "[5/6] Sauvegarde de la carte..."'''
    new = '''  if [ "$MAP_TOPIC" = "/rtabmap/map" ]; then
    timeout 30 ros2 service call /rtabmap/publish_map rtabmap_msgs/srv/PublishMap "{global_map: true, optimized: true, graph_only: false}" < /dev/null || true
    sleep 3
  fi

  echo "[5/6] Sauvegarde de la carte..."'''
    assert old in s
    s = s.replace(old, new, 1)
open(p, "w").write(s)
PYEOF

bash -n scripts/run_eval.sh && grep -c "publish_map\|topic hz" scripts/run_eval.sh
bash scripts/run_eval.sh rtabmap_scan bag_auto
cd ~/slam_tests/results/rtabmap_scan
convert map.pgm -fuzz 1% -trim +repage ~/slam_tests/rtabmap_map.png
ls -la ~/slam_tests/rtabmap_map.png
cd ~/slam_tests
docker run --rm --entrypoint bash -v ~/slam_tests:/work rlai-bot:gazebo -lc 'source /opt/ros/jazzy/setup.bash; python3 /work/scripts/compare.py /work/results'
cd ~/slam_tests/results
for a in slam_toolbox cartographer rtabmap_scan; do convert $a/map.pgm -fuzz 1% -trim +repage /tmp/$a.png; done
montage -label "SLAM Toolbox" /tmp/slam_toolbox.png -label "Cartographer" /tmp/cartographer.png -label "RTAB-Map (LiDAR)" /tmp/rtabmap_scan.png -tile 3x1 -geometry 400x400+10+10 -background white ~/slam_tests/comparaison_cartes.png
ls -la ~/slam_tests/comparaison_cartes.png
mkdir -p /mnt/c/Users/soukaina/Desktop/slam_results
cp ~/slam_tests/comparaison_cartes.png /mnt/c/Users/soukaina/Desktop/slam_results/
cp ~/slam_tests/results/comparison.png ~/slam_tests/results/comparison.md ~/slam_tests/results/comparison.csv /mnt/c/Users/soukaina/Desktop/slam_results/
for a in slam_toolbox cartographer rtabmap_scan odometry_only; do mkdir -p /mnt/c/Users/soukaina/Desktop/slam_results/$a; cp ~/slam_tests/results/$a/{map.pgm,map.yaml,metrics.json,trajectory_plot.png,trajectory.csv,resources.csv} /mnt/c/Users/soukaina/Desktop/slam_results/$a/ 2>/dev/null; done
ls /mnt/c/Users/soukaina/Desktop/slam_results
df -h /mnt/c | tail -1
sudo service docker start
docker ps --format '{{.Names}}'
docker exec rlai_sim bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 topic list | grep depth_camera'
sudo service docker start
docker ps --format '{{.Names}}'
docker exec rlai_sim bash -lc 'source /opt/ros/jazzy/setup.bash; ros2 topic list | grep depth_camera'
while sleep 20; do   free=$(df -BG --output=avail /mnt/c | tail -1 | tr -dc 0-9);   echo "C: libre = ${free} Go";   if [ "$free" -lt 3 ]; then     docker exec rlai_sim pkill -INT -f 'ros2 bag record';     echo "STOP : disque presque plein"; break;   fi; done
docker ps --format '{{.Names}}'
cd ~/slam_tests
EXTRA_TOPICS="/depth_camera/image_raw /depth_camera/depth /depth_camera/camera_info" bash scripts/record_bag.sh bag_cam 60
ls -la ~/rbot/maps/bags/bag_cam
df -h /mnt/c | tail -1
docker ps -a --format '{{.Names}}  {{.Status}}'
ls -la ~/rbot/maps/bags/
df -h /mnt/c | tail -1
cd ~/rbot
bash scripts/run_sim.sh --headless depth_camera_enabled:=true camera_processing_enabled:=false
docker compose -f ~/rbot/docker/docker-compose.yml down
docker run --rm --entrypoint bash -v ~/rbot/maps/bags:/bags:ro rlai-bot:gazebo -lc 'source /opt/ros/jazzy/setup.bash; ros2 bag info /bags/bag_cam | head -30'
cd ~/slam_tests
python3 - <<'PYEOF'
import re
p = "scripts/run_eval.sh"
s = open(p).read()
m = re.search(r'(    rtabmap\)\n.*?)(    rtabmap_scan\))', s, flags=re.S)
assert m, "bloc rtabmap introuvable"
block = m.group(1)
s = s.replace(block, block.replace("qos:=1", "qos:=2"), 1)
open(p, "w").write(s)
PYEOF

bash -n scripts/run_eval.sh && grep -n "qos:=" scripts/run_eval.sh
bash scripts/run_eval.sh rtabmap bag_cam
cd ~/slam_tests
cp -r results results_bag_auto
bash scripts/run_eval.sh slam_toolbox bag_cam && bash scripts/run_eval.sh cartographer bag_cam && bash scripts/run_eval.sh rtabmap_scan bag_cam
docker run --rm --entrypoint bash -v ~/slam_tests:/work -v ~/rbot/maps/bags:/bags:ro rlai-bot:gazebo -lc 'source /opt/ros/jazzy/setup.bash; cd /work/scripts && python3 odom_baseline.py --bag /bags/bag_cam --dir /work/results/odometry_only && python3 compare.py /work/results'
cd ~/slam_tests/results/rtabmap
convert map.pgm -fuzz 1% -trim +repage ~/slam_tests/rtabmap_rgbd_map.png
mkdir -p /mnt/c/Users/soukaina/Desktop/slam_results_bag_cam
cp -r ~/slam_tests/results/{slam_toolbox,cartographer,rtabmap,rtabmap_scan,odometry_only} /mnt/c/Users/soukaina/Desktop/slam_results_bag_cam/ 2>/dev/null
cp ~/slam_tests/results/comparison.* /mnt/c/Users/soukaina/Desktop/slam_results_bag_cam/
echo $DISPLAY
ls /mnt/wslg | head -3
python3 -m zipfile -e "$(ls -t /mnt/c/Users/soukaina/Downloads/orbslam3_pack*.zip | head -1)" ~/slam_tests && ls ~/slam_tests/scripts | grep -i orb
cd ~/slam_tests && bash scripts/build_orbslam3.sh
df -h /mnt/c | tail -1; free -m | head -2; docker ps -a --format '{{.Names}}  {{.Status}}'; docker system df
docker container prune -f && docker builder prune -af && docker system df
df -h /mnt/c | tail -1
cd ~/rbot && bash scripts/run_sim.sh --headless world:=demo_warehouse_visual
cd ~
python3 -m zipfile -e /mnt/c/Users/soukaina/Downloads/video_pack.zip ~/slam_tests
cd ~/slam_tests && bash scripts/make_videos.sh bag_auto
cd ~
python3 -m zipfile -e /mnt/c/Users/soukaina/Downloads/demo_live.zip ~/slam_tests
cd ~/rbot && docker compose down
cd ~/slam_tests && bash scripts/demo_live.sh slam_toolbox bag_auto
cd ~/slam_tests && docker run --rm -e DISPLAY=${DISPLAY:-:0} -e WAYLAND_DISPLAY=${WAYLAND_DISPLAY:-wayland-0} -e XDG_RUNTIME_DIR=/mnt/wslg/runtime-dir -v /tmp/.X11-unix:/tmp/.X11-unix -v /mnt/wslg:/mnt/wslg rlai-bot:gazebo bash -lc "source /opt/ros/jazzy/setup.bash; rviz2" 2>&1 | tail -15
cd ~/slam_tests && bash scripts/demo_live.sh slam_toolbox bag_auto
ffmpeg -f x11grab -framerate 30 -video_size 1920x1080 -i :0.0 -c:v libx264 -preset veryfast -crf 23 rtabmap.mp4
ros2 bag play bag_cam2 --clock
docker ps --format '{{.Names}}'; docker logs rlai_sim 2>&1 | grep -i "demo_warehouse" | head -3
cd ~/slam_tests && EXTRA_TOPICS="/depth_camera/image_raw /depth_camera/depth /depth_camera/camera_info" bash scripts/record_bag.sh bag_cam2 30
docker stop rlai_sim; cd ~/slam_tests && cp -r results results_bag_cam && mv orb_data orb_data_bag_cam && ls
bash scripts/run_orbslam3.sh bag_cam2 2>&1 | tee orbslam3_cam2.log | tail -45; grep -c "New Map" results/orbslam3/orbslam3.log
docker stop rlai_sim; cd ~/slam_tests && cp -r results results_bag_cam && mv orb_data orb_data_bag_cam && ls
bash scripts/run_orbslam3.sh bag_cam2 2>&1 | tee orbslam3_cam2.log | tail -45; grep -c "New Map" results/orbslam3/orbslam3.log
cd ~/slam_tests && cp results/orbslam3/trajectory_plot.png /mnt/c/Users/soukaina/Desktop/orb_cam2_plot.png; grep -cE "New Map" results/orbslam3/orbslam3.log; grep -E "New Map|set to lost|Fail|Reset|reset" results/orbslam3/orbslam3.log | head -20
python3 -m zipfile -e "$(ls -t /mnt/c/Users/soukaina/Downloads/orb_eval_patch*.zip | head -1)" ~/slam_tests && grep -c "split_segments" ~/slam_tests/scripts/evaluate_orb.py
cd ~/slam_tests && docker run --rm --user "$(id -u):$(id -g)" -v ~/slam_tests:/work -v ~/rbot/maps/bags:/bags:ro rlai-bot:gazebo bash -lc "set +u; source /opt/ros/jazzy/setup.bash; python3 /work/scripts/evaluate_orb.py --bag /bags/bag_cam2 --dir /work/results/orbslam3 --data /work/orb_data" | tail -30
cp results/orbslam3/trajectory_segments.png /mnt/c/Users/soukaina/Desktop/orb_segments.png
python3 -m zipfile -e "$(ls -t /mnt/c/Users/soukaina/Downloads/orb_eval_patch*.zip | head -1)" ~/slam_tests && grep -c "split_segments" ~/slam_tests/scripts/evaluate_orb.py
cp results/orbslam3/trajectory_segments.png /mnt/c/Users/soukaina/Desktop/orb_segments.png
cd ~/slam_tests && grep -E "segments|segment_sizes|longest|ate_rmse_m|tracked_percent" results/orbslam3/metrics.json
cd ~/slam_tests/results/orbslam3 && explorer.exe 
cp ~/slam_tests/results/orbslam3/trajectory_segments.png /mnt/c/Users/soukaina/OneDrive/Desktop/
cd ~
python3 -m zipfile -e /mnt/c/Users/soukaina/Downloads/demo_live.zip ~/slam_tests
cd ~/rbot && docker compose down
