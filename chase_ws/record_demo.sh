#!/bin/bash
# Gazebo GUI run + rosbag of the chase INPUTS (rgb, depth, alt), outputs, truth and a third-person spectator camera.
# Then: ros2 run drone_chase make_video <out>/bag  -> demo video.
#   ~/chase_ws/record_demo.sh [wall_seconds] [out_dir]
SECS=${1:-600}; OUT=${2:-$HOME/chase_demo}
pkill -f "[g]z sim"; pkill -f "[p]arameter_bridge"; sleep 1
source /opt/ros/humble/setup.bash; source ~/chase_ws/install/setup.bash
mkdir -p "$OUT"; cd "$OUT" || exit 1
rm -rf "$OUT/bag"
timeout -s INT "$SECS" ros2 launch drone_chase sim.launch.py gui:=true > launch.log 2>&1 &
sleep 8
timeout -s INT "$((SECS - 15))" ros2 bag record -o "$OUT/bag" --compression-mode file --compression-format zstd \
  /clock /chaser/camera/image /chaser/camera/depth_image /chaser/alt \
  /model/chaser/odometry /model/target/odometry /chaser/spectator \
  /chase/detections /chase/annotated /chase_cmd /chase/status /sim_status > bag.log 2>&1
wait
pkill -f "[g]z sim"; pkill -f "[p]arameter_bridge"
ros2 run drone_chase score sim_log.csv > score.txt 2>&1; cat score.txt
ros2 bag info "$OUT/bag"
