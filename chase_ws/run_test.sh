#!/bin/bash
# headless 4-min test: clean up old sims, run, score
pkill -f "[g]z sim"; pkill -f "[p]arameter_bridge"; sleep 2
source /opt/ros/humble/setup.bash; source ~/chase_ws/install/setup.bash
rm -rf /tmp/simrun; mkdir -p /tmp/simrun && cd /tmp/simrun
timeout -s INT 260 ros2 launch drone_chase sim.launch.py gui:=false > launch.log 2>&1
sleep 3; pkill -f "[g]z sim"; pkill -f "[p]arameter_bridge"
ros2 run drone_chase score sim_log.csv
