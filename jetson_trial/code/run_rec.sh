#!/bin/bash
# Bench run: track + record on the Jetson (observer stays disarmed, no --fly), then copy, build the mp4 and clean the Jetson.
# usage: run_rec.sh [seconds]   (default 300)
S=${1:-300}
ssh -t nvidia@172.20.10.5 "cd ~/drone_detect && pkill -INT -f 'python3 [j]etson_detect_web'; : > cmds.log; python3 jetson_detect_web.py --conf 0.2 --mav /dev/ttyACM0 --record $S"
"$(dirname "$0")/fetch_rec.sh"
