#!/bin/bash
# One command: live detection + tracking on the Jetson for 2 min, every frame saved there, then video + log copied to this PC.
J=nvidia@10.62.23.195
ssh -o BatchMode=yes $J 'pkill -INT -f "python3 [j]etson_detect_web" ; sleep 3; cd drone_detect && python3 jetson_detect_web.py --conf 0.2 --record 120' </dev/null
bash "$(dirname "$0")/fetch_rec.sh"
