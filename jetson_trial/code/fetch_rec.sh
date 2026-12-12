#!/bin/bash
# Copies the newest rec_* frame folder from the Jetson, builds a real-time mp4 from the frame timestamps, then frees the Jetson space.
set -e
J=nvidia@10.62.23.195; OUT="C:/Users/himan/Downloads/bullet_rgbd/practical_trial"
R=$(ssh -o BatchMode=yes $J 'ls -d drone_detect/rec_* | tail -1'); N=$(basename "$R"); [ -n "$N" ]
scp -q -r "$J:$R" "$OUT/" && mv "$OUT/$N/cmds.log" "$OUT/${N}_cmds.log"
cd "$OUT/$N"; ls *.jpg | sort -n > ../list.txt
# concat list: each frame shown until the next frame's capture time
awk '{t[NR]=$1; sub(".jpg","",t[NR])} END{for(i=1;i<=NR;i++){print "file '\''"t[i]".jpg'\''"; d=(i<NR)?(t[i+1]-t[i])/1000:0.1; print "duration " d} print "file '\''"t[NR]".jpg'\''"}' ../list.txt > concat.txt
ffmpeg -loglevel error -y -f concat -safe 0 -i concat.txt -fps_mode vfr -c:v libx264 -pix_fmt yuv420p "../${N}.mp4"
F=$(wc -l < ../list.txt); D=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "../${N}.mp4"); echo "frames $F  duration $D s  avg fps $(awk "BEGIN{print $F/$D}")"
cd ..; rm -f list.txt; ssh -o BatchMode=yes $J "rm -r -- 'drone_detect/$N'"   # frames are now on the PC
