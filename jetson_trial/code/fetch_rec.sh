#!/bin/bash
# Copies the newest rec_* frame folder from the Jetson, builds a real-time mp4 from the frame timestamps, then frees the Jetson space.
# Resumable: only frames not already on the PC are pulled, retried until all arrive; the Jetson copy is deleted only after a full match.
set -e
J=nvidia@172.20.10.5; OUT="C:/Users/himan/Downloads/bullet_rgbd/practical_trial"
S="ssh -o ConnectTimeout=30 -o ServerAliveInterval=10 -o BatchMode=yes $J"
R=$($S 'ls -d drone_detect/rec_* | tail -1'); N=$(basename "$R"); [ -n "$N" ]
mkdir -p "$OUT/$N"; cd "$OUT/$N"
for try in $(seq 20); do
  $S "cd $R && ls" | sort > ../remote.txt
  ls | sort | comm -23 ../remote.txt - > ../missing.txt
  M=$(wc -l < ../missing.txt); echo "missing $M files"; [ "$M" = 0 ] && break
  $S "cd $R && tar cf - -T -" < ../missing.txt | tar xf - || { echo "link dropped, retrying"; sleep 10; }
done
[ "$M" = 0 ] || { echo "still missing $M files, Jetson copy kept"; exit 1; }
cp cmds.log "../${N}_cmds.log"
find . -name "*.jpg" -size 0 -delete   # a dropped link can leave empty frames; ffmpeg stops at them
ls *.jpg | sort -n > ../list.txt
# concat list: each frame shown until the next frame's capture time
awk '{t[NR]=$1; sub(".jpg","",t[NR])} END{for(i=1;i<=NR;i++){print "file '\''"t[i]".jpg'\''"; d=(i<NR)?(t[i+1]-t[i])/1000:0.1; print "duration " d} print "file '\''"t[NR]".jpg'\''"}' ../list.txt > concat.txt
ffmpeg -loglevel error -y -f concat -safe 0 -i concat.txt -fps_mode vfr -c:v libx264 -pix_fmt yuv420p "../${N}.mp4"
F=$(wc -l < ../list.txt); D=$(ffprobe -v error -show_entries format=duration -of csv=p=0 "../${N}.mp4"); echo "frames $F  duration $D s  avg fps $(awk "BEGIN{print $F/$D}")"
cd ..; rm -f $N/concat.txt list.txt remote.txt missing.txt; $S "rm -r -- 'drone_detect/$N'"   # every frame is now on the PC
