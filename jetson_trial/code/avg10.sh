#!/bin/bash
# Mean/spread of the logged drone distance over the last N seconds (default 10) of cmds.log.
# usage: ./avg10.sh [seconds]      run it right after holding the drone still at the taped distance
N=${1:-10}; CUT=$(date -d "-$N sec" +%H:%M:%S)
tail -n 2000 "$(dirname "$0")/cmds.log" | awk -v c="$CUT" -v n="$N" '
$1 >= c { f++; for (i = 1; i <= NF; i++) if ($i == "dist" && $(i+1) != "--") { d = $(i+1); k++; s += d; q += d*d; src[$(i+3)]++
  if (k == 1 || d < lo) lo = d; if (d > hi) hi = d }
  for (i = 1; i <= NF; i++) { if ($i == "[centre") { ce += $(i+1); kce++ }; if ($i == "[d5") { a5 += $(i+1); a20 += $(i+3); az += $(i+5); bx += $(i+7); kc++ } } }
END { if (kce) printf "centre of picture (wall test): %.2f m\n", ce/kce
  if (!k) { print "no distance in last " n " s (" f+0 " frames, drone not detected)"; exit }
  m = s/k; sd = sqrt(q/k - m*m); printf "last %d s: mean %.2f m  sd %.2f  min %.2f  max %.2f  (%d of %d frames had the drone)  source:", n, m, sd, lo, hi, k, f
  for (x in src) printf " %s %d", x, src[x]; print ""
  if (kc) printf "  depth near-5%% %.2f  depth near-20%% %.2f  size-based %.2f  box %.0f px\n", a5/kc, a20/kc, az/kc, bx/kc }'
