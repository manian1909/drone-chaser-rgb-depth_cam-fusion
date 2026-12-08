"""Score a sim run from sim_log.csv (true distances from Gazebo): per manoeuvre closest / final distance.  ros2 run drone_chase score [sim_log.csv]"""
import csv, sys
from itertools import groupby

def main():
    rows = list(csv.DictReader(open(sys.argv[1] if len(sys.argv) > 1 else "sim_log.csv")))
    print(f"{'target manoeuvre':22s} {'secs':>5s} {'closest':>8s} {'final':>7s} {'alt':>5s}")
    for ph, g in groupby(rows, key=lambda x: x["phase"]):
        g = list(g); d = [float(x["true_dist"]) for x in g]
        print(f"{ph:22s} {float(g[-1]['t']) - float(g[0]['t']):5.0f} {min(d):7.2f}m {d[-1]:6.2f}m {float(g[-1]['chaser_z']):5.1f}")
    d = [float(x["true_dist"]) for x in rows if x["phase"] != "take-off"]
    if d: print(f"overall: closest {min(d):.2f} m, time within 2.5-4.5 m: {sum(2.5 <= x <= 4.5 for x in d) / len(d):.0%}")

if __name__ == "__main__":
    main()
