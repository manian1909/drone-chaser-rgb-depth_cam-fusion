"""Test for the replay: logs every /replay/status against the TRUE distance from the bag's Gazebo odometry.
  ros2 run drone_chase replay_check   (run next to replay.launch.py; Ctrl-C prints the summary, rows in replay_check.csv)
"""
import math, re, rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import String

class Check(Node):
    def __init__(self):
        super().__init__("replay_check", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.p, self.rows = {}, []
        for n in ("chaser", "target"):
            self.create_subscription(Odometry, f"/model/{n}/odometry", lambda m, n=n: self.p.update({n: m.pose.pose.position}), 10)
        self.create_subscription(String, "/replay/status", self.on_status, 10)

    def on_status(self, m):
        if len(self.p) < 2: return
        c, g = self.p["chaser"], self.p["target"]
        true = math.dist((c.x, c.y, c.z), (g.x, g.y, g.z))
        d = re.search(r"dist ([\d.]+)", m.data)
        self.rows.append((self.get_clock().now().nanoseconds * 1e-9, true, float(d.group(1)) if d else None, m.data.startswith("CHASING")))

    def summary(self):
        with open("replay_check.csv", "w") as f:
            f.write("t,true_dist,depth_dist,chasing\n"); f.writelines(f"{t:.2f},{a:.3f},{'' if b is None else b},{int(c)}\n" for t, a, b, c in self.rows)
        n = len(self.rows); err = sorted(abs(a - b) for _, a, b, _ in self.rows if b is not None and a < 15)
        if not n: return print("no /replay/status received")
        print(f"status msgs {n}, locked (CHASING) {sum(r[3] for r in self.rows) / n:.0%}, with depth {len(err) / n:.0%}")
        if err: print(f"|depth - true| (true < 15 m): median {err[len(err) // 2]:.2f} m, 90th pct {err[int(len(err) * .9)]:.2f} m")

def main():
    rclpy.init(); n = Check()
    try: rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
    finally: n.summary()
