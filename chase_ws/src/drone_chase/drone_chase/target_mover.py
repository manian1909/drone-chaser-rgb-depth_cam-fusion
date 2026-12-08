"""Sim only ("the pilot + the target"): takes both drones off, flies the target through test manoeuvres,
and passes the chase command to the chaser only after take-off (like flipping the RC to GUIDED).
Also logs the TRUE distance (from Gazebo poses) to sim_log.csv so the chase can be scored. The chase itself never sees poses.

  sub  chase_cmd                   geometry_msgs/Twist  (from chase_node)
  sub  chaser/odom, target/odom    nav_msgs/Odometry   (ground truth, sim only)
  pub  chaser/cmd_vel, target/cmd_vel, chaser/enable, target/enable, chaser/alt, true_distance
"""
import signal
import math, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64, String

# (name, seconds, target velocity world-frame vx, vy, vz) ; target keeps yaw 0 so body = world
PLAN = [("hover", 15, 0, 0, 0), ("fly away 1 m/s", 10, 1.0, 0, 0), ("sideways 0.8 m/s", 8, 0, 0.8, 0),
        ("comes AT us 1 m/s", 6, -1.0, 0, 0), ("climb + away", 8, 0.6, 0, 0.3), ("circle", 25, None, None, 0), ("hover", 10, 0, 0, 0)]
TAKEOFF_Z = 5.0

class Director(Node):
    def __init__(self):
        super().__init__("target_mover")
        self.loop = self.declare_parameter("loop", True).value
        self.pc, self.pt = {}, {}
        self.chase = Twist(); self.phase, self.t0, self.i = "takeoff", self.now(), 0
        self.pub = {n: self.create_publisher(Twist, f"{n}/cmd_vel", 10) for n in ("chaser", "target")}
        self.en = {n: self.create_publisher(Bool, f"{n}/enable", 10) for n in ("chaser", "target")}
        self.alt = self.create_publisher(Float64, "chaser/alt", 10)
        self.dist = self.create_publisher(Float64, "true_distance", 10)
        self.status = self.create_publisher(String, "sim_status", 10)
        self.create_subscription(Twist, "chase_cmd", lambda m: setattr(self, "chase", m), 10)
        self.cs = ""; self.create_subscription(String, "chase_status", lambda m: setattr(self, "cs", m.data), 10)
        self.create_subscription(Odometry, "chaser/odom", lambda m: self.pc.update(p=m.pose.pose.position), 10)
        self.create_subscription(Odometry, "target/odom", lambda m: self.pt.update(p=m.pose.pose.position), 10)
        self.log = open("sim_log.csv", "w"); self.log.write("t,phase,true_dist,chaser_z,cmd_vx,cmd_vz,cmd_yaw,chase_status\n")
        self.create_timer(0.05, self.step)

    def now(self): return self.get_clock().now().nanoseconds * 1e-9

    def tw(self, vx=0.0, vy=0.0, vz=0.0, wz=0.0):
        t = Twist(); t.linear.x, t.linear.y, t.linear.z, t.angular.z = float(vx), float(vy), float(vz), float(wz); return t

    def step(self):
        for e in self.en.values(): e.publish(Bool(data=True))
        if "p" not in self.pc or "p" not in self.pt: return
        c, g = self.pc["p"], self.pt["p"]
        self.alt.publish(Float64(data=c.z))
        d = math.dist((c.x, c.y, c.z), (g.x, g.y, g.z)); self.dist.publish(Float64(data=d))
        if self.phase == "takeoff":
            self.pub["chaser"].publish(self.tw(vz=1.0 if c.z < TAKEOFF_Z else 0))
            self.pub["target"].publish(self.tw(vz=1.0 if g.z < TAKEOFF_Z + 0.5 else 0))
            if c.z >= TAKEOFF_Z and g.z >= TAKEOFF_Z + 0.5: self.phase, self.t0 = "chase", self.now()
            name = "take-off"
        else:
            name, secs, vx, vy, vz = PLAN[self.i]
            t = self.now() - self.t0
            if t > secs:
                self.i, self.t0 = self.i + 1, self.now()
                if self.i == len(PLAN): self.i = 0 if self.loop else len(PLAN) - 1
            if vx is None: vx, vy = 1.0 * -math.sin(t / 4), 1.0 * math.cos(t / 4)    # 1 m/s circle, radius 4 m
            if g.z < 3: vz = max(vz, 0.3)                                              # keep the target off the ground
            self.pub["target"].publish(self.tw(vx, vy, vz))
            self.pub["chaser"].publish(self.chase)                                     # "GUIDED": chase_node flies
        self.status.publish(String(data=f"target: {name}   true distance {d:.2f} m   chaser alt {c.z:.1f} m"))
        self.log.write(f"{self.now():.2f},{name},{d:.3f},{c.z:.2f},{self.chase.linear.x:.2f},{self.chase.linear.z:.2f},{self.chase.angular.z:.2f},{self.cs}\n")

def main():
    # SIGINT only sets a flag (launch sends it more than once)
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO); n = Director()
    stop = []; signal.signal(signal.SIGINT, lambda *a: stop.append(1)); signal.signal(signal.SIGTERM, lambda *a: stop.append(1))
    while not stop and rclpy.ok(): rclpy.spin_once(n, timeout_sec=0.1)
    rclpy.try_shutdown()
