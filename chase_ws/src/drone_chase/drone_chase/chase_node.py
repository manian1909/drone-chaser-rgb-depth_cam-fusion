"""Boxes + depth image -> velocity command. Inputs: detections (from the RGB detector) and the depth image only.
Altitude (from the flight controller / sim odometry) is used only for the never-descend-below-min_alt safety rule.

  sub  detections  vision_msgs/Detection2DArray
  sub  depth       sensor_msgs/Image (32FC1 metres, or 16UC1 millimetres)
  sub  alt         std_msgs/Float64 (optional; no alt -> never descends)
  pub  cmd_vel     geometry_msgs/Twist  body frame: linear.x forward, linear.z up, angular.z yaw rate rad/s (+ = left, ROS convention)
  pub  status      std_msgs/String  (human-readable, for the GUI/log)
"""
import signal
import math
import numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64, String
from vision_msgs.msg import Detection2DArray
from cv_bridge import CvBridge
from collections import deque
from .core import Confirmer, pick, box_depth, Closing, commands

class Chase(Node):
    def __init__(self):
        super().__init__("chase")
        p = lambda n, d: self.declare_parameter(n, d).value
        self.W, self.H, self.hfov = p("width", 640), p("height", 360), p("hfov_deg", 110.0)
        self.gap, self.max_v, self.max_yaw, self.min_alt = p("gap", 3.25), p("max_v", 1.5), p("max_yaw", 20.0), p("min_alt", 3.0)
        self.timeout = p("detection_timeout", 0.5)
        self.br, self.depth, self.alt = CvBridge(), None, None
        self.depths = deque(maxlen=30)  # (stamp s, depth): the detector lags ~0.3 s, so use the depth frame its box came from
        self.conf, self.closing, self.last, self.miss, self.vx, self.t = Confirmer(), Closing(), None, 0, 0.0, None
        self.t_det = self.now()
        self.cmd = self.create_publisher(Twist, "cmd_vel", 10)
        self.status = self.create_publisher(String, "status", 10)
        self.create_subscription(Detection2DArray, "detections", self.on_det, 10)
        self.create_subscription(Image, "depth", self.on_depth, 10)  # reliable: best-effort dropped most 920 KB depth frames
        self.create_subscription(Float64, "alt", lambda m: setattr(self, "alt", m.data), 10)
        self.create_timer(0.1, self.watchdog)

    def now(self): return self.get_clock().now().nanoseconds * 1e-9   # sim time in Gazebo (use_sim_time), wall time on the drone

    def on_depth(self, m):
        d = self.br.imgmsg_to_cv2(m)
        self.depth = d.astype(np.float32) / 1000 if d.dtype == np.uint16 else d
        self.depths.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, self.depth))

    def on_det(self, msg):
        now = self.now(); dt = now - self.t if self.t else 0.0; self.t = self.t_det = now
        boxes = [(d.results[0].hypothesis.score if d.results else 1.0,
                  d.bbox.center.position.x - d.bbox.size_x / 2, d.bbox.center.position.y - d.bbox.size_y / 2,
                  d.bbox.center.position.x + d.bbox.size_x / 2, d.bbox.center.position.y + d.bbox.size_y / 2) for d in msg.detections]
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        depth = min(self.depths, key=lambda p: abs(p[0] - ts))[1] if self.depths else None
        tgt = pick(boxes, self.last, 0.15 * self.W)
        ok = self.conf.push(tgt is not None)
        if tgt: self.last, self.miss = ((tgt[1] + tgt[3]) / 2, (tgt[2] + tgt[4]) / 2), 0
        else:
            self.miss += 1
            if self.miss > 15: self.last = None
        dist = box_depth(depth, tgt) if (tgt is not None and depth is not None) else None
        if dist is not None and not 0.3 < dist < 40: dist = None
        tv = self.closing.update(dist if ok else None, self.vx, dt)
        vx, vz, yaw = commands(tgt if ok else None, dist, self.W, self.H, self.hfov, self.gap, self.max_v, self.max_yaw, self.alt, self.min_alt, tv)
        self.vx = vx; self.send(vx, vz, yaw)
        s = f"{'CHASING' if ok and tgt else 'searching/hover'}  dist {dist:.2f} m" if dist else f"{'CHASING' if ok and tgt else 'searching/hover'}  dist ?"
        self.status.publish(String(data=f"{s}  fwd {vx:+.2f}  up {vz:+.2f}  yaw {yaw:+.0f} deg/s"))

    def send(self, vx, vz, yaw_deg):
        t = Twist(); t.linear.x, t.linear.z, t.angular.z = float(vx), float(vz), -math.radians(yaw_deg)  # our +yaw = right; ROS + = left
        self.cmd.publish(t)

    def watchdog(self):  # detector stopped publishing -> hover
        if self.now() - self.t_det > self.timeout: self.vx = 0.0; self.send(0, 0, 0)

def main():
    # SIGINT only sets a flag: launch sends it more than once, and an exception mid-callback left tracebacks and could skip the hover
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO); n = Chase()
    stop = []; signal.signal(signal.SIGINT, lambda *a: stop.append(1)); signal.signal(signal.SIGTERM, lambda *a: stop.append(1))
    while not stop and rclpy.ok(): rclpy.spin_once(n, timeout_sec=0.1)
    n.send(0, 0, 0); n.get_logger().info("sent hover (zero velocity) on exit"); rclpy.try_shutdown()
