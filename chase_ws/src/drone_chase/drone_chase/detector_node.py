"""RGB image -> drone boxes. Knows nothing about chasing; the model is just the `weights` parameter (.pt / .engine / .onnx).

  sub  image       sensor_msgs/Image (RGB)
  pub  detections  vision_msgs/Detection2DArray   (bbox centre/size in pixels, score)
  pub  annotated   sensor_msgs/Image (boxes drawn, for the GUI)
"""
import signal
import rclpy, cv2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose
from cv_bridge import CvBridge

class Detector(Node):
    def __init__(self):
        super().__init__("detector")
        p = lambda n, d: self.declare_parameter(n, d).value
        weights, self.conf, self.imgsz, self.cls = p("weights", ""), p("conf", 0.3), p("imgsz", 960), p("class_ids", [0])  # 0=drone (model.names); sim adds 2
        assert weights, "set the 'weights' parameter to a .pt/.engine/.onnx file"
        from ultralytics import YOLO
        self.m, self.br = YOLO(weights), CvBridge()
        self.pub = self.create_publisher(Detection2DArray, "detections", 10)
        self.vis = self.create_publisher(Image, "annotated", 1)
        self.create_subscription(Image, "image", self.cb, qos_profile_sensor_data)
        self.get_logger().info(f"detector ready: {weights}")

    def cb(self, msg):
        f = self.br.imgmsg_to_cv2(msg, "bgr8")
        r = self.m.predict(f, imgsz=self.imgsz, conf=self.conf, verbose=False)[0]
        out = Detection2DArray(header=msg.header)
        for b in r.boxes:
            if int(b.cls) not in self.cls: continue
            x1, y1, x2, y2 = map(float, b.xyxy[0])
            d = Detection2D(header=msg.header)
            d.bbox.center.position.x, d.bbox.center.position.y = (x1 + x2) / 2, (y1 + y2) / 2
            d.bbox.size_x, d.bbox.size_y = x2 - x1, y2 - y1
            h = ObjectHypothesisWithPose(); h.hypothesis.class_id, h.hypothesis.score = "drone", float(b.conf)
            d.results.append(h); out.detections.append(d)
            cv2.rectangle(f, (int(x1), int(y1)), (int(x2), int(y2)), (0, 0, 255), 2)
            cv2.putText(f, f"drone {float(b.conf):.2f}", (int(x1), max(15, int(y1) - 5)), 0, .5, (0, 0, 255), 2)
        self.pub.publish(out)
        if self.vis.get_subscription_count(): self.vis.publish(self.br.cv2_to_imgmsg(f, "bgr8", header=msg.header))

def main():
    # SIGINT only sets a flag so a repeated Ctrl-C from launch cannot interrupt torch mid-exit
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO); n = Detector()
    stop = []; signal.signal(signal.SIGINT, lambda *a: stop.append(1)); signal.signal(signal.SIGTERM, lambda *a: stop.append(1))
    while not stop and rclpy.ok(): rclpy.spin_once(n, timeout_sec=0.1)
    rclpy.try_shutdown()
