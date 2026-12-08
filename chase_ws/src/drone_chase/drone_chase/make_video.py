"""Bag -> demo video: Gazebo third-person view | detector view (boxes), with time, manoeuvre and chase status.
  ros2 run drone_chase make_video <bag_dir> [out.mp4]      (one output frame per spectator frame, 10 Hz sim time = real speed)
"""
import sys, cv2, numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge

W, H = 800, 450

def stamp(m): return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

def main():
    bag, out = sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else "chase_demo.mp4"
    r = rosbag2_py.SequentialCompressionReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/chaser/spectator", "/chase/annotated", "/chaser/camera/image", "/chase/status", "/sim_status"]))
    br, vw, n = CvBridge(), cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*"mp4v"), 10, (2 * W, H + 60)), 0
    ann = raw = None; ann_t = -1.0; st, sim = "", ""
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic in ("/chase/status", "/sim_status"):
            s = deserialize_message(data, String).data
            if topic == "/chase/status": st = s
            else: sim = s
            continue
        m = deserialize_message(data, Image); img = br.imgmsg_to_cv2(m, "bgr8")
        if topic == "/chase/annotated": ann, ann_t = img, stamp(m); continue
        if topic == "/chaser/camera/image": raw = img; continue
        t = stamp(m)
        right = ann if ann is not None and t - ann_t < 1.0 else raw  # detector view when fresh, else plain camera
        right = np.zeros((H, W, 3), np.uint8) if right is None else cv2.resize(right, (W, H))
        f = np.zeros((H + 60, 2 * W, 3), np.uint8)
        f[:H, :W], f[:H, W:] = cv2.resize(img, (W, H)), right
        cv2.putText(f, "Gazebo: view from behind the chaser", (10, 25), 0, .6, (255, 255, 255), 2)
        cv2.putText(f, "chaser onboard RGB camera + detector boxes", (W + 10, 25), 0, .6, (255, 255, 255), 2)
        cv2.putText(f, f"sim t {t:6.1f} s   {sim}", (10, H + 22), 0, .55, (0, 255, 255), 1)
        cv2.putText(f, f"chase: {st}", (10, H + 48), 0, .55, (0, 255, 0) if st.startswith("CHASING") else (0, 165, 255), 1)
        vw.write(f); n += 1
    vw.release(); print(f"{out}: {n} frames, {n / 10:.0f} s")
