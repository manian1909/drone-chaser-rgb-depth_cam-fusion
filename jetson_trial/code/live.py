"""Live demo on the Jetson Xavier: camera -> drone detector -> 3-of-5 confirmation -> distance (ZED depth) -> screen + recording.
Optional --mav: turn the chaser to keep the target centred (ArduCopter on the Cube Orange, YAW ONLY; it never moves, arms or takes off).

  python live.py zed --show --record demo.mp4                # ZED camera, detection + tracking only (Option A)
  python live.py zed --show --mav /dev/ttyTHS0 --baud 921600 # + yaw tracking (Option B)
  python live.py rec.mp4 --sbs --show                        # replay a BTP recording on a laptop (no ZED needed)
  python live.py --selftest                                  # checks the logic, no camera/model needed

Yaw mode safety: the pilot arms, takes off and hovers in LOITER, then flips to GUIDED; only then does this script send commands
(zero velocity = hold position, plus a yaw rate capped at --max-yaw deg/s). Flip back to LOITER/STABILIZE on the RC to take over:
the script stops sending as soon as the mode is not GUIDED. If the script dies, ArduCopter stops the yaw by itself after ~3 s."""
import argparse, math, time
from collections import deque
import numpy as np

class Confirmer:  # same rule as perception/gating.py: confirmed once >= m of the last n frames had a hit
    def __init__(self, m=3, n=5): self.m, self.h = m, deque(maxlen=n)
    def push(self, hit): self.h.append(bool(hit)); return sum(self.h) >= self.m

def pick(boxes, last, max_jump):
    """Target box: nearest to the last target centre (within max_jump px), else the most confident. boxes = [(conf,x1,y1,x2,y2)]."""
    if not boxes: return None
    if last is not None:
        near = [b for b in boxes if math.dist(((b[1] + b[3]) / 2, (b[2] + b[4]) / 2), last) < max_jump]
        if near: return min(near, key=lambda b: math.dist(((b[1] + b[3]) / 2, (b[2] + b[4]) / 2), last))
    return max(boxes, key=lambda b: b[0])

def yaw_rate(cx, width, hfov_deg, gain=1.0, max_deg=20.0):
    """deg/s to turn so the target moves to image centre: target bearing * gain, capped. Positive = turn right (clockwise, NED)."""
    bearing = (cx - width / 2) / width * hfov_deg
    return max(-max_deg, min(max_deg, gain * bearing)) if abs(bearing) > 2 else 0.0  # 2 deg dead-band stops jitter

def box_depth(depth, b):
    """Near (20th-percentile) valid depth (m) in the middle half of the box; None if nothing valid. Not the median: a drone is mostly gaps."""
    x1, y1, x2, y2 = (int(v) for v in b[1:]); w, h = x2 - x1, y2 - y1
    d = depth[y1 + h // 4: y2 - h // 4 + 1, x1 + w // 4: x2 - w // 4 + 1]
    d = d[np.isfinite(d) & (d > 0)]
    return float(np.percentile(d, 20)) if d.size else None

def selftest():
    c = Confirmer(); assert [c.push(x) for x in (1, 0, 1, 0, 0)] == [False, False, False, False, False]
    c = Confirmer(); assert [c.push(x) for x in (1, 1, 1)] == [False, False, True]
    bs = [(0.9, 0, 0, 10, 10), (0.3, 100, 100, 110, 110)]
    assert pick(bs, None, 80)[0] == 0.9 and pick(bs, (104, 106), 80)[0] == 0.3 and pick(bs, (500, 500), 80)[0] == 0.9 and pick([], None, 80) is None
    assert yaw_rate(320, 640, 110) == 0 and yaw_rate(640, 640, 110, max_deg=20) == 20 and yaw_rate(0, 640, 110, max_deg=20) == -20
    assert abs(yaw_rate(400, 640, 110) - 13.75) < 1e-9
    dep = np.full((100, 100), np.nan); dep[40:60, 40:60] = 5.0; assert box_depth(dep, (1, 30, 30, 70, 70)) == 5.0 and box_depth(np.full((9, 9), np.nan), (1, 0, 0, 8, 8)) is None
    print("selftest ok")

class Zed:
    def __init__(self, res, depth_mode="PERFORMANCE"):
        import pyzed.sl as sl
        self.sl, self.cam = sl, sl.Camera()
        p = sl.InitParameters(camera_resolution=getattr(sl.RESOLUTION, res), camera_fps=30, depth_mode=getattr(sl.DEPTH_MODE, depth_mode), coordinate_units=sl.UNIT.METER)
        assert self.cam.open(p) == sl.ERROR_CODE.SUCCESS, "cannot open ZED"
        cal = self.cam.get_camera_information().camera_configuration.calibration_parameters.left_cam
        self.hfov = math.degrees(2 * math.atan(cal.image_size.width / (2 * cal.fx)))
        self.img, self.dep = sl.Mat(), sl.Mat()
    def read(self):
        if self.cam.grab() != self.sl.ERROR_CODE.SUCCESS: return None, None
        self.cam.retrieve_image(self.img, self.sl.VIEW.LEFT); self.cam.retrieve_measure(self.dep, self.sl.MEASURE.DEPTH)
        return self.img.get_data()[:, :, :3].copy(), self.dep.get_data()

class Mav:
    GUIDED = 4  # ArduCopter custom_mode number
    def __init__(self, port, baud):
        from pymavlink import mavutil
        for _ in range(4):  # the Cube can re-enumerate on USB when the ZED powers up: reopen the port
            try:
                self.m = mavutil.mavlink_connection(port, baud=baud); self.m.wait_heartbeat(timeout=10)
                if self.m.target_system: break
            except Exception as e: print("waiting for flight controller:", e)
            time.sleep(3)
        assert getattr(self, "m", None) and self.m.target_system, f"no heartbeat from flight controller on {port}"
        self.mavlink, self.mode, self.t0 = mavutil.mavlink, None, time.time()
        print("flight controller connected, system", self.m.target_system)
    def guided(self):
        while (hb := self.m.recv_match(type="HEARTBEAT", blocking=False)):
            if hb.get_srcSystem() == self.m.target_system and hb.autopilot != self.mavlink.MAV_AUTOPILOT_INVALID: self.mode = hb.custom_mode
        return self.mode == self.GUIDED
    def yaw(self, deg_s):
        # body frame, zero velocity (hold position), ignore position/accel/yaw angle, use yaw rate
        mask = 0b0000_0101_1100_0111  # = 1479
        self.m.mav.set_position_target_local_ned_send(int((time.time() - self.t0) * 1000), self.m.target_system, self.m.target_component,
            self.mavlink.MAV_FRAME_BODY_OFFSET_NED, mask, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, math.radians(deg_s))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src", nargs="?", default="zed", help="zed | video file | camera index")
    ap.add_argument("--weights", default=None, help="model.pt (default) or the TensorRT model.engine exported on this Jetson")
    ap.add_argument("--conf", type=float, default=0.25); ap.add_argument("--imgsz", type=int, default=960)
    ap.add_argument("--sbs", action="store_true", help="video is a BTP side-by-side recording (use left half)")
    ap.add_argument("--hfov", type=float, default=110.0, help="horizontal field of view (deg) when not using the ZED")
    ap.add_argument("--zed-res", default="HD720"); ap.add_argument("--show", action="store_true"); ap.add_argument("--record", default=None)
    ap.add_argument("--mav", default=None, help="flight controller port, e.g. /dev/ttyTHS0 or udp:127.0.0.1:14550 (SITL)")
    ap.add_argument("--baud", type=int, default=921600); ap.add_argument("--max-yaw", type=float, default=20.0)
    ap.add_argument("--selftest", action="store_true"); a = ap.parse_args()
    if a.selftest: return selftest()

    import cv2
    from detect import DroneDetector, HERE
    det = DroneDetector(weights=a.weights or HERE / "model.pt", conf=a.conf, imgsz=a.imgsz)
    if a.src == "zed": cam = Zed(a.zed_res); hfov = cam.hfov; read = cam.read
    else:
        cap = cv2.VideoCapture(int(a.src) if a.src.isdigit() else a.src); assert cap.isOpened(), f"cannot open {a.src}"; hfov = a.hfov
        def read():
            ok, f = cap.read()
            return ((f[:, : f.shape[1] // 2] if a.sbs else f) if ok else None), None
    mav = Mav(a.mav, a.baud) if a.mav else None
    conf_, last, miss, rec, log, t_prev = Confirmer(), None, 0, None, open("live_log.csv", "w"), time.time()
    log.write("t,fps,confirmed,conf,cx,cy,dist_m,yaw_cmd_deg_s,guided\n")
    while True:
        f, depth = read()
        if f is None: break
        H, W = f.shape[:2]
        tgt = pick(det(f), last, max_jump=0.15 * W)
        ok = conf_.push(tgt is not None)
        if tgt: last, miss = ((tgt[1] + tgt[3]) / 2, (tgt[2] + tgt[4]) / 2), 0
        else:
            miss += 1
            if miss > 15: last = None  # ~1 s lost: forget position, pick the most confident box again
        dist = box_depth(depth, tgt) if (tgt and depth is not None) else None
        cmd = yaw_rate(last[0], W, hfov, max_deg=a.max_yaw) if (ok and tgt) else 0.0
        guided = mav.guided() if mav else False
        if guided: mav.yaw(cmd)  # sent every frame while GUIDED; 0 when target lost -> hover still
        now = time.time(); fps = 1 / max(1e-6, now - t_prev); t_prev = now
        log.write(f"{now:.3f},{fps:.1f},{int(ok)},{tgt[0] if tgt else ''},{last[0] if tgt else ''},{last[1] if tgt else ''},{dist or ''},{cmd:.1f},{int(guided)}\n")
        if a.show or a.record:
            if tgt:
                col = (0, 0, 255) if ok else (0, 200, 255)
                cv2.rectangle(f, (int(tgt[1]), int(tgt[2])), (int(tgt[3]), int(tgt[4])), col, 2)
                cv2.putText(f, f"drone {tgt[0]:.2f}" + (f"  {dist:.1f} m" if dist else ""), (int(tgt[1]), max(15, int(tgt[2]) - 6)), 0, .6, col, 2)
            cv2.putText(f, f"{fps:4.1f} fps  {'TRACKING' if ok and tgt else 'searching'}  yaw {cmd:+.0f} deg/s  {'GUIDED' if guided else ''}", (10, 25), 0, .7, (0, 255, 0), 2)
            if a.record:
                rec = rec or cv2.VideoWriter(a.record, cv2.VideoWriter_fourcc(*"mp4v"), 15, (W, H)); rec.write(f)
            if a.show:
                cv2.imshow("drone tracker", f)
                if cv2.waitKey(1) == 27: break
    if mav and mav.guided(): mav.yaw(0)
    if rec: rec.release()
    log.close()

if __name__ == "__main__":
    main()
