"""Detection + navigation: chase the target drone with RGB (box) + depth (distance) only. No lidar/radar.

  python chase.py zed --weights model.engine --mav /dev/ttyACM0 --baud 115200 --gap 3.25 --record chase.mp4   # real flight
  python chase.py rec.mp4 --sbs --show --mav udp:127.0.0.1:14550    # rehearse: recorded video drives a Mission Planner SITL copter
  python chase.py rec.mp4 --sbs --show                               # no flight controller: just shows the commands on screen
  python chase.py --selftest

Commands each frame while the pilot has the RC in GUIDED (any other mode = script sends nothing, pilot has control):
  yaw     turn to keep the target centred (<= --max-yaw deg/s)
  forward hold --gap metres: fly in when far, back off when too close, match the target's speed (+-max-v m/s)
  up/down keep the target vertically centred (<= 0.3 m/s), never descends below --min-alt
Distance = ZED depth in the box; if depth is missing (video, out of range) it is estimated from box width (drone ~--drone-w m wide).
Target lost / not confirmed -> all zero = hover. Too close (< --gap - 0.25 = 3.0 m) -> back off only. Script dies -> ArduCopter stops in ~3 s.
"""
import argparse, math, time
from live import Confirmer, pick, yaw_rate, box_depth, Zed, Mav

def clip(v, lo, hi): return max(lo, min(hi, v))

def distance(depth, box, W, hfov, drone_w):
    d = box_depth(depth, box) if depth is not None else None
    if d and 0.3 < d < 40: return d, "depth"
    bw = box[3] - box[1]
    if bw < 2: return None, ""
    return drone_w * (W / 2 / math.tan(math.radians(hfov) / 2)) / bw, "size"  # pinhole: Z = real_width * focal_px / width_px

class Closing:
    """Target's own speed away from us (m/s) = how fast the distance grows + how fast we fly forward. Smoothed."""
    def __init__(self): self.prev, self.v = None, 0.0
    def update(self, dist, my_vx, dt):
        if dist is None or dt <= 0: self.prev, self.v = None, 0.0; return 0.0
        if self.prev is not None: self.v += 0.15 * (clip((dist - self.prev) / dt + my_vx, -3, 3) - self.v)
        self.prev = dist; return self.v

def commands(box, dist, W, H, hfov, gap, max_v, max_yaw, alt, min_alt, tgt_v=0.0):
    """-> (vx forward m/s, vz DOWN m/s, yaw deg/s). box=None means target lost -> hover. tgt_v = Closing estimate."""
    if box is None: return 0.0, 0.0, 0.0
    cx, cy = (box[1] + box[3]) / 2, (box[2] + box[4]) / 2
    yaw = yaw_rate(cx, W, hfov, max_deg=max_yaw)
    if dist is None: vx = 0.0
    else:
        vx = 1.2 * (dist - gap) + tgt_v                               # hold the gap + match the target's speed
        if abs(dist - gap) <= 0.25 and abs(tgt_v) < 0.2: vx = 0.0     # in the 3.0-3.5 m band and target still: hold
        if dist < gap - 0.25: vx = min(vx, -0.5)                      # too close: always back away
        vx = clip(vx, -max_v, max_v)
    if abs(yaw) > max_yaw / 2: vx = min(vx, 0.0)                      # turn first, then advance
    e = (cy - H / 2) / (H / 2)
    vz = clip(0.5 * e, -0.3, 0.3) if abs(e) > 0.15 else 0.0
    if vz > 0 and (alt is None or alt < min_alt): vz = 0.0           # never descend without knowing we are above --min-alt
    return vx, vz, yaw

class Link(Mav):
    def __init__(self, port, baud):
        super().__init__(port, baud); self.alt = self.my_vx = self.gps_t = None; self.fix = self.sats = 0; self.armed = False
        self.px4 = self.m.messages['HEARTBEAT'].autopilot == self.mavlink.MAV_AUTOPILOT_PX4  # Cube runs PX4: OFFBOARD, not GUIDED
        self.m.mav.request_data_stream_send(self.m.target_system, self.m.target_component, self.mavlink.MAV_DATA_STREAM_ALL, 10, 1)
        for msg_id in (30, 33):  # PX4 ignores the line above: ask for ATTITUDE and GLOBAL_POSITION_INT at 10 Hz
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component, 511, 0, msg_id, 100000, 0, 0, 0, 0, 0)
    def poll(self):  # read everything (live.Mav.guided would drop the altitude messages)
        while (msg := self.m.recv_match(blocking=False)):
            if msg.get_srcSystem() != self.m.target_system: continue
            t = msg.get_type()
            if t == "HEARTBEAT" and msg.autopilot != self.mavlink.MAV_AUTOPILOT_INVALID:
                self.mode, self.armed = msg.custom_mode, bool(msg.base_mode & self.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            elif t == "GLOBAL_POSITION_INT":  # GPS+EKF: altitude and our measured ground speed along our nose
                self.alt, self.gps_t = msg.relative_alt / 1000, time.time()
                h = math.radians(msg.hdg / 100) if msg.hdg != 65535 else None
                self.my_vx = (msg.vx * math.cos(h) + msg.vy * math.sin(h)) / 100 if h is not None else None
            elif t == "GPS_RAW_INT": self.fix, self.sats = msg.fix_type, msg.satellites_visible
            elif t == "ATTITUDE": self.yaw_now = msg.yaw
        return (self.mode is not None and (self.mode >> 16) & 0xFF == 6) if self.px4 else self.mode == self.GUIDED  # PX4 main mode 6 = OFFBOARD
    def gps_ok(self):  # 3D fix, >= 6 satellites, position message under 1 s old
        return self.fix >= 3 and self.sats >= 6 and self.gps_t is not None and time.time() - self.gps_t < 1.0
    def send(self, vx, vz, yaw):  # body frame velocities + yaw rate, same mask as live.Mav.yaw
        self.m.mav.set_position_target_local_ned_send(int((time.time() - self.t0) * 1000), self.m.target_system, self.m.target_component,
            self.mavlink.MAV_FRAME_BODY_NED if self.px4 else self.mavlink.MAV_FRAME_BODY_OFFSET_NED, 0b0000_0101_1100_0111, 0, 0, 0, vx, 0, vz, 0, 0, 0, 0, math.radians(yaw))
    def send_att(self, vx, vz, yaw):
        """BENCH ONLY (props off, no GPS): attitude + thrust setpoints, which PX4 OFFBOARD accepts without a position.
        Nose-down 5 deg per m/s forward (max 10), yaw target = current yaw + 0.5 s of yaw rate, thrust 0.5 -/+ 0.1 per m/s down."""
        if not hasattr(self, "yaw_now"): return  # no heading yet: a 0 yaw target would swing the nose to north
        p = -math.radians(max(-10, min(10, 5 * vx))); y = self.yaw_now + math.radians(yaw) * 0.5
        q = [math.cos(p / 2) * math.cos(y / 2), -math.sin(p / 2) * math.sin(y / 2), math.sin(p / 2) * math.cos(y / 2), math.cos(p / 2) * math.sin(y / 2)]
        self.m.mav.set_attitude_target_send(int((time.time() - self.t0) * 1000), self.m.target_system, self.m.target_component,
            0b0000_0111, q, 0, 0, 0, max(0.2, min(0.8, 0.5 - 0.1 * vz)))

def selftest():
    a = dict(W=640, H=360, hfov=110, gap=3.25, max_v=1.5, max_yaw=20, alt=10, min_alt=3)
    c = (0.9, 310, 170, 330, 190)                                     # centred box
    assert commands(None, 20, **a) == (0, 0, 0)
    assert commands(c, None, **a)[0] == 0                             # no distance -> no forward
    assert commands(c, 30, **a)[0] == 1.5 and commands(c, 3.3, **a)[0] == 0 and commands(c, 2.9, **a)[0] == -0.5 and commands(c, 3.45, **a)[0] == 0 and commands(c, 3.8, **a)[0] > 0
    assert commands((0.9, 600, 170, 630, 190), 30, **a)[0] == 0       # target at the edge: turn, don't advance
    low = (0.9, 310, 330, 330, 350)
    assert commands(low, 8, **a)[1] == 0.3 and commands(low, 8, **{**a, "alt": 2})[1] == 0 and commands(low, 8, **{**a, "alt": None})[1] == 0
    assert commands((0.9, 310, 0, 330, 20), 8, **a)[1] == -0.3        # target high -> climb
    d, src = distance(None, (0.9, 300, 170, 340, 190), 640, 90, 0.5); assert src == "size" and abs(d - 4.0) < 1e-6
    assert commands(c, 3.25, **a, tgt_v=1.0)[0] == 1.0                # target flying away: match its speed
    assert commands(c, 2.5, **a, tgt_v=-1.0)[0] == -1.5               # target charging at us: back off fast
    k = Closing(); [k.update(10 + 0.1 * i, 0, 0.1) for i in range(60)]; assert abs(k.v - 1.0) < 0.01
    print("chase selftest ok")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src", nargs="?", default="zed"); ap.add_argument("--weights", default=None)
    ap.add_argument("--conf", type=float, default=0.3); ap.add_argument("--imgsz", type=int, default=960)
    ap.add_argument("--sbs", action="store_true"); ap.add_argument("--hfov", type=float, default=110.0); ap.add_argument("--zed-res", default="HD720")
    ap.add_argument("--gap", type=float, default=3.25, help="distance to hold behind the target (m); holds gap+-0.25 = 3.0-3.5 m")
    ap.add_argument("--max-v", type=float, default=1.5); ap.add_argument("--max-yaw", type=float, default=20.0)
    ap.add_argument("--min-alt", type=float, default=3.0); ap.add_argument("--drone-w", type=float, default=0.5)
    ap.add_argument("--mav", default=None); ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--show", action="store_true"); ap.add_argument("--record", default=None); ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    if a.selftest: return selftest()

    import cv2
    from detect import DroneDetector, HERE
    det = DroneDetector(weights=a.weights or HERE / "model.pt", conf=a.conf, imgsz=a.imgsz)
    if a.src == "zed": cam = Zed(a.zed_res); hfov = cam.hfov; read = cam.read
    else:
        cap = cv2.VideoCapture(int(a.src) if a.src.isdigit() else a.src); assert cap.isOpened(), f"cannot open {a.src}"; hfov = a.hfov
        def read():
            ok, f = cap.read()
            return ((f[:, : f.shape[1] // 2] if (a.sbs or f.shape[1] >= 3 * f.shape[0]) else f) if ok else None), None
    link = Link(a.mav, a.baud) if a.mav else None
    conf_, last, miss, rec, t_prev = Confirmer(), None, 0, None, time.time()
    closing, vx = Closing(), 0.0
    log = open("chase_log.csv", "w"); log.write("t,fps,confirmed,dist_m,dist_src,vx,vz,yaw,guided,alt,gps_ok,gps_vx\n")
    try:
        while True:
            f, depth = read()
            if f is None: break
            H, W = f.shape[:2]
            tgt = pick(det(f), last, max_jump=0.15 * W)
            ok = conf_.push(tgt is not None)
            if tgt: last, miss = ((tgt[1] + tgt[3]) / 2, (tgt[2] + tgt[4]) / 2), 0
            else:
                miss += 1
                if miss > 15: last = None
            dist, src = distance(depth, tgt, W, hfov, a.drone_w) if tgt else (None, "")
            now = time.time(); guided = link.poll() if link else False
            alt = link.alt if link else None
            gps = link.gps_ok() if link else False
            my_vx = link.my_vx if gps and link.my_vx is not None else vx  # GPS-measured speed; else assume we fly what we commanded
            tv = closing.update(dist if ok else None, my_vx, now - t_prev)
            vx, vz, yaw = commands(tgt if ok else None, dist, W, H, hfov, a.gap, a.max_v, a.max_yaw, alt, a.min_alt, tv)
            if link and not gps: vx = vz = yaw = 0.0                     # no GPS fix: never chase, just hover
            if guided or link and link.px4: link.send(vx, vz, yaw)      # PX4 only lets the pilot enter OFFBOARD while setpoints stream
            fps = 1 / max(1e-6, now - t_prev); t_prev = now
            log.write(f"{now:.3f},{fps:.1f},{int(ok)},{dist or ''},{src},{vx:.2f},{vz:.2f},{yaw:.1f},{int(guided)},{alt if alt is not None else ''},{int(gps)},{my_vx:.2f}\n")
            if a.show or a.record:
                if tgt:
                    col = (0, 0, 255) if ok else (0, 200, 255)
                    cv2.rectangle(f, (int(tgt[1]), int(tgt[2])), (int(tgt[3]), int(tgt[4])), col, 2)
                    cv2.putText(f, f"drone {tgt[0]:.2f}" + (f"  {dist:.1f} m ({src})" if dist else ""), (int(tgt[1]), max(15, int(tgt[2]) - 6)), 0, .5, col, 2)
                mode = ("GUIDED - SENDING" if gps else "GUIDED - NO GPS, HOVER") if guided else ("not GUIDED - pilot" if link else "no flight controller")
                cv2.putText(f, f"{fps:4.1f} fps  {'CHASING' if ok and tgt else 'searching / hover'}  {mode}", (10, 22), 0, .6, (0, 255, 0), 2)
                cv2.putText(f, f"fwd {vx:+.1f} m/s  up {-vz:+.1f} m/s  yaw {yaw:+.0f} deg/s", (10, 46), 0, .6, (0, 255, 0), 2)
                if a.record:
                    rec = rec or cv2.VideoWriter(a.record, cv2.VideoWriter_fourcc(*"mp4v"), 15, (W, H)); rec.write(f)
                if a.show:
                    cv2.imshow("drone chase", f)
                    if cv2.waitKey(1) in (27, ord("q")): break
    finally:  # any exit, including a crash: tell the copter to stop
        if link and link.poll(): link.send(0, 0, 0)
        if rec: rec.release()
        log.close()

if __name__ == "__main__":
    main()
