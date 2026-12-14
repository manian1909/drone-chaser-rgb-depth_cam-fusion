#!/usr/bin/env python3
"""ZED -> drone detector (model960.engine on the GPU via TensorRT, else model.onnx on the CPU) -> chase commands, viewed in a browser. DRY RUN: sends nothing to the autopilot.

Run on the Jetson:   python3 jetson_detect_web.py      then open http://<jetson-ip>:8080
Commands (same controller as chase.py) are appended to cmds.log:   tail -f ~/drone_detect/cmds.log
Stop the ZED web viewer first (one program can use the ZED at a time). Ctrl-C to stop.
Needs: pyzed, opencv, numpy, tensorrt (or onnxruntime for .onnx), and live.py + chase.py next to this file.
"""
import pyzed.sl  # must load before tensorrt on Jetson, else "cannot allocate memory in static TLS block"
import argparse, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import ctypes
import cv2, numpy as np
from live import Zed, Confirmer, pick
from chase import distance, Closing, commands

NAMES = {0: "drone", 1: "bird", 2: "other"}


def letterbox(img, s):
    h, w = img.shape[:2]; r = min(s / h, s / w)
    nh, nw = round(h * r), round(w * r); top, left = (s - nh) // 2, (s - nw) // 2
    out = np.full((s, s, 3), 114, np.uint8); out[top:top + nh, left:left + nw] = cv2.resize(img, (nw, nh))
    return out, r, left, top


class Trt:
    """TensorRT engine on the GPU; CUDA memory through libcudart (no pycuda on this Jetson)."""
    def __init__(self, path):
        import tensorrt as trt
        self.cu = ctypes.CDLL("libcudart.so.11.0")
        self.eng = trt.Runtime(trt.Logger(trt.Logger.WARNING)).deserialize_cuda_engine(open(path, "rb").read())
        self.ctx = self.eng.create_execution_context()
        self.shapes = [tuple(self.eng.get_binding_shape(i)) for i in range(self.eng.num_bindings)]
        self.out = np.empty(self.shapes[1], np.float32)
        self.ptr = []
        for sh in self.shapes:
            p = ctypes.c_void_p(); assert self.cu.cudaMalloc(ctypes.byref(p), ctypes.c_size_t(int(np.prod(sh)) * 4)) == 0
            self.ptr.append(p)
        self.size = self.shapes[0][2]

    def __call__(self, x):
        x = np.ascontiguousarray(x, np.float32)
        assert self.cu.cudaMemcpy(self.ptr[0], x.ctypes.data_as(ctypes.c_void_p), ctypes.c_size_t(x.nbytes), 1) == 0  # host->device
        self.ctx.execute_v2([p.value for p in self.ptr])
        assert self.cu.cudaMemcpy(self.out.ctypes.data_as(ctypes.c_void_p), self.ptr[1], ctypes.c_size_t(self.out.nbytes), 2) == 0
        return self.out


class Onnx:
    def __init__(self, path):
        import onnxruntime as ort
        self.sess = ort.InferenceSession(path, providers=["CPUExecutionProvider"]); self.size = self.sess.get_inputs()[0].shape[2]
    def __call__(self, x): return self.sess.run(None, {self.sess.get_inputs()[0].name: x})[0]


def detect(sess, bgr, s, conf):
    """Returns [(cls, conf, x1, y1, x2, y2)] in image pixels."""
    img, r, dx, dy = letterbox(bgr, s)
    x = img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255
    p = sess(x)[0].T  # (anchors, 4 + classes)
    sc = p[:, 4:]; cls = sc.argmax(1); cf = sc.max(1); k = cf > conf
    p, cls, cf = p[k], cls[k], cf[k]
    xy = np.stack([p[:, 0] - p[:, 2] / 2, p[:, 1] - p[:, 3] / 2, p[:, 2], p[:, 3]], 1)
    keep = cv2.dnn.NMSBoxes(xy.tolist(), cf.tolist(), conf, 0.5)
    out = []
    for i in np.array(keep).flatten():
        x1, y1, w, h = (xy[i] - [dx, dy, 0, 0]) / r
        out.append((int(cls[i]), float(cf[i]), int(x1), int(y1), int(x1 + w), int(y1 + h)))
    return out


latest = {"jpg": None}


class H(BaseHTTPRequestHandler):
    def log_message(self, *a): pass

    def do_GET(self):
        if self.path != "/stream":
            body = b'<html><body style="margin:0;background:#111"><img src="/stream" style="width:100%"></body></html>'
            self.send_response(200); self.send_header("Content-Type", "text/html"); self.end_headers(); self.wfile.write(body); return
        self.send_response(200); self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f"); self.end_headers()
        try:
            while True:
                j = latest["jpg"]
                if j: self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + j + b"\r\n")
                time.sleep(0.2)  # 5 fps to the browser is plenty to watch
        except (BrokenPipeError, ConnectionResetError):
            pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", default=str(Path(__file__).with_name("model960.engine")))
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--mav", default=None, help="Cube port, e.g. /dev/ttyACM0. Sends chase commands (acted on in ArduCopter GUIDED / PX4 OFFBOARD)")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--fly", action="store_true", help="also send while ARMED. Without it commands go out only while disarmed (bench test, cannot fly)")
    ap.add_argument("--bench", action="store_true", help="PROPS OFF ONLY: ignore missing GPS and send attitude+thrust (PX4 OFFBOARD accepts it indoors) to see the motors react")
    ap.add_argument("--depth-mode", default="PERFORMANCE", help="ZED depth: PERFORMANCE (fast) or NEURAL / ULTRA / QUALITY (more accurate, slower)")
    ap.add_argument("--view", type=int, default=640, help="browser stream width in px (smaller = smoother on slow Wi-Fi)")
    ap.add_argument("--record", type=float, default=0, help="save every processed frame for this many seconds (to rec_<time>/)")
    a = ap.parse_args()
    sess = Trt(a.model) if a.model.endswith(".engine") else Onnx(a.model)
    s = sess.size
    cam = Zed("HD720", a.depth_mode)
    threading.Thread(target=ThreadingHTTPServer(("", a.port), H).serve_forever, daemon=True).start()
    print(f"open http://<jetson-ip>:{a.port}   commands: tail -f cmds.log   (Ctrl-C to stop)", flush=True)

    rec = Path(__file__).with_name(time.strftime("rec_%Y%m%d_%H%M%S")) if a.record > 0 else None
    if rec: rec.mkdir(); rec_end = time.time() + a.record; rlog = open(rec / "cmds.log", "w"); print(f"recording {a.record:.0f} s to {rec}", flush=True)
    link = None
    if a.mav:
        from chase import Link
        link = Link(a.mav, a.baud)
    log = open(Path(__file__).with_name("cmds.log"), "a", buffering=1)
    conf_, closing, last, miss, vx, t_prev, fps = Confirmer(2, 4), Closing(), None, 0, 0.0, time.time(), 0.0
    try:
        while True:
            bgr, depth = cam.read()
            if bgr is None: continue
            bgr = np.ascontiguousarray(bgr); Hh, W = bgr.shape[:2]
            boxes = [(cf, x1, y1, x2, y2) for c, cf, x1, y1, x2, y2 in detect(sess, bgr, s, a.conf) if c == 0]
            tgt = pick(boxes, last, max_jump=0.15 * W); ok = conf_.push(tgt is not None)
            if tgt: last, miss = ((tgt[1] + tgt[3]) / 2, (tgt[2] + tgt[4]) / 2), 0
            else:
                miss += 1
                if miss > 15: last = None
            dist, src = distance(depth, tgt, W, cam.hfov, 0.5) if tgt else (None, "")
            now = time.time()
            guided = link.poll() if link else False
            gps = link.gps_ok() if link else False
            my_vx = link.my_vx if gps and link.my_vx is not None else vx  # GPS-measured speed, else the commanded one
            tv = closing.update(dist if ok else None, my_vx, now - t_prev)
            # alt=None without a link: the controller never commands a descent
            vx, vz, yaw = commands(tgt if ok else None, dist, W, Hh, cam.hfov, 3.25, 1.5, 20, link.alt if link else None, 3.0, tv)
            if link and not gps and not a.bench: vx = vz = yaw = 0.0     # no GPS fix: hover
            sent = bool(link and (guided or link.px4) and (a.fly or not link.armed))  # PX4: stream always so OFFBOARD can be entered   # bench mode: never command an armed copter
            if sent: (link.send_att if a.bench and link.px4 else link.send)(vx, vz, yaw)
            fps = 0.8 * fps + 0.2 / max(1e-6, now - t_prev); t_prev = now
            state = "CHASING" if ok and tgt else "SEARCHING (hover)"
            # calibration columns: raw depth (near 5th/20th pct inside box), size-based estimate, box width px
            # centre-pixel depth (5x5 median): point the camera at a wall at a taped distance to check the ZED itself
            cd = depth[Hh // 2 - 2: Hh // 2 + 3, W // 2 - 2: W // 2 + 3] if depth is not None else np.empty(0); cd = cd[np.isfinite(cd) & (cd > 0)]
            cal = f"  [centre {np.median(cd):.2f}]" if cd.size else ""
            if tgt:
                x1, y1, x2, y2 = (int(v) for v in tgt[1:]); bw, bh = x2 - x1, y2 - y1
                dd = depth[y1 + bh // 4: y2 - bh // 4 + 1, x1 + bw // 4: x2 - bw // 4 + 1] if depth is not None else np.empty(0)
                dd = dd[np.isfinite(dd) & (dd > 0)]
                p5, p20 = (np.percentile(dd, 5), np.percentile(dd, 20)) if dd.size else (0, 0)
                cal += f"  [d5 {p5:.2f} d20 {p20:.2f} size {0.5 * (W / 2 / np.tan(np.radians(cam.hfov) / 2)) / max(bw, 1):.2f} box {bw}px]"
            line = (f"{time.strftime('%H:%M:%S')}  {state:17s}  " + (f"dist {dist:4.2f} m ({src}){cal}  " if dist else f"dist  --        {cal}  ")
                    + f"fwd {vx:+.2f} m/s  up {-vz:+.2f} m/s  yaw {yaw:+5.1f} deg/s"
                    + (f"  | cube {('OFFBOARD' if link.px4 else 'GUIDED') if guided else 'mode ' + hex(link.mode or 0)} {'ARMED' if link.armed else 'disarmed'} gps {link.fix}/{link.sats} "
                       f"{'ok' if gps else 'NO'} gps_vx {my_vx:+.2f} {'SENT' if sent else 'not sent'}" if link else ""))
            log.write(line + "\n")
            if rec: rlog.write(line + "\n")
            for b in boxes:
                col = (0, 0, 255) if b is tgt and ok else (0, 200, 255)
                cv2.rectangle(bgr, (b[1], b[2]), (b[3], b[4]), col, 2)
                cv2.putText(bgr, f"drone {b[0]:.2f}" + (f" {dist:.2f} m" if b is tgt and dist else ""), (b[1], max(b[2] - 8, 20)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
            cv2.putText(bgr, f"{fps:.1f} fps  {state}  {'SENDING' if link and sent else 'DRY RUN'}", (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            cv2.putText(bgr, f"fwd {vx:+.2f}  up {-vz:+.2f} m/s  yaw {yaw:+.0f} deg/s", (10, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            full = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
            # browser gets a small copy so a slow Wi-Fi link doesn't stall (recording stays full size)
            latest["jpg"] = full if a.view >= bgr.shape[1] else cv2.imencode(".jpg", cv2.resize(bgr, (a.view, a.view * bgr.shape[0] // bgr.shape[1])), [cv2.IMWRITE_JPEG_QUALITY, 50])[1].tobytes()
            if rec and now < rec_end: (rec / f"{int(now * 1000)}.jpg").write_bytes(full)  # file name = capture time in ms
            elif rec: print(f"recording done: {len(list(rec.glob('*.jpg')))} frames in {rec}", flush=True); rlog.close(); (rec / "DONE").touch(); break  # recording run ends here; DONE tells the PC to fetch
    except KeyboardInterrupt:
        pass
    finally:
        if link and link.poll() and (a.fly or not link.armed): link.send(0, 0, 0)  # leave the copter hovering
        cam.cam.close(); log.close()


if __name__ == "__main__":
    main()
