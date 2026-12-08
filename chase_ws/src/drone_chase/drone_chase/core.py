"""Chase rules, no ROS, no model. Same logic as drone_detector/chase.py + live.py (kept as a copy so this package stands alone)."""
import math
from collections import deque

def clip(v, lo, hi): return max(lo, min(hi, v))

class Confirmer:  # confirmed once >= m of the last n frames had a detection
    def __init__(self, m=3, n=5): self.m, self.h = m, deque(maxlen=n)
    def push(self, hit): self.h.append(bool(hit)); return sum(self.h) >= self.m

def pick(boxes, last, max_jump):
    """boxes = [(conf,x1,y1,x2,y2)] -> nearest to last target centre (within max_jump px), else most confident."""
    if not boxes: return None
    c = lambda b: ((b[1] + b[3]) / 2, (b[2] + b[4]) / 2)
    if last is not None:
        near = [b for b in boxes if math.dist(c(b), last) < max_jump]
        if near: return min(near, key=lambda b: math.dist(c(b), last))
    return max(boxes, key=lambda b: b[0])

def yaw_rate(cx, width, hfov_deg, gain=1.0, max_deg=20.0):
    bearing = (cx - width / 2) / width * hfov_deg
    return clip(gain * bearing, -max_deg, max_deg) if abs(bearing) > 2 else 0.0

def box_depth(depth, b):
    """Near (20th-percentile) valid depth (m) in the middle half of the box; None if nothing valid. depth = float32 HxW metres.
    Not the median: a drone is mostly gaps, so half the box pixels can be the far background."""
    import numpy as np
    x1, y1, x2, y2 = (int(v) for v in b[1:]); w, h = x2 - x1, y2 - y1
    d = depth[max(0, y1 + h // 4): y2 - h // 4 + 1, max(0, x1 + w // 4): x2 - w // 4 + 1]
    d = d[np.isfinite(d) & (d > 0)]
    return float(np.percentile(d, 20)) if d.size else None

class Closing:
    """Target's own speed away from us (m/s) = distance growth rate + our forward speed. Smoothed."""
    def __init__(self): self.prev, self.v = None, 0.0
    def update(self, dist, my_vx, dt):
        if dist is None or dt <= 0: self.prev, self.v = None, 0.0; return 0.0
        if self.prev is not None: self.v += 0.15 * (clip((dist - self.prev) / dt + my_vx, -3, 3) - self.v)
        self.prev = dist; return self.v

def commands(box, dist, W, H, hfov, gap, max_v, max_yaw, alt, min_alt, tgt_v=0.0):
    """-> (vx forward m/s, vz UP m/s, yaw deg/s, +=turn right). box None = target lost -> hover."""
    if box is None: return 0.0, 0.0, 0.0
    cx, cy = (box[1] + box[3]) / 2, (box[2] + box[4]) / 2
    yaw = yaw_rate(cx, W, hfov, max_deg=max_yaw)
    if dist is None: vx = 0.0
    else:
        vx = 1.2 * (dist - gap) + tgt_v                               # hold the gap + match the target's speed
        if abs(dist - gap) <= 0.25 and abs(tgt_v) < 0.2: vx = 0.0     # inside gap +-0.25 m and target still: hold
        if dist < gap - 0.25: vx = min(vx, -0.5)                      # too close: always back away
        vx = clip(vx, -max_v, max_v)
    if abs(yaw) > max_yaw / 2: vx = min(vx, 0.0)                      # turn first, then advance
    e = (H / 2 - cy) / (H / 2)                                        # + = target above centre
    vz = clip(0.5 * e, -0.3, 0.3) if abs(e) > 0.15 else 0.0
    if vz < 0 and (alt is None or alt < min_alt): vz = 0.0           # never descend below min_alt / when unknown
    return vx, vz, yaw

def selftest():
    a = dict(W=640, H=360, hfov=110, gap=3.25, max_v=1.5, max_yaw=20, alt=10, min_alt=3)
    c = (0.9, 310, 170, 330, 190)
    assert commands(None, 20, **a) == (0, 0, 0) and commands(c, None, **a)[0] == 0
    assert commands(c, 30, **a)[0] == 1.5 and commands(c, 3.3, **a)[0] == 0 and commands(c, 2.9, **a)[0] == -0.5
    assert commands(c, 3.25, **a, tgt_v=1.0)[0] == 1.0 and commands(c, 2.5, **a, tgt_v=-1.0)[0] == -1.5
    assert commands((0.9, 600, 170, 630, 190), 30, **a)[0] == 0
    low = (0.9, 310, 330, 330, 350)
    assert commands(low, 8, **a)[1] == -0.3 and commands(low, 8, **{**a, "alt": 2})[1] == 0 and commands((0.9, 310, 0, 330, 20), 8, **a)[1] == 0.3
    print("core selftest ok")

if __name__ == "__main__":
    selftest()
