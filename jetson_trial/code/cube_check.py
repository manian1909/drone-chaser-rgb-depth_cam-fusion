"""Bench check of the Jetson -> Cube Orange link. PROPS OFF.

  python3 cube_check.py --mav /dev/ttyACM0 --baud 115200            # listen only: link, mode, GPS, EKF, speed
  python3 cube_check.py --mav /dev/ttyACM0 --baud 115200 --send     # also send chase commands (needs GUIDED), check the Cube took them

With --send it sends exactly what chase.py sends (body-frame velocity + yaw rate), 2 s each: hold, fwd 0.5, back 0.5, up 0.3, yaw 10 deg/s,
then zero. ArduCopter answers in GUIDED with POSITION_TARGET_LOCAL_NED = the target it is now flying to; we compare that to what we sent.
"""
import argparse, math, time
from chase import Link

ap = argparse.ArgumentParser(); ap.add_argument("--mav", required=True); ap.add_argument("--baud", type=int, default=115200)
ap.add_argument("--send", action="store_true"); a = ap.parse_args()
L = Link(a.mav, a.baud)
end = time.time() + 5
while time.time() < end: L.poll(); time.sleep(0.1)
print(f"{'PX4' if L.px4 else 'ArduPilot'}  mode {hex(L.mode or 0)} ({'GUIDED/OFFBOARD' if L.poll() else 'not GUIDED/OFFBOARD'})  armed {L.armed}  GPS fix {L.fix} sats {L.sats}  gps_ok {L.gps_ok()}  "
      f"alt {L.alt}  measured fwd speed {L.my_vx}")
if not a.send: raise SystemExit
if not L.poll(): raise SystemExit("switch to GUIDED on the RC first (props off)")
for name, (vx, vz, yaw) in {"hold": (0, 0, 0), "fwd 0.5": (0.5, 0, 0), "back 0.5": (-0.5, 0, 0), "up 0.3": (0, -0.3, 0), "yaw 10": (0, 0, 10)}.items():
    got, end = None, time.time() + 2
    while time.time() < end:
        L.send(vx, vz, yaw)
        if (m := L.m.recv_match(type="POSITION_TARGET_LOCAL_NED", blocking=True, timeout=0.1)): got = m
    if got is None: print(f"{name:9s} NO echo from the Cube (disarmed ArduCopter may not echo; arm props-off to see it)"); continue
    sp = math.hypot(got.vx, got.vy)
    print(f"{name:9s} sent fwd {vx:+.1f} down {vz:+.1f} yaw {yaw:+.0f}  ->  Cube target horiz {sp:.2f} down {got.vz:+.2f} yaw_rate {math.degrees(got.yaw_rate):+.0f}  "
          + ("OK" if abs(sp - abs(vx)) < 0.15 and abs(got.vz - vz) < 0.15 else "MISMATCH"))
L.send(0, 0, 0); print("sent zero (hover)")
