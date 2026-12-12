# Practical trial: drone detection + chase commands on Jetson (12 Dec 2026)

Real hardware test of the detector and chase controller. The ZED 2i camera on the drone looks at a target drone
that is moved by hand; the Jetson detects it, measures distance and prints the commands it **would** send to the
autopilot. **DRY RUN: nothing was sent to the flight controller.**

## Setup

| Item | Value |
|---|---|
| Computer | Jetson Xavier NX, JetPack 5.1 (L4T 35.2.1), Ubuntu 20.04, Python 3.8 |
| Camera | ZED 2i (USB), HD720, depth used for distance |
| Model | YOLO11s drone detector (`code/model640.onnx`, `code/model960.onnx`), class 0 = drone |
| Script | `code/jetson_detect_web.py` (uses `code/live.py`, `code/chase.py`) |
| Controller | gap 3.25 m (hold band 3.0–3.5 m), max speed 1.5 m/s, max yaw 20 deg/s |
| Confirmation | box must appear in 2 of last 4 frames (orange = seen, red = confirmed) |
| Location | indoor lab, drone moved by hand on the floor and held in the air |

Live view: `http://<jetson-ip>:8080`; commands: `tail -f ~/drone_detect/cmds.log`.

## Trial 1 – CPU (onnxruntime, 640 px input) ~16:05

File: `recordings/trial1_cpu_phone_video.mp4` (phone video of the browser).

- ~1.2 fps, confidence 0.25–0.48, detection intermittent (~20 % of log lines CHASING, 50 vs 203).
- Causes: drone only 20–30 px wide at 640 input, motion blur at low fps, scene unlike training data.
- Controller logic was correct when detected (1.67 m → back off −1.50 m/s; 3.50 m → +0.30; 3.0–3.28 m → hold).

## Changes made for trial 2

1. Moved inference to the Jetson GPU: installed TensorRT 8.5.2 + CUDA runtime, built an FP16 engine
   (`trtexec --onnx=model960.onnx --saveEngine=model960.engine --fp16`, ~37 min build).
2. Input size 640 → 960 px (small far drones get more pixels).
3. Confirmation 3-of-5 → 2-of-4 frames.
4. Fix: `import pyzed.sl` before TensorRT (otherwise "cannot allocate memory in static TLS block").

GPU inference: **~31 ms/frame** (vs ~580 ms on CPU).

## Trial 2 – GPU (TensorRT FP16, 960 px) 17:53:30–17:55:30

Files:
- `recordings/trial2_gpu_session_20261212_175330.mp4` – 2 min recording of the browser stream (boxes + overlay), recorded on the PC.
- `recordings/trial2_gpu_cmds_20261212_175330.log` – every command line the controller produced (whole Jetson run; the
  recording covers 17:53:30–17:55:30).
- `recordings/trial2_frames_every8s.jpg`, `recordings/trial2_frames_every20s.jpg` – contact sheets of frames from the video.

### Results

| Metric | Trial 1 (CPU) | Trial 2 (GPU) |
|---|---|---|
| Frame rate | ~1.2 fps | **11–12 fps** |
| Lines tracking (CHASING) | ~20 % | **64 %** (861 / 1351) |
| Confidence on drone | 0.25–0.48 | 0.27–0.78 |
| False boxes seen | – | none in sampled frames |

Distance while tracking: min 2.08 m, median 3.55 m, max 4.39 m.

Tracking per 10 s window (CHASING / SEARCHING lines):

| Time | CHASING | SEARCHING | Note |
|---|---|---|---|
| 17:53:30 | 8 | 104 | setting up |
| 17:53:40 | 100 | 14 | |
| 17:53:50 | 83 | 34 | |
| 17:54:00 | 65 | 45 | |
| 17:54:10 | 48 | 61 | drone covered by hand/body |
| 17:54:20 | 73 | 37 | |
| 17:54:30 | 29 | 82 | drone covered by hand/body |
| 17:54:40 | 77 | 37 | |
| 17:54:50 | 75 | 38 | |
| 17:55:00 | 76 | 37 | |
| 17:55:10–20 | 227 | 1 | drone still, in clear view |

### Commands vs situation (checked against video frames)

| Situation | Detection | Command | Correct |
|---|---|---|---|
| Drone on floor, close (~2.1–2.3 m) | red box | fwd −1.50 (back off) | yes |
| Drone held up by hand, ~3.6–4.0 m | red box, conf 0.60–0.78 | fwd +1.5, up +0.3 | yes |
| Drone ~3.45 m (in band) | red box | fwd 0.00 (hold) | yes |
| Drone on floor far, ~3.5–3.6 m | red box | fwd +1.5 | yes |
| Drone hidden by hand while picking it up | no box | hover | yes |

## Trials 3–5 – full-rate recording on the Jetson (GPU, conf 0.2)

The browser-stream recording of trial 2 only got ~4 fps to the PC (hotspot bandwidth). For these runs every
processed frame was saved on the Jetson (`--record N`), then copied to the PC and assembled at real speed
from the frame timestamps (`code/fetch_rec.sh`).

Command on the Jetson:
`python3 jetson_detect_web.py --conf 0.2 --record 120` (or 360)

| Trial | Video | Commands log | Frames | Length | fps |
|---|---|---|---|---|---|
| 3 | `recordings/rec_20261212_181935.mp4` | `recordings/rec_20261212_181935_cmds.log` | 1225 | 2 min | ~10.5 |
| 4 | `recordings/rec_20261212_182216.mp4` | `recordings/rec_20261212_182216_cmds.log` | 1249 | 118 s | 10.6 |
| 5 | `recordings/rec_20261212_183025.mp4` | `recordings/rec_20261212_183025_cmds.log` | 3836 | 358 s | 10.7 |

Trial 5 frame timing: largest gap between frames 0.25 s, no gaps over 0.3 s. Detection quality of trials 3–5 not yet analysed.

## Conclusions

- The full chain (ZED → detector → distance → controller) works in real time on the Jetson GPU.
- Detection loss is mostly due to occlusion by the person moving the drone.
- Weak point: low confidence (~0.27–0.47) for a far drone flat on the floor, close to the 0.25 threshold.

## Next steps

1. Retrain with a few hundred labelled frames from this environment to raise confidence.
2. Use GPS velocity from the flight controller (`GLOBAL_POSITION_INT`) as our own speed in `Closing.update`
   instead of the commanded speed, to get the target's true velocity/acceleration (needs GPS on the FC; outdoors only,
   or ZED visual-inertial tracking indoors).
3. Connect the flight controller and confirm firmware (chase.py speaks ArduPilot GUIDED; PX4 needs OFFBOARD).

## Limits of this report

Trial 2: only 15 frames of the video were inspected by eye; the rest is from the command log.
