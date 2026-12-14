# Drone detector + chase (Jetson Xavier + ZED + Cube Orange / ArduCopter)

Finds a drone in the camera image and, optionally, flies our drone to follow it at **3.0–3.5 m**.
Uses only the **RGB image (to find the drone)** and **ZED depth (to know how far it is)**. No lidar, no radar.

---

# >>> FIELD COMMANDS (copy-paste) <<<

> ## ⚠️ THE RC IS ALWAYS THE LEADER
> - The code **never arms** the Cube and **never switches its mode**. Only the pilot does, with the RC.
> - The code streams setpoints all the time, but PX4 **ignores them** until the pilot flips the RC to **OFFBOARD**.
> - Flip the RC out of OFFBOARD (Position / Stabilized / Altitude) and the pilot has the drone back **at once**. Disarm or kill on the RC always works.
> - **Never** send OFFBOARD or arm commands from the Jetson.

### One-time Cube setup (QGroundControl, do it once)
| Setting | Value | Why |
|---|---|---|
| Flight Modes → **Offboard switch** (`RC_MAP_OFFB_SW`) | a 2-position RC switch | the pilot hands control to the code with this switch |
| `COM_RC_OVERRIDE` | `2` (Offboard bit) | moving the sticks in OFFBOARD gives control back to the pilot |
| `COM_OF_LOSS_T` / `COM_OBL_RC_ACT` | `1.0` s / `Position` outdoors (`Altitude` indoors) | if the Jetson stops sending, PX4 leaves OFFBOARD by itself |

### Order every time
1. Power on. Check `/dev/ttyACM0` exists (run `ls /dev/ttyACM*` on the Jetson).
2. Start the command below and wait for `flight controller connected`.
3. **Pilot** arms with the RC and takes off in Position mode (or, for a bench test, just arms).
4. **Pilot** flips the Offboard switch: now the code drives. Flip it back at any time to take over.

### A. Bench test, props OFF, indoors (motors follow the target, 10 min, fresh recording)
Paste in the SSH window on the Jetson:
```bash
cd ~/drone_detect && pkill -INT -f "python3 [j]etson_detect_web"; sleep 3; rm -rf -- rec_2026*; : > cmds.log; python3 jetson_detect_web.py --conf 0.2 --mav /dev/ttyACM0 --fly --bench --record 600 --view 960
```
`--bench` = attitude + thrust, no GPS needed, ~half throttle. **PROPS OFF ONLY**: with props it would lift off with no position hold.

### B. Real chase flight, outdoors, GPS ok (10 min, fresh recording)
```bash
cd ~/drone_detect && pkill -INT -f "python3 [j]etson_detect_web"; sleep 3; rm -rf -- rec_2026*; : > cmds.log; python3 jetson_detect_web.py --conf 0.2 --mav /dev/ttyACM0 --fly --record 600 --view 960
```
Without GPS it sends zero velocity (hold). Check the log says `gps ... ok` before flipping to OFFBOARD.

### C. Track + record only, observer never arms (no `--fly`)
```bash
cd ~/drone_detect && pkill -INT -f "python3 [j]etson_detect_web"; sleep 3; rm -rf -- rec_2026*; : > cmds.log; python3 jetson_detect_web.py --conf 0.2 --mav /dev/ttyACM0 --record 600 --view 960
```

### D. Watch it live
- Video: open `http://172.20.10.5:8080` in the laptop browser.
- Commands: in a 2nd SSH window, run `tail -f ~/drone_detect/cmds.log`
- Stop early: **Ctrl-C** (the recording up to that point is kept).

### E. Copy the recording to the PC (video + log), then delete it from the Jetson
In **Git Bash on the PC**:
```bash
bash /c/Users/himan/Downloads/bullet_rgbd/drone_detector/fetch_rec.sh
```
Gives `practical_trial/rec_<time>.mp4` and `practical_trial/rec_<time>_cmds.log`. Resumable: if Wi-Fi drops, run it again. The Jetson copy is deleted only after every frame has arrived.

### F. Checks
| What | Command (on the Jetson) |
|---|---|
| Cube connected? mode, armed, GPS | `cd ~/drone_detect && timeout 15 python3 cube_check.py --mav /dev/ttyACM0` |
| Distance vs tape (10 s average, no recording) | run C without `--record`, then `./avg10.sh` |
| Jetson rebooted? | `uptime` (a few minutes = it lost power) |

### If something fails
| Message | Fix |
|---|---|
| `no heartbeat from flight controller` | `ls /dev/ttyACM*` is empty: replug the Cube USB (data cable), or power-cycle the Cube. The RC working does **not** prove USB works. |
| `cannot open ZED` | run again; else replug the ZED |
| SSH timed out | Jetson rebooted (power) or Wi-Fi dropped: wait 1-2 min, check power |
| Motors do not react | Cube not in OFFBOARD or not armed: the pilot does both on the RC |

---

## What is in this folder

| File | What it does |
|---|---|
| `model.pt` | The trained model (YOLO11s, 960 px). Classes 0 drone, 1 bird, 2 other; only drones are used. |
| `detect.py` | Loads the model. `DroneDetector()(frame)` → `[(conf, x1, y1, x2, y2), ...]`. Used by all scripts below. |
| `watch.py` | Laptop demo: play any video with live boxes. |
| `live.py` | **Detection only** (+ optional turn-to-face). Camera → boxes → distance → screen / recording. |
| `chase.py` | **Detection + navigation.** Everything in `live.py`, plus it flies the drone to follow the target. |
| `sim_chase.py` | Closed-loop simulation that tests `chase.py`'s flying rules (no hardware). |
| `JETSON_SETUP.md` | Older detailed notes (UART wiring, flight modes). This README replaces its steps. |

`chase.py` imports from `live.py` and `detect.py`, so **always copy the whole folder**, never one file.

## Input: camera or video, both work

| Source | Command | RGB | Distance |
|---|---|---|---|
| ZED camera live (on the drone) | `zed` | left camera | ZED depth, in metres |
| Side-by-side recording (RGB left, depth right) | path to the .mp4 | left half, detected automatically (`--sbs` forces it) | estimated from box size (the depth half is a picture, not metres) |
| Normal video / USB camera | path, or `0` | whole frame | estimated from box size |

Box-size distance assumes the target is ~0.5 m wide (`--drone-w`). It is rough (±1 m at 3 m); on the real drone ZED depth is used.

---

## 1. On your laptop (Windows), try it on a video

```
cd C:\Users\himan\Downloads\bullet_rgbd\drone_detector
pip install -r requirements.txt

python watch.py  "path\to\video.mp4"                 # just the boxes
python live.py   "path\to\video.mp4" --show           # boxes + distance
python chase.py  "path\to\video.mp4" --show           # boxes + distance + the flying commands it would send
python chase.py  "path\to\video.mp4" --show --record out.mp4   # also save it
```
Press **q** or **Esc** to stop. A replay can't show the drone really moving (the video doesn't change when the commands do);
it shows the detection and the commands. To test the flying itself, use `sim_chase.py` (section 4).

---

## 2. Set up the Jetson

### Jetson already in use by another team? Check first, install only what's missing

Don't reinstall anything that already works — you could break their setup.
```
ls /usr/local/zed                                                                 # exists = ZED SDK installed
python3 -c "import pyzed.sl; print('zed ok')"                                     # ZED Python API
python3 -c "import torch; print(torch.__version__, torch.cuda.is_available())"   # must end in True
python3 -c "import ultralytics, pymavlink; print('pkgs ok')"
```
| Result | Do this |
|---|---|
| `/usr/local/zed` exists but `import pyzed` fails | `python3 /usr/local/zed/get_python_api.py` (only adds the Python package) |
| `/usr/local/zed` missing | they don't use the ZED: full SDK install (step 4 below) — ask them first |
| torch prints `True` | don't touch torch. **Never** `pip install torch` on a Jetson (replaces the GPU build with a CPU one) |
| `ultralytics` / `pymavlink` missing | `pip install --user --no-deps ultralytics pymavlink`; if an import then fails, `pip install --user <that package>` |

Then go straight to step 5 (copy the folder) and step 6.
Only one program can use the ZED at a time: if their test is running, `live.py` / `chase.py` can't open the camera.

### Fresh Jetson (full setup, ~2–3 h)

1. **JetPack 5.1.x** (Ubuntu 20.04, Python 3.8). Check: `cat /etc/nv_tegra_release` shows R35.
2. **PyTorch:** install NVIDIA's PyTorch wheel for JetPack 5 (from NVIDIA's "PyTorch for Jetson" page).
   **Do not** `pip install torch` — that version has no GPU on Jetson.
3. **Python packages:**
   ```
   pip install ultralytics pymavlink
   python3 -c "import torch; print(torch.cuda.is_available())"     # must print True
   ```
4. **ZED SDK** for L4T 35 / JetPack 5 from stereolabs.com, then: `python3 /usr/local/zed/get_python_api.py`
   Check: `python3 -c "import pyzed.sl"` gives no error.
5. **Copy this folder** from the laptop:
   ```
   scp -r C:\Users\himan\Downloads\bullet_rgbd\drone_detector <user>@<jetson-ip>:~/
   ```
   (or a USB stick)
6. **Full speed + fast model** (on the Jetson):
   ```
   cd ~/drone_detector
   sudo nvpmodel -m 0 && sudo jetson_clocks          # repeat jetson_clocks after every reboot
   python3 live.py --selftest                         # "selftest ok"
   python3 chase.py --selftest                        # "chase selftest ok"
   python3 sim_chase.py                               # "ALL PASS"
   yolo export model=model.pt format=engine imgsz=960 half=True    # 10–20 min, makes model.engine
   ```
7. **Flight controller link** (only for `--mav`): USB cable Cube → Jetson = `/dev/ttyACM0`, use `--mav /dev/ttyACM0 --baud 115200`.
   (TELEM2 to the Jetson UART: see JETSON_SETUP.md section 2, then `--mav /dev/ttyTHS0 --baud 921600`.)
   Add yourself to the serial group once: `sudo usermod -aG dialout $USER`, then log out and in.
8. **RC flight modes** (Mission Planner → Flight Modes): one switch position each for **LOITER**, **GUIDED**, and **STABILIZE / ALT_HOLD**.

---

## 3. Run on the Jetson

### A. Detection only — `live.py`
```
python3 live.py zed --weights model.engine --show --record det1.mp4
```
- Red box = confirmed drone (seen in ≥3 of the last 5 frames), with distance in metres.
- Check **fps** top-left: want **15+**. If lower: export again with `imgsz=640` and add `--imgsz 640`.
- Without a monitor: drop `--show`, keep `--record`; look at the .mp4 afterwards.
- Log: `live_log.csv` (one row per frame).

### B. Detection + chase — `chase.py`

**Step 1 — camera only, no flight controller:**
```
python3 chase.py zed --weights model.engine --show
```
Hold the target in front of the camera. The top lines show `CHASING` and `fwd / up / yaw` commands. Nothing is sent anywhere.

**Step 2 — bench test, PROPS OFF, Cube connected:**
```
python3 chase.py zed --weights model.engine --mav /dev/ttyACM0 --baud 115200 --show
```
- Prints `flight controller connected`.
- RC to **GUIDED** → screen shows `GUIDED - SENDING`. Back to LOITER → `not GUIDED - pilot`.
- Move the target: far (>3.5 m) → `fwd +`, close (<3 m) → `fwd -`, to the right → `yaw +`, high → `up +`.

**Step 3 — flight:**
```
python3 chase.py zed --weights model.engine --mav /dev/ttyACM0 --baud 115200 --max-v 0.5 --record chase1.mp4
```
1. Wait for GPS 3D fix (GUIDED needs it).
2. Pilot arms and takes off in **LOITER**, climbs above **3 m**.
3. Target drone in front of the camera; screen/log shows `CHASING`.
4. Pilot flips to **GUIDED** → the drone turns to face the target, flies to 3.0–3.5 m from it, and follows.
5. **Take over any time:** flip to LOITER. The script stops sending at once.
6. Land in LOITER. Copy `chase1.mp4` and `chase_log.csv` off afterwards.

Start with `--max-v 0.5`; raise to 1.0–1.5 only after a clean flight.

### What chase.py does each frame (only while the RC is in GUIDED)

| Move | Rule | Limit |
|---|---|---|
| Turn | keep the target centred left–right | `--max-yaw` 20 °/s |
| Forward / back | hold `--gap` 3.25 m (band 3.0–3.5 m) and match the target's own speed | `--max-v` 1.5 m/s |
| Up / down | keep the target centred top–bottom | 0.3 m/s |

**Safety rules in the code**
- Not in GUIDED → sends nothing; the pilot flies.
- Target not confirmed (3 of 5 frames) or lost → all commands 0 → hover.
- Closer than 3.0 m → always backs away.
- Target near the image edge → turns first, never moves forward until it is centred.
- Never descends below `--min-alt` (3 m), and never descends if altitude is unknown.
- No distance available → no forward/back movement.
- Script stops or errors → sends a stop; if the program dies, ArduCopter stops by itself after ~3 s.

**What it does NOT do:** no obstacle avoidance (trees, walls, people are invisible to it); it cannot catch a target faster than `--max-v`;
it does not look behind when backing away. The pilot must watch at all times.

### Options

| Option | Meaning | Default |
|---|---|---|
| `--weights` | `model.pt` or `model.engine` (faster, Jetson) | model.pt |
| `--conf` | detection threshold; 0.4 = fewer false boxes | 0.3 (chase), 0.25 (live) |
| `--imgsz` | 960, or 640 if fps is too low (must match the export) | 960 |
| `--gap` | distance to hold from the target (m) | 3.25 |
| `--max-v` / `--max-yaw` | speed / turn limits | 1.5 m/s / 20 °/s |
| `--min-alt` | never descend below (m) | 3 |
| `--drone-w` | target width (m), for box-size distance | 0.5 |
| `--show` / `--record f.mp4` | window / save video | off |
| `--mav PORT --baud N` | connect to the flight controller | off (no flying) |

---

## 4. Testing the flying without flying

- **`python sim_chase.py`** — closed loop: a fake target moves, our drone moves by `chase.py`'s commands, the camera image is
  redrawn each frame. Includes 0.25 s camera+model delay, 0.4 s drone response lag, 10% missed detections, depth noise.
  Results (current code, all PASS):

  | Target | Closest | Settles at |
  |---|---|---|
  | still, 10 m ahead | 3.1 m | 3.3 m |
  | still, off to the side | 3.1 m | 3.3 m |
  | flies away at 1 m/s | 3.4 m | 3.8–3.9 m (trails a little) |
  | circles at 1 m/s | 2.5 m | 2.8–3.7 m |
  | flies straight at us at 1 m/s | 2.3 m | 3.3 m |
  | climbs while flying away | 3.3 m | 3.6–3.7 m |

  It is a simple physics model, not the real drone: it shows the rules work, not exact numbers.
- **Mission Planner simulator:** Simulation → Multirotor, take off, switch to GUIDED, then
  `python chase.py <video> --show --mav udp:127.0.0.1:14550`. Shows ArduCopter accepts and follows the commands
  (the video still doesn't react, so this tests the link, not the chase).
- **Bench test (section 3B step 2)** is the first real closed-loop test: carry the drone by hand and watch the commands.

## Known limits
- Model trained only on ground-camera footage; from a flying drone expect more misses and some false boxes.
- White litter on grass is sometimes detected as a drone; the 3-of-5 rule removes flicker but not litter that stays in view.
- Against a target charging straight at us, the gap can briefly drop to ~2.3 m (sim) because of camera delay.
