# drone-chaser-rgb-depth_cam-fusion

A chaser drone that finds a target drone with a YOLO model on the RGB camera, reads the distance from the depth camera, and keeps a safe gap of 3.0 to 3.5 m. It runs in ROS 2 Humble with Gazebo Garden. The only inputs to the chase are RGB and depth (altitude is used only to stop the drone from going below a minimum height).

## What is here

| Path | What it is |
|---|---|
| `gazebo_chase_demo.mp4` | 100 s of sim time at real speed. Left: Gazebo view from behind the chaser. Right: the chaser's onboard camera with detector boxes. Bottom: time, target manoeuvre, true distance, chase status and commands. |
| `chase_demo_bag/` | ROS 2 Humble bag (sqlite3, zstd) of the same run: inputs, ground truth and our outputs. Stored with Git LFS (823 MB). |
| `sim_log.csv` | 20 Hz log of the run: sim time, manoeuvre, true distance, altitude, commands, chase status. |
| `replay_check.csv` | Result of replaying the bag through our nodes (depth reading vs true distance). |
| `chase_ws/` | ROS 2 package `drone_chase`, `weights/model.pt` (YOLO11s, 960) and run scripts. |
| `Report_Phase2.pdf` / `.docx` | Full report with all the numbers. |
| `logs/demo_run_2026-12-07/` | `launch.log` (all node output), `bag.log`, `score.txt` of the recorded run (same run as the video and bag). The tracebacks at the end of `launch.log` come from Ctrl-C at shutdown only, and are fixed in this `chase_ws`. |
| `logs/check_run_2026-12-08/` | 90 s Gazebo GUI check run with the fixed code (clean shutdown, hover sent on exit), plus `replay_launch.log` / `replay_check.log` from a 60 s replay of the demo bag. The only ERROR lines are gz sim being slow to stop after Ctrl-C, which is harmless. |

## Getting the bag

The bag is stored with Git LFS, so install it before cloning:

```bash
sudo apt install git-lfs && git lfs install
git clone https://github.com/manian1909/drone-chaser-rgb-depth_cam-fusion.git
```

If you cloned without LFS, run `git lfs pull` inside the repo. Without it, `bag_0.db3.zstd` is only a small pointer file.

## Topics in the bag

| Group | Topics |
|---|---|
| Inputs | `/chaser/camera/image` (sensor_msgs/Image rgb8 640x360, 15 Hz sim time, 110 deg HFOV), `/chaser/camera/depth_image` (32FC1 metres), `/chaser/alt` (std_msgs/Float64, only for the min altitude rule), `/clock` |
| Truth | `/model/chaser/odometry`, `/model/target/odometry` |
| Ours | `/chase/detections` (vision_msgs/Detection2DArray), `/chase/annotated`, `/chase_cmd` (Twist), `/chase/status` |
| Extra | `/chaser/spectator` (third-person camera used for the video) |

## Requirements

Ubuntu 22.04 (or WSL), ROS 2 Humble, `ros-humble-vision-msgs`, `ros-humble-cv-bridge`, and python3 `ultralytics`.
Gazebo Garden + ros_gz is only needed for the live simulation, not for the replay.

## 1. Build

```bash
mkdir -p ~/chase_ws && cp -r chase_ws/* ~/chase_ws/ && cd ~/chase_ws
source /opt/ros/humble/setup.bash && colcon build --symlink-install && source install/setup.bash
export CHASE_VENV=/path/to/venv   # only if ultralytics is installed in a venv
```

## 2. Test your own detector or controller on the recorded input

```bash
ros2 bag play chase_demo_bag --clock --topics /clock /chaser/camera/image /chaser/camera/depth_image /chaser/alt
```

Subscribe to the image and depth topics with `use_sim_time:=true`. For the true distance, compare against `/model/*/odometry`.

## 3. Replay through our nodes and score against the truth

```bash
# terminal 1  (add weights:=other.pt to try another model)
ros2 launch drone_chase replay.launch.py bag:=$PWD/chase_demo_bag
# terminal 2  (Ctrl-C when the bag ends; prints the lock rate and depth error)
ros2 run drone_chase replay_check
```

Our result with the current code: 388 status messages, 95% locked, 96% with a depth reading, median |depth - true| 0.33 m. Depth sees the near surface of the target, while the true distance is centre to centre. Before the depth sync fix (2026-12-08) only 75% of messages had a depth reading; see Section 6 of the report.

## 4. Run the live simulation (needs Gazebo Garden)

```bash
ros2 launch drone_chase sim.launch.py      # Gazebo window + live detector window
~/chase_ws/run_test.sh                     # headless run + score table
~/chase_ws/record_demo.sh 600              # GUI run recorded to a bag, then: ros2 run drone_chase make_video <out>/bag
```

The replay is open loop: the recorded camera does not react to new commands, so it tests perception and command generation. Closed-loop testing needs the live simulation (step 4).

## Results (from the report)

| Run | Locked on target | Within 2.5 to 4.5 m | Closest |
|---|---|---|---|
| Headless | 97.5% | 76.3% | 2.63 m |
| GUI, recorded (the video) | 95.9% | 58.1% | 2.32 m |

In the GUI run the detector runs at about 3 Hz on CPU, which is why the gap drifts more there.

