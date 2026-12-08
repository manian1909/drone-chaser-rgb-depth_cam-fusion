# drone_chase (ROS 2 Humble + Gazebo Garden)

Chase a drone using **only an RGB camera + a depth camera**. The model is just a file you pass in.

```
RGB image ──> detector_node ──(vision_msgs/Detection2DArray)──> chase_node ──> cmd_vel (Twist)
                (weights param)                       depth ──>     │
                                                                    └──> status (String)
```

| node | in | out | knows about |
|---|---|---|---|
| `detector_node` | `image` | `detections`, `annotated` | the weights file only |
| `chase_node` | `detections`, `depth` (32FC1 m or 16UC1 mm), `alt` (optional, safety only) | `cmd_vel`, `status` | boxes + depth only, no model |
| `target_mover` | sim only: flies the target, takes off both drones, logs truth to `sim_log.csv` | | |

Chase rules (same as `drone_detector/chase.py`): hold **3.0–3.5 m** (gap 3.25), match the target's speed, always back off when < 3.0 m,
turn first then advance, never descend below `min_alt` (3 m) or when altitude is unknown, hover if the detector goes quiet for 0.5 s.

## Run (WSL)

```bash
cd ~/chase_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install && source install/setup.bash
ros2 launch drone_chase sim.launch.py                 # Gazebo window + live boxes window (rqt_image_view)
ros2 launch drone_chase sim.launch.py gui:=false      # headless
~/chase_ws/run_test.sh                                # headless 5-min test + score table
```

Launch args: `weights:=` (.pt / .onnx / .engine, default `~/chase_ws/weights/model.pt`), `conf:=` (sim default 0.2), `imgsz:=`.
Swapping the model = change `weights:=`. Nothing else changes.

## Sim result (headless, CPU detector ~3 Hz)

Target hovers, flies away 1 m/s, sideways, flies AT the chaser, climbs, circles:
locked on 94% of the time, 76% of time 2.5–4.5 m (true centre-to-centre), closest 2.63 m, never collided.

Sim-only settings: `class_ids: [0, 2]`. The cartoon Gazebo X3 scores as "other" (class 2) up close. **Real flight: `[0]` only.**

## Record, replay, video (for testing by someone else)

```bash
~/chase_ws/record_demo.sh 600 ~/chase_demo                     # Gazebo GUI run, bag -> ~/chase_demo/bag, truth log -> sim_log.csv
ros2 run drone_chase make_video ~/chase_demo/bag demo.mp4      # Gazebo third-person view | detector view, with status text
ros2 launch drone_chase replay.launch.py bag:=$HOME/chase_demo/bag      # recorded RGB + depth -> detector + chase (no Gazebo)
ros2 run drone_chase replay_check                              # in a 2nd terminal; Ctrl-C prints lock rate and depth error vs truth
```
Bag inputs: `/chaser/camera/image` (rgb8 640x360), `/chaser/camera/depth_image` (32FC1 m), `/chaser/alt`, `/clock`.
Truth: `/model/{chaser,target}/odometry`. Recorded outputs: `/chase/detections`, `/chase/annotated`, `/chase_cmd`, `/chase/status`.
To test your own detector/controller, play only the inputs: `ros2 bag play <bag> --clock --topics /clock /chaser/camera/image /chaser/camera/depth_image /chaser/alt`.

Gazebo server and GUI run as two processes on purpose. In one process (`gz sim -r world`) the onboard camera also rendered the
GUI's green light marker; the detector took it for a drone and the chaser flew off towards it.

## On the Jetson (real drone, ZED)

Same two nodes, just remap topics. No Gazebo, no target_mover, no use_sim_time:

```bash
ros2 run drone_chase detector_node --ros-args -p weights:=/path/model.engine -p conf:=0.3 \
   -r image:=/zed/zed_node/left/image_rect_color -r detections:=/chase/detections -r annotated:=/chase/annotated
ros2 run drone_chase chase_node --ros-args -p width:=<rgb width> -p height:=<rgb height> -p hfov_deg:=<ZED hfov> \
   -r detections:=/chase/detections -r depth:=/zed/zed_node/depth/depth_registered -r alt:=<your altitude topic> -r cmd_vel:=<FC velocity topic>
```

`cmd_vel` is body frame: linear.x forward, linear.z **up**, angular.z rad/s (+ = left). Forward it to the flight controller in GUIDED/OFFBOARD
(e.g. a MAVROS `setpoint_velocity/cmd_vel_unstamped`). Keep the RC kill switch in hand.
