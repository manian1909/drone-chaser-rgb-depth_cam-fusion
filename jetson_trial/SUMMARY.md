# Drone chaser with RGB + depth fusion: trial summary (13 Dec 2026)

**Team:** Himank Singhvi (2023101027), Kaamya Dasika (2023102034)

## Implemented: software simulation + hardware demo
- **PyBullet simulation:** the chase controller was first built and tested in a PyBullet simulation with RGB-D camera input.
- **Gazebo + ROS 2 simulation:** the full pipeline (detection, depth fusion, chase control) ran in ROS 2 Humble with Gazebo, flown in PX4 SITL.
- **Training:** a YOLO11s detector (drone, bird, other) was trained and exported to TensorRT FP16 at 960 px for the Jetson.
- **Detection works, day and night:** the model on the Jetson Xavier NX detects the target drone live from the ZED 2i in both daytime and night-time tests, processing at about **11 fps**.
- **Tracking works:** the target is followed across the frame and the tracker issues forward, vertical and yaw commands in real time (see the videos and `*_cmds.log`).
- **Distance works:** ZED depth matched the tape measure with 0.45 m mean error on 6 tape-measure tests (`distance_test/distance_error_tape_vs_zed.csv`).
- **Flight controller link works:** every command reached the Cube Orange+ (PX4) over MAVLink; mode, arming and GPS state were read back on each frame.
- **Autopilot works:** with the RC in OFFBOARD and the props removed, the motors changed speed whenever the target drone changed direction, confirming the full detect, track, command and motor chain on real hardware without flying.
- **The RC stays the leader:** the code never arms or switches mode; the pilot hands over with the OFFBOARD switch and takes back control at any time.
