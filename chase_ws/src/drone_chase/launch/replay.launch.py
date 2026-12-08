"""Replay a recorded bag (RGB + depth + alt) through detector + chase. No Gazebo needed.

  ros2 launch drone_chase replay.launch.py bag:=$HOME/chase_demo/bag              # outputs on /replay/*
  ros2 launch drone_chase replay.launch.py bag:=... weights:=/path/other.pt        # same input, another model
To test your OWN nodes instead: `ros2 bag play <bag> --clock` and subscribe to /chaser/camera/image + /chaser/camera/depth_image.
Open loop: the recorded camera does not react to the replayed commands, so compare commands, not flight.
"""
import glob, os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration as L
from launch_ros.actions import Node

VENV = os.path.expanduser(os.environ.get("CHASE_VENV", "~/bullet_cam_venv"))
SITE = (glob.glob(f"{VENV}/lib/python3*/site-packages") or [""])[0]
ENV = {"PYTHONPATH": f"{SITE}:{os.environ.get('PYTHONPATH', '')}", "YOLO_CONFIG_DIR": "/tmp/Ultralytics"}
INPUTS = ["/clock", "/chaser/camera/image", "/chaser/camera/depth_image", "/chaser/alt", "/model/chaser/odometry", "/model/target/odometry"]  # odometry: truth, for replay_check only

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("bag"),
        DeclareLaunchArgument("weights", default_value=os.path.expanduser("~/chase_ws/weights/model.pt")),
        DeclareLaunchArgument("conf", default_value="0.2"),
        DeclareLaunchArgument("rate", default_value="1.0"),  # bag time = wall time of the recording, so 1.0 = same pace the live detector saw
        ExecuteProcess(cmd=["ros2", "bag", "play", L("bag"), "--clock", "--rate", L("rate"), "--topics", *INPUTS], output="screen"),
        Node(package="drone_chase", executable="detector_node", additional_env=ENV, output="screen",
             parameters=[{"use_sim_time": True, "weights": L("weights"), "conf": L("conf"), "imgsz": 640, "class_ids": [0, 2]}],
             remappings=[("image", "/chaser/camera/image"), ("detections", "/replay/detections"), ("annotated", "/replay/annotated")]),
        Node(package="drone_chase", executable="chase_node", output="screen",
             parameters=[{"use_sim_time": True, "width": 640, "height": 360, "hfov_deg": 110.0, "gap": 3.25}],
             remappings=[("detections", "/replay/detections"), ("depth", "/chaser/camera/depth_image"),
                         ("alt", "/chaser/alt"), ("cmd_vel", "/replay/cmd"), ("status", "/replay/status")]),
    ])
