"""Gazebo GUI + bridge + detector + chase + target mover + live image window.

  ros2 launch drone_chase sim.launch.py                              # default weights ~/chase_ws/weights/model.pt
  ros2 launch drone_chase sim.launch.py weights:=/path/other.onnx conf:=0.25 gui:=false
"""
import glob, os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration as L
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

VENV = os.path.expanduser(os.environ.get("CHASE_VENV", "~/bullet_cam_venv"))
SITE = (glob.glob(f"{VENV}/lib/python3*/site-packages") or [""])[0]
ENV = {"PYTHONPATH": f"{SITE}:{os.environ.get('PYTHONPATH', '')}"}   # ultralytics/torch live in the venv, rclpy in /opt/ros
ENV["YOLO_CONFIG_DIR"] = "/tmp/Ultralytics"

def generate_launch_description():
    share = get_package_share_directory("drone_chase")
    world = os.path.join(share, "worlds", "chase.sdf")
    bridge = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
              "/chaser/camera/image@sensor_msgs/msg/Image[gz.msgs.Image",
              "/chaser/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image",
              "/chaser/spectator@sensor_msgs/msg/Image[gz.msgs.Image",  # third-person view, demo video only
              "/model/chaser/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
              "/model/target/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry"]
    for n in ("chaser", "target"):
        bridge += [f"/{n}/gazebo/command/twist@geometry_msgs/msg/Twist]gz.msgs.Twist", f"/{n}/enable@std_msgs/msg/Bool]gz.msgs.Boolean"]
    return LaunchDescription([
        DeclareLaunchArgument("weights", default_value=os.path.expanduser("~/chase_ws/weights/model.pt")),
        DeclareLaunchArgument("conf", default_value="0.2"),  # sim X3 is ~20 px wide at 6 m and scores ~0.3
        DeclareLaunchArgument("imgsz", default_value="640"),
        DeclareLaunchArgument("gui", default_value="true"),
        # server and GUI as separate processes: in one process the onboard camera also renders GUI-only visuals
        # (the sun's green wireframe), which the detector took for a drone
        ExecuteProcess(cmd=["gz", "sim", "-r", "-s", world], output="screen", condition=IfCondition(L("gui"))),
        ExecuteProcess(cmd=["gz", "sim", "-g"], output="screen", condition=IfCondition(L("gui"))),
        ExecuteProcess(cmd=["gz", "sim", "-r", "-s", "--headless-rendering", world], output="screen", condition=UnlessCondition(L("gui"))),
        Node(package="ros_gz_bridge", executable="parameter_bridge", arguments=bridge, output="screen"),
        Node(package="drone_chase", executable="detector_node", additional_env=ENV, output="screen",
             parameters=[{"use_sim_time": True, "weights": L("weights"), "conf": L("conf"), "imgsz": L("imgsz"),
                          "class_ids": [0, 2]}],  # the cartoon Gazebo X3 scores as 'other' (2) up close; real flight: [0] only
             remappings=[("image", "/chaser/camera/image"), ("detections", "/chase/detections"), ("annotated", "/chase/annotated")]),
        Node(package="drone_chase", executable="chase_node", output="screen",
             parameters=[{"use_sim_time": True, "width": 640, "height": 360, "hfov_deg": 110.0, "gap": 3.25}],
             remappings=[("detections", "/chase/detections"), ("depth", "/chaser/camera/depth_image"),
                         ("alt", "/chaser/alt"), ("cmd_vel", "/chase_cmd"), ("status", "/chase/status")]),
        Node(package="drone_chase", executable="target_mover", output="screen", parameters=[{"use_sim_time": True}],
             remappings=[("chaser/cmd_vel", "/chaser/gazebo/command/twist"), ("target/cmd_vel", "/target/gazebo/command/twist"),
                         ("chaser/odom", "/model/chaser/odometry"), ("target/odom", "/model/target/odometry"),
                         ("chase_status", "/chase/status")]),
        Node(package="rqt_image_view", executable="rqt_image_view", arguments=["/chase/annotated"], condition=IfCondition(L("gui"))),
    ])
