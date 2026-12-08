"""Autonomous play, every node at once.

  ros2 launch kicker_autonomy autonomy.launch.py                        # MuJoCo robot + camera (no hardware)
  ros2 launch kicker_autonomy autonomy.launch.py mode:=robot camera:=0  # real robot, overhead webcam
  ros2 launch kicker_autonomy autonomy.launch.py mode:=robot source:=udp   # match: shared field camera

mode:=sim    mujoco_sim stands in for the robot and renders the overhead camera
mode:=robot  motion_control drives the ESP32 at robot_ip over Wi-Fi
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def nodes(context):
    a = {k: LaunchConfiguration(k).perform(context) for k in
         ("mode", "source", "camera", "calib", "robot_ip", "rviz", "speed", "seed", "log_dir", "marker_id")}
    sim = a["mode"] == "sim"
    source = a["source"] or ("topic" if sim else "camera")
    share = Path(get_package_share_directory("humanoid_kicker"))
    urdf = (share / "urdf" / "humanoid_kicker.urdf").read_text().replace(
        'filename="meshes/', f'filename="file://{share}/meshes/')
    mine = Path(get_package_share_directory("kicker_autonomy"))
    out = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": ParameterValue(urdf, value_type=str)}]),
        Node(package="kicker_autonomy", executable="perception", output="screen",
             parameters=[{"source": source, "camera_index": int(a["camera"]), "calib": a["calib"],
                          "robot_marker_id": int(a["marker_id"])}]),
        Node(package="kicker_autonomy", executable="behavior", output="screen",
             parameters=[{"restart_after_goal": sim}]),
        Node(package="kicker_autonomy", executable="leg_ik", output="screen",
             parameters=[{"log_dir": a["log_dir"]}]),
        Node(package="kicker_autonomy", executable="field_viz"),
    ]
    if sim:
        out.append(Node(package="kicker_autonomy", executable="mujoco_sim", output="screen",
                        parameters=[{"speed": float(a["speed"]), "seed": int(a["seed"]), "respawn_ball": True}]))
    else:
        out.append(Node(package="kicker_autonomy", executable="motion_control", output="screen",
                        parameters=[{"robot_ip": a["robot_ip"]}]))
    if a["rviz"] == "true":
        out.append(Node(package="rviz2", executable="rviz2", arguments=["-d", str(mine / "config" / "autonomy.rviz")]))
    return out


def generate_launch_description():
    args = dict(mode="sim", source="", camera="0", calib="", robot_ip="192.168.4.1", rviz="true",
                speed="1.0", seed="0", log_dir="", marker_id="10")
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args.items()]
                             + [OpaqueFunction(function=nodes)])
