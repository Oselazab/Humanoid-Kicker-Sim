"""Check the URDF in RViz with sliders (no physics):  ros2 launch humanoid_kicker display.launch.py"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('humanoid_kicker'))
    urdf = (share / 'urdf' / 'humanoid_kicker.urdf').read_text().replace(
        'filename="meshes/', f'filename="file://{share}/meshes/')
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(share / 'config' / 'kicker.rviz')]),
    ])
