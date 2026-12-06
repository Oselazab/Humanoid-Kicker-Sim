"""Humanoid kicker in Gazebo Harmonic with ros2_control.

  ros2 launch humanoid_kicker gazebo.launch.py            # GUI + RViz
  ros2 launch humanoid_kicker gazebo.launch.py headless:=true
  ros2 launch humanoid_kicker gazebo.launch.py kick:=true  # kick 6 s after start
"""
from pathlib import Path
from xml.sax.saxutils import escape

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def robot_description(share):
    """CAD URDF + Gazebo extras, with mesh and controller paths made absolute."""
    text = (share / 'urdf' / 'humanoid_kicker_gazebo.urdf').read_text()
    text = text.replace('filename="meshes/', f'filename="file://{share}/meshes/')
    return text.replace('CONTROLLER_CONFIG_PATH', escape(str(share / 'config' / 'controllers.yaml')))


def generate_launch_description():
    share = Path(get_package_share_directory('humanoid_kicker'))
    gazebo = Path(get_package_share_directory('ros_gz_sim'))
    world = share / 'worlds' / 'kick_field.sdf'
    headless = LaunchConfiguration('headless')

    def simulation(args, condition):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'{args} "{world}"'}.items(),
            condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('kick', default_value='false',
                              description='Play trajectories/kick_right.json once the controllers are up'),
        simulation('-r -s', IfCondition(headless)),
        simulation('-r', UnlessCondition(headless)),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                        '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                        '/model/ball/pose@geometry_msgs/msg/Pose[gz.msgs.Pose']),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(robot_description(share), value_type=str),
                          'use_sim_time': True}]),
        # torso origin is 0.195 m above the soles at the zero pose; drop from 2 mm higher
        Node(package='ros_gz_sim', executable='create',
             arguments=['-world', 'kick_field', '-name', 'humanoid_kicker',
                        '-topic', '/robot_description', '-z', '0.197']),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', 'kick_controller',
                        '--controller-manager-timeout', '60']),
        Node(package='rviz2', executable='rviz2', condition=UnlessCondition(headless),
             arguments=['-d', str(share / 'config' / 'kicker.rviz')],
             parameters=[{'use_sim_time': True}]),
        TimerAction(period=6.0, actions=[
            Node(package='humanoid_kicker', executable='play_kick', output='screen',
                 parameters=[{'use_sim_time': True}],
                 condition=IfCondition(LaunchConfiguration('kick')))]),
    ])
