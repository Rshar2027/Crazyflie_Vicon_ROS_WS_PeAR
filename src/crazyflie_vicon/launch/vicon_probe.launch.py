"""Record a passive Vicon capture and report on the rigid body.

    ros2 launch crazyflie_vicon vicon_probe.launch.py
    ros2 launch crazyflie_vicon vicon_probe.launch.py duration:=60.0

Non-interactive, so it launches cleanly. The guided bench tests
(preflight_check, frame_test, motor_test, tilt_origin_check) prompt and read
the keyboard, and `ros2 launch` does not give a child process a usable stdin --
run those with `ros2 run` from a terminal you are sitting at.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            'topic', default_value='/vicon/crazyflie_001_n1/crazyflie_001_n1',
            description='Vicon pose topic to probe.'),
        DeclareLaunchArgument(
            'duration', default_value='30.0',
            description='Seconds of pose data to record before reporting.'),
        DeclareLaunchArgument(
            'output', default_value='vicon_probe.csv',
            description='Where to write the raw capture.'),
    ]

    return LaunchDescription(args + [
        Node(
            package='crazyflie_vicon',
            executable='vicon_probe',
            name='vicon_probe',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'topic': LaunchConfiguration('topic'),
                'duration': ParameterValue(
                    LaunchConfiguration('duration'), value_type=float),
                'output': LaunchConfiguration('output'),
            }],
        ),
    ])
