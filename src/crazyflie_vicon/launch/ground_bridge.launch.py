"""Forward the Vicon pose stream to a vehicle over UDP.

    ros2 launch crazyflie_vicon ground_bridge.launch.py
    ros2 launch crazyflie_vicon ground_bridge.launch.py \\
        topic:=/vicon/flapper1/flapper1 target_ip:=172.20.10.2

Assumes the Vicon stream is already up (vicon_stack.launch.py).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            'topic', default_value='/vicon/flapper1/flapper1',
            description='Vicon pose topic to forward.'),
        DeclareLaunchArgument(
            'target_ip', default_value='172.20.10.2',
            description='IP address the pose datagrams are sent to.'),
        DeclareLaunchArgument(
            'target_port', default_value='51001',
            description='UDP port the pose datagrams are sent to.'),
    ]

    return LaunchDescription(args + [
        Node(
            package='crazyflie_vicon',
            executable='ground_sender',
            name='pose_sender',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'topic': LaunchConfiguration('topic'),
                'target_ip': LaunchConfiguration('target_ip'),
                'target_port': ParameterValue(
                    LaunchConfiguration('target_port'), value_type=int),
            }],
        ),
    ])
