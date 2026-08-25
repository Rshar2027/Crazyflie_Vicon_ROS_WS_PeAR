"""Bring up the Vicon stream and watch its health.

    ros2 launch crazyflie_vicon vicon_stack.launch.py
    ros2 launch crazyflie_vicon vicon_stack.launch.py hostname:=192.168.10.1

This is the thing to run first, in its own terminal, and leave running. Every
other tool in this package assumes the pose topic is already alive.

The Vicon client itself comes from vicon_receiver's own launch file rather than
being re-declared here -- one definition of how to talk to the Vicon PC, in the
package that owns it.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('crazyflie_vicon')
    default_params = os.path.join(pkg, 'config', 'crazyflie_vicon.yaml')

    vicon_receiver_launch = os.path.join(
        get_package_share_directory('vicon_receiver'),
        'launch', 'client.launch.py')

    args = [
        DeclareLaunchArgument(
            'hostname', default_value='192.168.10.1',
            description='Vicon server hostname or IP address.'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='Parameter file for the crazyflie_vicon nodes.'),
        DeclareLaunchArgument(
            'monitor', default_value='true',
            description='Also start the stream-health monitor.'),
    ]

    return LaunchDescription(args + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(vicon_receiver_launch),
            launch_arguments={'hostname': LaunchConfiguration('hostname')}.items(),
        ),
        Node(
            package='crazyflie_vicon',
            executable='vicon_monitor',
            name='vicon_pose_monitor',
            output='screen',
            emulate_tty=True,
            parameters=[LaunchConfiguration('params_file')],
            condition=IfCondition(LaunchConfiguration('monitor')),
        ),
    ])
