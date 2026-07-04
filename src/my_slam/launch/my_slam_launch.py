"""Launch the known-pose TurtleBot3 mapping validation node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('my_slam'), 'config', 'my_slam.yaml')

    return LaunchDescription([
        Node(
            package='my_slam',
            executable='slam_node',
            name='my_slam',
            output='screen',
            parameters=[config_file, {'use_sim_time': True}],
        ),
    ])
