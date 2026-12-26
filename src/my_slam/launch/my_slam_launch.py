"""Launch the known-pose TurtleBot3 mapping validation node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    config_file = os.path.join(
        get_package_share_directory('my_slam'), 'config', 'my_slam.yaml')
    control_mode = LaunchConfiguration('control_mode')

    return LaunchDescription([
        DeclareLaunchArgument(
            'control_mode',
            default_value='off',
            description='Control mode: off or scripted. Manual teleop stays in the session console.',
        ),
        Node(
            package='my_slam',
            executable='slam_node',
            name='my_slam',
            output='screen',
            parameters=[config_file, {'use_sim_time': True}],
        ),
        Node(
            package='turtlebot_keyboard',
            executable='scripted_controller',
            name='scripted_controller',
            output='screen',
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(PythonExpression(["'", control_mode, "' == 'scripted'"])),
        ),
        LogInfo(
            msg='control_mode=manual is handled by the session_control_console pane',
            condition=IfCondition(PythonExpression(["'", control_mode, "' == 'manual'"])),
        ),
    ])
