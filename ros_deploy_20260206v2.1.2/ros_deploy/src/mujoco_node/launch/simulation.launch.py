#!/usr/bin/env python3

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    
    model_package_arg = DeclareLaunchArgument(
        'model_package',
        default_value='tienkung2_pro',
        description='The package containing the model'
    )

    model_file_arg = DeclareLaunchArgument(
        'model_file',
        default_value='assets/mjcf/tienkung.xml',
        description='Path to the model file relative to model_package'
    )

    model_package = LaunchConfiguration('model_package')
    model_file = LaunchConfiguration('model_file')
    
    mujoco_node = Node(
        package='mujoco_node',
        executable='mujoco_node',
        name='mujoco_simulation_node',
        output='screen',
        parameters=[{
            'model_package': model_package,
            'model_file': model_file
        }]
    )

    return LaunchDescription([
        model_package_arg,
        model_file_arg,
        mujoco_node
    ])
