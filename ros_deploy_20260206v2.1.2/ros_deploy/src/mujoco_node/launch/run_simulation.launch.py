#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    
    # Declare arguments
    model_package_arg = DeclareLaunchArgument(
        'model_package',
        default_value='tienkung2_pro',
        description='The package containing the model and config files'
    )
    
    model_file_arg = DeclareLaunchArgument(
        'model_file',
        default_value='assets/mjcf/tienkung.xml',
        description='Path to the model file relative to model_package'
    )

    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value='config/config_sim.yaml',
        description='Path to the control config file relative to model_package'
    )

    model_package = LaunchConfiguration('model_package')
    model_file = LaunchConfiguration('model_file')
    config_file = LaunchConfiguration('config_file')

    # 1. MuJoCo Simulation Node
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

    # 2. RL Control Node
    # We reproduce the ComposableNodeContainer from rl.launch.py but without joy_node
    # and with sim config.
    
    rl_control_container = ComposableNodeContainer(
        name='rl_control_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='rl_control_new',
                plugin='rl_control_new::RLControlNewPlugin',
                name='rl_control_new',
                parameters=[{
                    'use_sim_time': False, 
                    'model_package': model_package,
                    'config_file': config_file,
                }],
                extra_arguments=[{'use_intra_process_comms': True}]
            )
        ],
        output='screen',
        arguments=['--ros-args', '--log-level', 'info']
    )


        # 1. MuJoCo Simulation Node
    sim_joy = Node(
        package='sim_joy',
        executable='teleop_gui',
        name='sim_joy_node',
        output='screen'
    )

    return LaunchDescription([
        model_package_arg,
        model_file_arg,
        config_file_arg,
        mujoco_node,
        sim_joy,
        TimerAction(period=2.0, actions=[rl_control_container]), # Start control slightly after sim
    ])
