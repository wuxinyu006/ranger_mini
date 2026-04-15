#!/usr/bin/env python3
# Ubuntu 22.04 + ROS 2 Jazzy + Gazebo Harmonic (gz-sim 8.x)
# 使用 ros_gz_sim 启动仿真，并用 ros_gz_sim create 从 robot_description 生成模型。
# 与 URDF 中的 gz_ros2_control 插件一致；不要使用 gazebo_ros（Gazebo Classic）。

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_path = get_package_share_directory('ranger_mini_v3_gazebo')
    xacro_file = os.path.join(pkg_path, 'xacro', 'ranger_mini_gazebo.xacro')

    robot_description = ParameterValue(
        Command(['xacro', ' ',xacro_file]),
        value_type=str,
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
        ],
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ros_gz_sim'),
                'launch',
                'gz_sim.launch.py',
            ])
        ),
        launch_arguments=[
            ('gz_args', LaunchConfiguration('gz_args')),
        ],
    )

    # GZ -> ROS，单向用 [ 语法（见 ros_gz_bridge README）
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', LaunchConfiguration('world'),
            '-name', 'ranger_mini_v3',
            '-topic', 'robot_description',
            '-allow_renaming', 'true',
        ],
        output='screen',
    )

    delayed_spawn = TimerAction(period=5.0, actions=[spawn_entity])

    # 模型 spawn 完成后，加载并启动 ros2_control controllers
    controller_spawner = TimerAction(
        period=10.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'joint_state_broadcaster',
                    '-c', '/controller_manager',
                ],
                output='screen',
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'steering_controller',
                    '-c', '/controller_manager',
                ],
                output='screen',
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'wheels_controller',
                    '-c', '/controller_manager',
                ],
                output='screen',
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation clock if true',
        ),
        DeclareLaunchArgument(
            'gz_args',
            default_value='-r empty.sdf',
            description='Arguments passed to `gz sim` (must match installed Harmonic worlds)',
        ),
        DeclareLaunchArgument(
            'world',
            default_value='empty',
            description='World name for ros_gz_sim create (-world); must match empty.sdf <world name=...>',
        ),
        gz_sim,
        clock_bridge,
        robot_state_publisher_node,
        delayed_spawn,
        controller_spawner,
    ])
