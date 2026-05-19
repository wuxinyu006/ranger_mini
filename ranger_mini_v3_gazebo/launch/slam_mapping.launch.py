#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory('ranger_mini_v3_gazebo')

    sim_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_path, 'launch', 'sim_bringup.launch.py')
        )
    )

    # 延迟启动 slam_toolbox，等 /clock、TF、/odom、/scan 稳定后再建图
    delayed_slam_toolbox = TimerAction(
        period=15.0,
        actions=[
            Node(
                package='slam_toolbox',
                executable='sync_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[
                    {'use_sim_time': True},
                    {'scan_topic': '/scan_raw'},
                    {'base_frame': 'base_link'},
                    {'odom_frame': 'odom'},
                    {'map_frame': 'map'},
                    {'transform_timeout': 0.2},
                    {'tf_buffer_duration': 30.0},
                    {'minimum_time_interval': 0.1},
                ],
            )
        ],
    )

    return LaunchDescription([
        sim_bringup,
        delayed_slam_toolbox,
    ])