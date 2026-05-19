#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node


def generate_launch_description():

    pkg_path = get_package_share_directory('ranger_mini_v3_gazebo')

    real_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_path, 'launch', 'real_robot.launch.py')
        )
    )

    pointcloud_to_laserscan_node = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='pointcloud_to_laserscan',
                executable='pointcloud_to_laserscan_node',
                name='pointcloud_to_laserscan',
                output='screen',
                remappings=[
                    ('cloud_in', '/rslidar_points'),
                    ('scan', '/scan'),
                ],
                parameters=[{
                    'target_frame': 'base_link',
                    'transform_tolerance': 0.3,
                    'min_height': -0.2,
                    'max_height': 0.5,
                    'angle_min': -3.14,
                    'angle_max': 3.14,
                    'angle_increment': 0.005,
                    'range_min': 0.2,
                    'range_max': 30.0,
                    'use_inf': True,
                }]
            )
        ]
    )

    delayed_slam_toolbox = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='slam_toolbox',
                executable='async_slam_toolbox_node',
                name='slam_toolbox',
                output='screen',
                parameters=[
                    {'use_sim_time': False},
                    {'scan_topic': '/scan'},
                    {'base_frame': 'base_link'},
                    {'odom_frame': 'odom'},
                    {'map_frame': 'map'},
                    {'transform_timeout': 0.3},
                    {'tf_buffer_duration': 30.0},
                    {'minimum_time_interval': 0.1},
                    {'resolution': 0.05},
                    {'max_laser_range': 30.0},
                ],
            )
        ],
    )

    return LaunchDescription([
        real_bringup,
        pointcloud_to_laserscan_node,
        delayed_slam_toolbox,
    ])