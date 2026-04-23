#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node   # ✅ 新增

def generate_launch_description():
    pkg_path = get_package_share_directory('ranger_mini_v3_gazebo')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    default_map = os.path.join(pkg_path, 'maps', '4_211.yaml')
    default_params = os.path.join(pkg_path, 'config', 'nav2_params.yaml')

    return LaunchDescription([

        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('use_sim_time', default_value='true'),

        # =========================
        # 1️⃣ localization
        # =========================
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_path, 'launch', 'localization.launch.py')
            ),
            launch_arguments={
                'map': LaunchConfiguration('map')
            }.items()
        ),

        # =========================
        # 2️⃣ navigation
        # =========================
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')
            ),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'params_file': LaunchConfiguration('params_file'),
                'autostart': 'true'
            }.items()
        ),
    ])