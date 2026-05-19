#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pkg_path = get_package_share_directory('ranger_mini_v3_gazebo')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    return LaunchDescription([

        # ===== 仿真 =====
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_path, 'launch', 'sim_bringup.launch.py')
            )
        ),

        # ===== 定位 =====
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_path, 'launch', 'localization.launch.py')
            )
        ),

        # ===== 导航 =====
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'autostart': 'true'
            }.items()
        ),
    ])