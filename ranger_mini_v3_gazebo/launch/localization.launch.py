#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory('ranger_mini_v3_gazebo')

    map_file = os.path.join(pkg_path, 'maps', '5_9.yaml')

    return LaunchDescription([

        Node(
            package='nav2_map_server',
            executable='map_server',
            parameters=[{
                'yaml_filename': map_file,
                'use_sim_time': True
            }],
            output='screen'
        ),

        Node(
            package='nav2_amcl',
            executable='amcl',
            parameters=[{
                'use_sim_time': True
            }],
            output='screen'
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'node_names': ['map_server', 'amcl']
            }],
            output='screen'
        ),
    ])