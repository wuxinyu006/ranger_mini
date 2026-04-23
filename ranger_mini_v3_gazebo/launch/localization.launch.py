#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory('ranger_mini_v3_gazebo')

    default_map = os.path.join(pkg_path, 'maps', '4_211.yaml')
    amcl_params = os.path.join(pkg_path, 'config', 'amcl.yaml')
    sim_bringup_launch = os.path.join(pkg_path, 'launch', 'sim_bringup.launch.py')

    map_yaml = LaunchConfiguration('map')

    declare_map_cmd = DeclareLaunchArgument(
        'map',
        default_value=default_map,
        description='Full path to map yaml file'
    )

    sim_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_bringup_launch)
    )

    delayed_localization = TimerAction(
        period=15.0,
        actions=[
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[
                    {'use_sim_time': True},
                    {'yaml_filename': map_yaml},
                ]
            ),
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[amcl_params]
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                parameters=[
                    {'use_sim_time': True},
                    {'autostart': True},
                    {'node_names': ['map_server', 'amcl']},
                ]
            ),
        ]
    )

    return LaunchDescription([
        declare_map_cmd,
        sim_bringup,
        delayed_localization,
    ])