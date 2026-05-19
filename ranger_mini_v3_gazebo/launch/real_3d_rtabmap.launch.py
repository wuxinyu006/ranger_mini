#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory('ranger_mini_v3_gazebo')

    # 启动真实机器人底层 bringup
    # TF、雷达、相机、底盘都由 real_robot.launch.py 管理
    real_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_path, 'launch', 'real_robot.launch.py')
        )
    )

    # RTAB-Map 3D LiDAR 建图
    delayed_rtabmap = TimerAction(
        period=8.0,
        actions=[
            Node(
                package='rtabmap_slam',
                executable='rtabmap',
                name='rtabmap',
                output='screen',
                parameters=[{
                    'use_sim_time': False,
                    'database_path': os.path.expanduser('~/.ros/ranger_3d_lidar.db'),
                    # TF frames
                    'frame_id': 'base_link',
                    'odom_frame_id': 'odom',
                    'map_frame_id': 'map',

                    # 只使用 3D LiDAR 点云 + odom
                    'subscribe_scan_cloud': True,
                    'subscribe_scan': False,
                    'subscribe_rgb': False,
                    'subscribe_depth': False,
                    'subscribe_rgbd': False,

                    # TF 等待
                    'tf_delay': 0.2,
                    'tf_tolerance': 0.5,
                    'wait_for_transform': 1.0,

                    # 建图频率
                    'Rtabmap/DetectionRate': '5',
                    'Mem/IncrementalMemory': 'true',

                    # ICP 配准
                    'Reg/Strategy': '1',
                    'Icp/MaxCorrespondenceDistance': '0.3',
                    'Icp/VoxelSize': '0.08',

                    # 3D 栅格地图
                    'Grid/3D': 'true',
                    'Grid/CellSize': '0.08',
                    'Grid/RangeMax': '20.0',

                    # 更新阈值
                    'RGBD/LinearUpdate': '0.08',
                    'RGBD/AngularUpdate': '0.05',
                    'RGBD/CreateOccupancyGrid': 'true',
                }],
                remappings=[
                    ('scan_cloud', '/rslidar_points'),
                    ('odom', '/odom'),
                ],
            ),

            Node(
                package='rtabmap_viz',
                executable='rtabmap_viz',
                name='rtabmap_viz',
                output='screen',
                parameters=[{
                    'use_sim_time': False,
                    'frame_id': 'base_link',

                    'subscribe_scan_cloud': True,
                    'subscribe_scan': False,
                    'subscribe_rgb': False,
                    'subscribe_depth': False,
                    'subscribe_rgbd': False,

                    'approx_sync': True,
                }],
                remappings=[
                    ('scan_cloud', '/rslidar_points'),
                    ('odom', '/odom'),
                ],
            ),
        ]
    )

    return LaunchDescription([
        real_bringup,
        delayed_rtabmap,
    ])