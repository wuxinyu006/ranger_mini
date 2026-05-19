#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory('ranger_mini_v3_gazebo')

    sim_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_path, 'launch', 'sim_bringup.launch.py')
        )
    )

    delayed_slam = TimerAction(
        period=10.0,
        actions=[
            Node(
                package='rtabmap_slam',
                executable='rtabmap',
                name='rtabmap',
                output='screen',
                parameters=[{
                    # 基本
                    'use_sim_time': True,
                    'frame_id': 'base_link',
                    'odom_frame_id': 'odom',
                    'map_frame_id': 'map',

                    # 订阅
                    'subscribe_depth': False,
                    'subscribe_rgb': False,
                    'subscribe_scan': False,
                    'subscribe_scan_cloud': True,

                    # TF 容错
                    'tf_delay': 0.1,
                    'tf_tolerance': 0.2,
                    'wait_for_transform': 0.5,

                    # 提高建图频率
                    'Rtabmap/DetectionRate': '5',

                    # 地图
                    'Grid/FromDepth': 'false',
                    'Grid/3D': 'true',
                    'Grid/Sensor': '0',
                    'Grid/RangeMax': '12.0',
                    'Grid/CellSize': '0.05',

                    # 点云
                    'Cloud/DownsamplingStep': '2',
                    'Cloud/VoxelSize': '0.05',

                    # ICP / 配准
                    'Reg/Strategy': '1',
                    'Icp/MaxCorrespondenceDistance': '0.2',
                    'Icp/PointToPlaneRadius': '0',
                    'Mem/IncrementalMemory': 'true',

                    # 更新阈值
                    'RGBD/ProximityBySpace': 'true',
                    'RGBD/ProximityPathMaxNeighbors': '1',
                    'RGBD/AngularUpdate': '0.03',
                    'RGBD/LinearUpdate': '0.03',

                    # 占据栅格
                    'RGBD/CreateOccupancyGrid': 'true',
                }],
                remappings=[
                    ('scan_cloud', '/points'),
                    ('odom', '/odom'),
                ],
            ),

            Node(
                package='rtabmap_viz',
                executable='rtabmap_viz',
                name='rtabmap_viz',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'frame_id': 'base_link',
                    'subscribe_scan_cloud': True,
                    'approx_sync': True,
                }],
                remappings=[
                    ('scan_cloud', '/points'),
                    ('odom', '/odom'),
                ],
            ),
            Node(
                 package='pointcloud_colorizer',
                 executable='colorizer',
                 name='pointcloud_colorizer',
                 output='screen',
                 parameters=[{
                     'use_sim_time': True
                }],
            ) 
        ]
    )

    return LaunchDescription([
        sim_bringup,
        delayed_slam,
    ])