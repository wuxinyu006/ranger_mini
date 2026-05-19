#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import Command
from launch.launch_description_sources import PythonLaunchDescriptionSource

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_path = get_package_share_directory('ranger_mini_v3_gazebo')

    xacro_file = os.path.join(
        pkg_path,
        'xacro',
        'ranger_mini_v3_real.urdf.xacro'
    )

    robot_description = ParameterValue(
        Command(['xacro', ' ', xacro_file]),
        value_type=str
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }]
    )

    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': False,
        }]
    )

    ranger_base_node = Node(
        package='ranger_base',
        executable='ranger_base_node',
        name='ranger_base_node',
        output='screen',
        parameters=[{
            'port_name': 'can0',
            'robot_model': 'ranger_mini_v3',
            'odom_frame': 'odom',
            'base_frame': 'base_link',
            'odom_topic_name': 'odom',
            'publish_odom_tf': True,
            'update_rate': 50,
        }]
    )

    battery_fix_node = Node(
        package='ranger_mini_v3_gazebo',
        executable='battery_fix_node.py',
        name='battery_fix_node',
        output='screen',
        parameters=[{
            'input_topic': '/battery_state',
            'output_topic': '/battery_state_fixed',
        }]
    )

    battery_overlay_node = Node(
        package='battery_state_rviz_overlay',
        executable='battery_state_rviz_overlay',
        name='battery_state_rviz_overlay',
        output='screen'
    )

    # 使用 rslidar_sdk 自带的 start.py
    # 不再裸启动 rslidar_sdk_node，避免没有加载 SDK 启动逻辑
    rslidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('rslidar_sdk'),
                'launch',
                'start.py'
            )
        )
    )

    # 雷达点云转 /scan
    pointcloud_to_laserscan_node = Node(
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

    camera_node = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='camera',
        output='screen',
        parameters=[{
            'video_device': '/dev/video4',
            'image_size': [1280, 720],

            # 投影用 optical frame
            'camera_frame_id': 'calib_camera_optical_frame',

            'camera_info_url': 'file:///home/atl/.ros/camera_info/usb_camera3.yaml',

            # 你现在相机用的是 YUYV。
            # 如果投影脚本只支持 rgb8 / bgr8，后面需要改脚本或改相机输出格式。
            'pixel_format': 'YUYV',

            'use_sim_time': False,
        }],
        remappings=[
            ('/image_raw', '/camera/image_raw'),
            ('/camera_info', '/camera/camera_info'),
        ]
    )

    # 雷达 -> 相机 optical frame 外参
    # 用于 /rslidar_points 投影到 /camera/image_raw
    lidar_to_camera_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='rslidar_to_camera_static_tf',
        output='screen',
        arguments=[
            '--x', '0.027156',
            '--y', '-0.013972',
            '--z', '-0.029458',
            '--roll', '-1.241065',
            '--pitch', '-0.004374',
            '--yaw', '-1.588800',
            '--frame-id', 'rslidar',
            '--child-frame-id', 'calib_camera_optical_frame',
        ]
    )

    return LaunchDescription([
        robot_state_publisher_node,
        joint_state_publisher_node,
        ranger_base_node,
        battery_fix_node,
        battery_overlay_node,

        # 雷达 SDK 启动
        rslidar_launch,

        # 雷达到相机的外参 TF
        lidar_to_camera_tf_node,

        # 点云转 scan
        pointcloud_to_laserscan_node,

        # 相机
        camera_node,
    ])