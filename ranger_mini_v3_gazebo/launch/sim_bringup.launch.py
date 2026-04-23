#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, SetEnvironmentVariable
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_path = get_package_share_directory('ranger_mini_v3_gazebo')

    xacro_file = os.path.join(pkg_path, 'xacro', 'ranger_mini_gazebo.ros2.xacro')
    world_file = os.path.join(pkg_path, 'world', 'nav_test.world')

    gz_resource_root = os.path.dirname(pkg_path)

    set_software_gl = SetEnvironmentVariable(
        name='LIBGL_ALWAYS_SOFTWARE',
        value='1'
    )

    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=gz_resource_root + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    )

    robot_description = ParameterValue(
        Command(['xacro', ' ', xacro_file]),
        value_type=str,
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': True},
        ],
    )

    gz_sim = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', world_file],
        output='screen',
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'
        ],
        output='screen',
    )

    pose_bridge_raw = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'
        ],
        output='screen',
    )

    gazebo_pose_to_odom_node = Node(
        package='ranger_mini_v3_gazebo',
        executable='gazebo_pose_to_odom.py',
        name='gazebo_pose_to_odom',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'pose_topic': '/world/default/dynamic_pose/info'},
            {'odom_topic': '/odom'},
            {'odom_frame': 'odom'},
            {'base_frame': 'base_link'},
            {'model_name': 'ranger_mini_v3'},
            {'publish_tf': True},
            {'print_distance': True},
        ],
    )

    cmd_vel_adapter_node = Node(
        package='ranger_mini_v3_gazebo',
        executable='cmd_vel_adapter1.py',
        name='cmd_vel_adapter',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'wheelbase': 0.50},
            {'track_width': 0.38},
            {'wheel_radius': 0.10},
            {'max_steer': 1.2},
        ],
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'ranger_mini_v3',
            '-topic', 'robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.5',
        ],
        output='screen',
    )

    delayed_spawn = TimerAction(
        period=5.0,
        actions=[spawn_entity],
    )

    delayed_controller_start = TimerAction(
        period=10.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_state_broadcaster', '-c', '/controller_manager'],
                output='screen',
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['steering_controller', '-c', '/controller_manager'],
                output='screen',
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['wheels_controller', '-c', '/controller_manager'],
                output='screen',
            ),
        ],
    )

    lidar_scan_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/lidar/points@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        ],
        remappings=[
            ('/lidar/points', '/scan_raw')
        ],
        output='screen',
    )

    lidar_pointcloud_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/lidar/points/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'
        ],
        remappings=[
            ('/lidar/points/points', '/points_raw')
        ],
        output='screen',
    )

    laserscan_frame_fixer_node = Node(
        package='ranger_mini_v3_gazebo',
        executable='laserscan_frame_fixer.py',
        name='laserscan_frame_fixer',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'input_topic': '/scan_raw'},
            {'output_topic': '/scan'},
            {'target_frame': 'lidar_link'},
        ],
    )

    pointcloud_frame_fixer_node = Node(
        package='ranger_mini_v3_gazebo',
        executable='pointcloud_frame_fixer.py',
        name='pointcloud_frame_fixer',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'input_topic': '/points_raw'},
            {'output_topic': '/points'},
            {'target_frame': 'lidar_link'},
        ],
    )

    return LaunchDescription([
        set_software_gl,
        set_gz_resource_path,
        gz_sim,
        clock_bridge,
        robot_state_publisher_node,
        pose_bridge_raw,
        gazebo_pose_to_odom_node,
        cmd_vel_adapter_node,
        lidar_scan_bridge,
        lidar_pointcloud_bridge,
        laserscan_frame_fixer_node,
        pointcloud_frame_fixer_node,
        delayed_spawn,
        delayed_controller_start,
    ])