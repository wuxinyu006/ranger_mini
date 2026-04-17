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

    # 注意：这里取 share 的上一级
    gz_resource_root = os.path.dirname(pkg_path)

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
        cmd=['ign', 'gazebo', '-r', 'empty.sdf'],
        output='screen',
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    pose_bridge_raw = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/world/empty/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'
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
            {'pose_topic': '/world/empty/dynamic_pose/info'},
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

    return LaunchDescription([
        set_gz_resource_path,   # 这一行一定要加
        robot_state_publisher_node,
        gz_sim,
        clock_bridge,
        pose_bridge_raw,
        gazebo_pose_to_odom_node,
        cmd_vel_adapter_node,
        delayed_spawn,
        delayed_controller_start,
    ])