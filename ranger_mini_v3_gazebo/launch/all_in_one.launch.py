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

    xacro_file = os.path.join(
        pkg_path,
        'xacro',
        'ranger_mini_gazebo.ros2.xacro'
    )

    world_file = os.path.join(
        pkg_path,
        'world',
        'nav_test.world'
    )

    map_file = '/home/atl/ros2_ws/src/ranger_mini_v3_gazebo/maps/5_9.yaml'

    nav2_params_file = os.path.join(
        pkg_path,
        'config',
        'nav2_params.yaml'
    )

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file]),
        value_type=str
    )

    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=
            os.path.dirname(pkg_path) + ':' +
            pkg_path + ':' +
            os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    )

    gz_sim = ExecuteProcess(
        cmd=['ign', 'gazebo', '-r', world_file],
        output='screen'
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

    spawn_entity = TimerAction(
        period=5.0,
        actions=[
            Node(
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
        ],
    )

    controller_spawners = TimerAction(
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
        executable='cmd_vel_adapter.py',
        name='cmd_vel_adapter',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'wheelbase': 0.50},
            {'wheel_radius': 0.10},
            {'max_steer': 0.30},
            {'min_drive_speed': 0.05},
        ],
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

    map_server_node = TimerAction(
        period=12.0,
        actions=[
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {
                        'use_sim_time': True,
                        'yaml_filename': map_file,
                    },
                ],
            )
        ],
    )

    amcl_node = TimerAction(
        period=13.0,
        actions=[
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {'use_sim_time': True},
                ],
            )
        ],
    )

    localization_lifecycle = TimerAction(
        period=14.0,
        actions=[
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': True,
                        'autostart': True,
                        'node_names': ['map_server', 'amcl'],
                    }
                ],
            )
        ],
    )

    planner_server_node = TimerAction(
        period=17.0,
        actions=[
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {'use_sim_time': True},
                ],
            )
        ],
    )

    controller_server_node = TimerAction(
        period=17.0,
        actions=[
            Node(
                package='nav2_controller',
                executable='controller_server',
                name='controller_server',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {'use_sim_time': True},
                ],
            )
        ],
    )

    smoother_server_node = TimerAction(
        period=17.0,
        actions=[
            Node(
                package='nav2_smoother',
                executable='smoother_server',
                name='smoother_server',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {'use_sim_time': True},
                ],
            )
        ],
    )

    behavior_server_node = TimerAction(
        period=17.0,
        actions=[
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {'use_sim_time': True},
                ],
            )
        ],
    )

    bt_navigator_node = TimerAction(
        period=17.0,
        actions=[
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {'use_sim_time': True},
                ],
            )
        ],
    )

    waypoint_follower_node = TimerAction(
        period=17.0,
        actions=[
            Node(
                package='nav2_waypoint_follower',
                executable='waypoint_follower',
                name='waypoint_follower',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {'use_sim_time': True},
                ],
            )
        ],
    )

    velocity_smoother_node = TimerAction(
        period=17.0,
        actions=[
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                parameters=[
                    nav2_params_file,
                    {'use_sim_time': True},
                ],
            )
        ],
    )

    navigation_lifecycle = TimerAction(
        period=18.0,
        actions=[
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                output='screen',
                parameters=[
                    {
                        'use_sim_time': True,
                        'autostart': True,
                        'node_names': [
                            'controller_server',
                            'smoother_server',
                            'planner_server',
                            'behavior_server',
                            'bt_navigator',
                            'waypoint_follower',
                            'velocity_smoother',
                        ],
                    }
                ],
            )
        ],
    )

    return LaunchDescription([
        set_gz_resource_path,

        gz_sim,
        robot_state_publisher_node,

        clock_bridge,
        pose_bridge_raw,
        lidar_scan_bridge,
        lidar_pointcloud_bridge,

        spawn_entity,
        controller_spawners,

        gazebo_pose_to_odom_node,
        cmd_vel_adapter_node,
        laserscan_frame_fixer_node,
        pointcloud_frame_fixer_node,

        map_server_node,
        amcl_node,
        localization_lifecycle,

        planner_server_node,
        controller_server_node,
        smoother_server_node,
        behavior_server_node,
        bt_navigator_node,
        waypoint_follower_node,
        velocity_smoother_node,
        navigation_lifecycle,
    ])