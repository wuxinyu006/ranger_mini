from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    ps4_config = '/home/atl/ros2_ws/src/ranger_mini_v3_gazebo/config/ps4_teleop.yaml'

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[{
            'device_id': 0,
            'deadzone': 0.05,
            'autorepeat_rate': 20.0,
        }]
    )

    teleop_twist_joy_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy',
        output='screen',
        parameters=[ps4_config],
        remappings=[
            ('cmd_vel', '/cmd_vel'),
            ('joy', '/joy'),
        ]
    )

    save_goal_node = Node(
        package='ranger_mini_v3_gazebo',
        executable='save_goal_by_joy.py',
        name='save_goal_by_joy',
        output='screen'
    )

    return LaunchDescription([
        joy_node,
        teleop_twist_joy_node,
        save_goal_node,
    ])