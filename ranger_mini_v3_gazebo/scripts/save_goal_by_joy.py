#!/usr/bin/env python3

import os
import math
import yaml

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
import tf2_ros


def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class SaveGoalByJoy(Node):
    def __init__(self):
        super().__init__('save_goal_by_joy')

        self.save_button = 0   # ✅ X键就是0
        self.map_frame = 'map'
        self.base_frame = 'base_link'
        self.goal_file = '/home/atl/ros2_ws/src/ranger_mini_v3_gazebo/config/saved_goal.yaml'

        self.last_buttons = []

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(Joy, '/joy', self.joy_callback, 10)

        self.get_logger().info('✅ 按 X 保存当前位置')

    def joy_callback(self, msg):
        if self.button_pressed_once(msg.buttons, self.save_button):
            self.save_pose()

        self.last_buttons = list(msg.buttons)

    def button_pressed_once(self, buttons, index):
        if not self.last_buttons:
            return buttons[index] == 1
        return buttons[index] == 1 and self.last_buttons[index] == 0

    def save_pose(self):
        try:
            trans = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time()
            )
        except Exception as e:
            self.get_logger().error(f'TF失败: {e}')
            return

        x = trans.transform.translation.x
        y = trans.transform.translation.y
        q = trans.transform.rotation
        yaw = quaternion_to_yaw(q)

        data = {
            'frame_id': 'map',
            'x': float(x),
            'y': float(y),
            'yaw': float(yaw),
            'qx': float(q.x),
            'qy': float(q.y),
            'qz': float(q.z),
            'qw': float(q.w),
        }

        os.makedirs(os.path.dirname(self.goal_file), exist_ok=True)

        with open(self.goal_file, 'w') as f:
            yaml.dump(data, f)

        self.get_logger().info(
            f'✅ 已保存: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = SaveGoalByJoy()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()