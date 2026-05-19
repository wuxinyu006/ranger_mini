#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


class CmdVelAdapter(Node):
    def __init__(self):
        super().__init__('cmd_vel_adapter')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('steering_topic', '/steering_controller/commands')
        self.declare_parameter('wheels_topic', '/wheels_controller/commands')

        self.declare_parameter('wheelbase', 0.50)
        self.declare_parameter('wheel_radius', 0.10)
        self.declare_parameter('max_steer', 0.30)
        self.declare_parameter('min_drive_speed', 0.03)

        self.declare_parameter('invert_wheel_sign', False)
        self.declare_parameter('invert_steer_sign', True)

        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.steering_topic = self.get_parameter('steering_topic').value
        self.wheels_topic = self.get_parameter('wheels_topic').value

        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.max_steer = float(self.get_parameter('max_steer').value)
        self.min_drive_speed = float(self.get_parameter('min_drive_speed').value)

        self.invert_wheel_sign = bool(self.get_parameter('invert_wheel_sign').value)
        self.invert_steer_sign = bool(self.get_parameter('invert_steer_sign').value)

        self.steering_pub = self.create_publisher(
            Float64MultiArray,
            self.steering_topic,
            10
        )

        self.wheels_pub = self.create_publisher(
            Float64MultiArray,
            self.wheels_topic,
            10
        )

        self.cmd_sub = self.create_subscription(
            Twist,
            self.cmd_vel_topic,
            self.cmd_callback,
            10
        )

        self.get_logger().info('cmd_vel_adapter started')
        self.get_logger().info(f'Subscribing cmd_vel: {self.cmd_vel_topic}')
        self.get_logger().info(f'Publishing steering: {self.steering_topic}')
        self.get_logger().info(f'Publishing wheels: {self.wheels_topic}')
        self.get_logger().info(f'invert_steer_sign: {self.invert_steer_sign}')
        self.get_logger().info(f'invert_wheel_sign: {self.invert_wheel_sign}')

    def clamp(self, value, low, high):
        return max(low, min(high, value))

    def cmd_callback(self, msg: Twist):
        v = float(msg.linear.x)
        wz = float(msg.angular.z)

        if abs(v) < 1.0e-5 and abs(wz) < 1.0e-5:
            self.publish_stop()
            return

        if abs(v) < self.min_drive_speed:
            v = self.min_drive_speed if v >= 0.0 else -self.min_drive_speed

        steer = math.atan2(self.wheelbase * wz, v)

        # 你的转向关节 axis 是 0 0 -1，所以这里默认取反。
        if self.invert_steer_sign:
            steer = -steer

        steer = self.clamp(steer, -self.max_steer, self.max_steer)

        wheel_speed = v / self.wheel_radius

        if self.invert_wheel_sign:
            wheel_speed = -wheel_speed

        steering_msg = Float64MultiArray()

        # 假设 steering_controller joint 顺序：
        # fl_steering_joint, fr_steering_joint, rl_steering_joint, rr_steering_joint
        #
        # 前轮转向，后轮归零，避免四轮同向导致蟹行。
        steering_msg.data = [
            steer,
            steer,
            0.0,
            0.0,
        ]

        wheels_msg = Float64MultiArray()

        # 假设 wheels_controller joint 顺序：
        # fl_wheel, fr_wheel, rl_wheel, rr_wheel
        #
        # 左轮轴向 0 1 0，右轮轴向 0 -1 0，所以右轮速度取反。
        wheels_msg.data = [
            wheel_speed,
            -wheel_speed,
            wheel_speed,
            -wheel_speed,
        ]

        self.steering_pub.publish(steering_msg)
        self.wheels_pub.publish(wheels_msg)

        self.get_logger().info(
            f'v={v:.3f}, wz={wz:.3f}, steer={steer:.3f}, '
            f'wheels=[{wheel_speed:.3f}, {-wheel_speed:.3f}, {wheel_speed:.3f}, {-wheel_speed:.3f}]'
        )

    def publish_stop(self):
        steering_msg = Float64MultiArray()
        steering_msg.data = [0.0, 0.0, 0.0, 0.0]

        wheels_msg = Float64MultiArray()
        wheels_msg.data = [0.0, 0.0, 0.0, 0.0]

        self.steering_pub.publish(steering_msg)
        self.wheels_pub.publish(wheels_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelAdapter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.publish_stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()