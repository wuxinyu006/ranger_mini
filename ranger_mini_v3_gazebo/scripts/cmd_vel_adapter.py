#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


class CmdVelAdapter(Node):
    def __init__(self):
        super().__init__('cmd_vel_adapter')

        self.declare_parameter('wheelbase', 0.50)
        self.declare_parameter('wheel_radius', 0.10)
        self.declare_parameter('max_steer', 0.6)

        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.max_steer = float(self.get_parameter('max_steer').value)

        self.steer_pub = self.create_publisher(
            Float64MultiArray,
            '/steering_controller/commands',
            10
        )
        self.wheel_pub = self.create_publisher(
            Float64MultiArray,
            '/wheels_controller/commands',
            10
        )

        self.sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
            10
        )

        self.get_logger().info('cmd_vel_adapter started')

    def cmd_callback(self, msg: Twist):
        vx = msg.linear.x
        wz = msg.angular.z

        steer = 0.0

        # 简化版：前进/转弯可用；原地自转先不支持
        if abs(vx) > 1e-4 and abs(wz) > 1e-4:
            steer = math.atan(self.wheelbase * wz / vx)
            steer = max(min(steer, self.max_steer), -self.max_steer)
        elif abs(vx) <= 1e-4:
            steer = 0.0

        wheel_speed = 0.0
        if abs(self.wheel_radius) > 1e-6:
            wheel_speed = vx / self.wheel_radius

        steer_msg = Float64MultiArray()
        # fl_steering_joint, fr_steering_joint, rl_steering_joint, rr_steering_joint
        steer_msg.data = [steer, steer, steer, steer]

        wheel_msg = Float64MultiArray()
        # fl_wheel, fr_wheel, rl_wheel, rr_wheel
        wheel_msg.data = [wheel_speed, wheel_speed, wheel_speed, wheel_speed]

        self.steer_pub.publish(steer_msg)
        self.wheel_pub.publish(wheel_msg)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelAdapter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()