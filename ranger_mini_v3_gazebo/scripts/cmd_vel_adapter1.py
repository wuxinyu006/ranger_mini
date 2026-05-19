#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


class CmdVelAdapter(Node):
    def __init__(self):
        super().__init__('cmd_vel_adapter')

        self.declare_parameter('wheelbase', 0.50)                    #轴距
        self.declare_parameter('track_width', 0.38)                  #轮距
        self.declare_parameter('wheel_radius', 0.10)                 #轮半径
        self.declare_parameter('max_steer', 0.60)                    #最大转向角 34.4

        self.wheelbase = float(self.get_parameter('wheelbase').value)
        self.track_width = float(self.get_parameter('track_width').value)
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

        lx = self.wheelbase / 2.0
        ly = self.track_width / 2.0

        self.wheel_positions = {
            'fl': (+lx, +ly),
            'fr': (+lx, -ly),
            'rl': (-lx, +ly),
            'rr': (-lx, -ly),
        }

        self.get_logger().info(
            f'cmd_vel_adapter started '
            f'(wheelbase={self.wheelbase}, track_width={self.track_width}, '
            f'wheel_radius={self.wheel_radius}, max_steer={self.max_steer})'
        )

    @staticmethod
    def clamp(value: float, low: float, high: float) -> float:
        return max(min(value, high), low)

    def cmd_callback(self, msg: Twist):
        vx_cmd = msg.linear.x
        wz_cmd = msg.angular.z

        steer_angles = []
        wheel_speeds = []

        for name in ['fl', 'fr', 'rl', 'rr']:
            x, y = self.wheel_positions[name]

            vx_i = vx_cmd - wz_cmd * y

            angle = 0.0
            if abs(vx_i) > 1e-6 or abs(wz_cmd) > 1e-6:
                angle = math.atan2(wz_cmd * x, max(abs(vx_i), 1e-6))
                if vx_i < 0.0:
                    angle = -angle

            angle = self.clamp(angle, -self.max_steer, self.max_steer)

            wheel_speed = vx_i / self.wheel_radius

            steer_angles.append(angle)
            wheel_speeds.append(wheel_speed)

        steer_msg = Float64MultiArray()
        steer_msg.data = steer_angles

        wheel_msg = Float64MultiArray()
        wheel_msg.data = wheel_speeds

        self.steer_pub.publish(steer_msg)
        self.wheel_pub.publish(wheel_msg)

        self.get_logger().info(
            f'cmd_vel vx={vx_cmd:.3f}, wz={wz_cmd:.3f} | '
            f'steer={[round(a, 3) for a in steer_angles]} | '
            f'wheel={[round(w, 3) for w in wheel_speeds]}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()