#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray


class CmdVelAdapter(Node):
    def __init__(self):
        super().__init__('cmd_vel_adapter')

        self.declare_parameter('wheelbase', 0.50)     # 前后轴距
        self.declare_parameter('track_width', 0.38)   # 左右轮距
        self.declare_parameter('wheel_radius', 0.10)
        self.declare_parameter('max_steer', 1.2)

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

        # 四个轮子相对 base_link 的位置
        lx = self.wheelbase / 2.0
        ly = self.track_width / 2.0

        self.wheel_positions = {
            'fl': (+lx, +ly),
            'fr': (+lx, -ly),
            'rl': (-lx, +ly),
            'rr': (-lx, -ly),
        }

        self.get_logger().info('cmd_vel_adapter started')

    def normalize_steer_and_speed(self, angle: float, speed: float):
        """
        把转角限制到 [-pi/2, pi/2] 左右。
        如果超过这个范围，就把轮速取反，相当于轮子反着滚。
        """
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi

        if angle > math.pi / 2.0:
            angle -= math.pi
            speed = -speed
        elif angle < -math.pi / 2.0:
            angle += math.pi
            speed = -speed

        angle = max(min(angle, self.max_steer), -self.max_steer)
        return angle, speed

    def cmd_callback(self, msg: Twist):
        vx_cmd = msg.linear.x
        wz_cmd = msg.angular.z

        steer_angles = []
        wheel_speeds = []

        for name in ['fl', 'fr', 'rl', 'rr']:
            x, y = self.wheel_positions[name]

            # 轮子接触点在车体坐标系下的期望速度
            # v_point = v_body + omega x r
            # 2D 情况：
            # vx_i = vx - wz * y
            # vy_i =      wz * x
            vx_i = vx_cmd - wz_cmd * y
            vy_i = wz_cmd * x

            speed_linear = math.hypot(vx_i, vy_i)
            angle = 0.0

            if speed_linear > 1e-6:
                angle = math.atan2(vy_i, vx_i)

            wheel_speed = 0.0
            if abs(self.wheel_radius) > 1e-6:
                wheel_speed = speed_linear / self.wheel_radius

            angle, wheel_speed = self.normalize_steer_and_speed(angle, wheel_speed)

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
            f'steer={steer_angles} | wheel={wheel_speeds}'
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
        rclpy.shutdown()


if __name__ == '__main__':
    main()