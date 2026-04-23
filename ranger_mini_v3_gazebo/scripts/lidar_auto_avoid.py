#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class LidarAutoAvoid(Node):
    def __init__(self):
        super().__init__('lidar_auto_avoid')

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/lidar',
            self.scan_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.timer = self.create_timer(0.1, self.control_loop)

        self.latest_scan = None

        self.safe_front = 1.2
        self.safe_side = 0.8
        self.forward_speed = 0.5
        self.turn_speed = 0.8

        self.get_logger().info('Lidar auto avoid node started.')

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg

    def get_sector_min_distance(self, scan: LaserScan, start_deg: float, end_deg: float) -> float:
        angle_min = scan.angle_min
        angle_increment = scan.angle_increment
        ranges = scan.ranges

        start_rad = math.radians(start_deg)
        end_rad = math.radians(end_deg)

        if start_rad > end_rad:
            start_rad, end_rad = end_rad, start_rad

        min_dist = float('inf')

        for i, r in enumerate(ranges):
            angle = angle_min + i * angle_increment
            if start_rad <= angle <= end_rad:
                if math.isfinite(r) and scan.range_min < r < scan.range_max:
                    if r < min_dist:
                        min_dist = r

        return min_dist

    def control_loop(self):
        if self.latest_scan is None:
            return

        scan = self.latest_scan

        front = min(
            self.get_sector_min_distance(scan, -20, 20),
            self.get_sector_min_distance(scan, 160, 180),
            self.get_sector_min_distance(scan, -180, -160)
        )
        left_front = self.get_sector_min_distance(scan, 20, 80)
        right_front = self.get_sector_min_distance(scan, -80, -20)

        cmd = Twist()

        if front > self.safe_front:
            cmd.linear.x = self.forward_speed
            cmd.angular.z = 0.0
            state = f'FORWARD | front={front:.2f} left={left_front:.2f} right={right_front:.2f}'
        else:
            cmd.linear.x = 0.0

            if left_front >= right_front:
                cmd.angular.z = self.turn_speed
                state = f'TURN LEFT | front={front:.2f} left={left_front:.2f} right={right_front:.2f}'
            else:
                cmd.angular.z = -self.turn_speed
                state = f'TURN RIGHT | front={front:.2f} left={left_front:.2f} right={right_front:.2f}'

        self.cmd_pub.publish(cmd)
        self.get_logger().info(state)

    def stop_robot(self):
        cmd = Twist()
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = LidarAutoAvoid()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()