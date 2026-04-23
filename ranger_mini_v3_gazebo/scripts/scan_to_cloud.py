#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from std_msgs.msg import Header


class ScanToCloud(Node):
    def __init__(self):
        super().__init__('scan_to_cloud')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cloud_topic', '/points')

        scan_topic = self.get_parameter('scan_topic').value
        cloud_topic = self.get_parameter('cloud_topic').value

        self.sub = self.create_subscription(
            LaserScan,
            scan_topic,
            self.scan_callback,
            10
        )

        self.pub = self.create_publisher(
            PointCloud2,
            cloud_topic,
            10
        )

        self.get_logger().info(
            f'ScanToCloud started. Subscribing: {scan_topic}, publishing: {cloud_topic}'
        )

    def scan_callback(self, scan_msg: LaserScan) -> None:
        points = []
        angle = scan_msg.angle_min

        for r in scan_msg.ranges:
            if math.isfinite(r) and scan_msg.range_min <= r <= scan_msg.range_max:
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                z = 0.0
                points.append((x, y, z))
            angle += scan_msg.angle_increment

        cloud_msg = self.create_pointcloud2(scan_msg.header, points)
        self.pub.publish(cloud_msg)

    def create_pointcloud2(self, header: Header, points):
        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = len(points)
        msg.is_bigendian = False
        msg.is_dense = True

        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        msg.point_step = 12
        msg.row_step = msg.point_step * len(points)

        import struct
        buffer = bytearray()
        for x, y, z in points:
            buffer.extend(struct.pack('fff', x, y, z))

        msg.data = bytes(buffer)
        return msg


def main(args=None):
    rclpy.init(args=args)
    node = ScanToCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()