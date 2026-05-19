#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo


class CameraInfoFix(Node):
    def __init__(self):
        super().__init__('camera_info_fix')

        self.sub = self.create_subscription(
            CameraInfo,
            '/camera/camera_info',
            self.callback,
            10
        )

        self.pub = self.create_publisher(
            CameraInfo,
            '/camera/camera_info_fixed',
            10
        )

        self.get_logger().info(
            'Republishing /camera/camera_info -> /camera/camera_info_fixed, frame_id=calib_camera_optical_frame'
        )

    def callback(self, msg):
        msg.header.frame_id = 'calib_camera_optical_frame'
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = CameraInfoFix()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()