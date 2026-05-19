#!/usr/bin/env python3
import math
from typing import Optional

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time

from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from cv_bridge import CvBridge

import tf2_ros
from tf2_ros import TransformException

from message_filters import Subscriber, ApproximateTimeSynchronizer


class PointCloudColorizer(Node):
    def __init__(self):
        super().__init__('pointcloud_colorizer')

        self.declare_parameter('cloud_topic', '/rslidar_points')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info_fixed')
        self.declare_parameter('output_topic', '/colored_points')
        self.declare_parameter('camera_frame', 'calib_camera_optical_frame')
        self.declare_parameter('max_range', 30.0)
        self.declare_parameter('sync_slop', 0.05)
        self.declare_parameter('sync_queue_size', 20)

        self.cloud_topic = self.get_parameter('cloud_topic').value
        self.image_topic = self.get_parameter('image_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.camera_frame = self.get_parameter('camera_frame').value
        self.max_range = float(self.get_parameter('max_range').value)
        self.sync_slop = float(self.get_parameter('sync_slop').value)
        self.sync_queue_size = int(self.get_parameter('sync_queue_size').value)

        self.bridge = CvBridge()

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.cloud_sub = Subscriber(self, PointCloud2, self.cloud_topic)
        self.image_sub = Subscriber(self, Image, self.image_topic)
        self.camera_info_sub = Subscriber(self, CameraInfo, self.camera_info_topic)

        self.sync = ApproximateTimeSynchronizer(
            [self.cloud_sub, self.image_sub, self.camera_info_sub],
            queue_size=self.sync_queue_size,
            slop=self.sync_slop
        )
        self.sync.registerCallback(self.synced_callback)

        self.cloud_pub = self.create_publisher(
            PointCloud2,
            self.output_topic,
            10
        )

        self.get_logger().info('PointCloudColorizer started')
        self.get_logger().info(f'cloud_topic: {self.cloud_topic}')
        self.get_logger().info(f'image_topic: {self.image_topic}')
        self.get_logger().info(f'camera_info_topic: {self.camera_info_topic}')
        self.get_logger().info(f'output_topic: {self.output_topic}')
        self.get_logger().info(f'camera_frame: {self.camera_frame}')
        self.get_logger().info(f'sync_slop: {self.sync_slop}')

    def synced_callback(
        self,
        cloud_msg: PointCloud2,
        image_msg: Image,
        camera_info_msg: CameraInfo
    ):
        cloud_frame = cloud_msg.header.frame_id

        try:
            image = self.bridge.imgmsg_to_cv2(
                image_msg,
                desired_encoding='bgr8'
            )
        except Exception as e:
            self.get_logger().warn(f'Failed to convert image: {e}')
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                self.camera_frame,
                cloud_frame,
                Time.from_msg(cloud_msg.header.stamp),
                timeout=Duration(seconds=0.2)
            )
        except TransformException as e:
            self.get_logger().warn(
                f'Cannot lookup TF from {cloud_frame} to {self.camera_frame}: {e}'
            )
            return

        rotation_matrix, translation_vector = self.transform_to_matrix(transform)

        height, width = image.shape[:2]

        k = np.array(camera_info_msg.k, dtype=np.float64).reshape(3, 3)

        fx = k[0, 0]
        fy = k[1, 1]
        cx = k[0, 2]
        cy = k[1, 2]

        if fx == 0.0 or fy == 0.0:
            self.get_logger().warn('Invalid camera intrinsics: fx/fy is zero')
            return

        colored_points = []

        points = point_cloud2.read_points(
            cloud_msg,
            field_names=('x', 'y', 'z'),
            skip_nans=True
        )

        for p in points:
            x = float(p[0])
            y = float(p[1])
            z = float(p[2])

            distance = math.sqrt(x * x + y * y + z * z)
            if distance > self.max_range:
                continue

            point_lidar = np.array([x, y, z], dtype=np.float64)
            point_camera = rotation_matrix @ point_lidar + translation_vector

            xc = point_camera[0]
            yc = point_camera[1]
            zc = point_camera[2]

            if zc <= 0.1:
                continue

            u = fx * xc / zc + cx
            v = fy * yc / zc + cy

            u_int = int(round(u))
            v_int = int(round(v))

            if u_int < 0 or u_int >= width or v_int < 0 or v_int >= height:
                continue

            b, g, r = image[v_int, u_int]

            rgb = self.pack_rgb(int(r), int(g), int(b))
            colored_points.append([x, y, z, rgb])

        if not colored_points:
            self.get_logger().warn('No colored points generated')
            return

        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='rgb', offset=12, datatype=PointField.UINT32, count=1),
        ]

        output_msg = point_cloud2.create_cloud(
            cloud_msg.header,
            fields,
            colored_points
        )

        output_msg.header.frame_id = cloud_frame
        output_msg.header.stamp = cloud_msg.header.stamp

        self.cloud_pub.publish(output_msg)

    @staticmethod
    def pack_rgb(r: int, g: int, b: int) -> int:
        return (r << 16) | (g << 8) | b

    @staticmethod
    def transform_to_matrix(transform_msg):
        t = transform_msg.transform.translation
        q = transform_msg.transform.rotation

        tx = t.x
        ty = t.y
        tz = t.z

        qx = q.x
        qy = q.y
        qz = q.z
        qw = q.w

        rotation_matrix = np.array([
            [
                1.0 - 2.0 * (qy * qy + qz * qz),
                2.0 * (qx * qy - qz * qw),
                2.0 * (qx * qz + qy * qw)
            ],
            [
                2.0 * (qx * qy + qz * qw),
                1.0 - 2.0 * (qx * qx + qz * qz),
                2.0 * (qy * qz - qx * qw)
            ],
            [
                2.0 * (qx * qz - qy * qw),
                2.0 * (qy * qz + qx * qw),
                1.0 - 2.0 * (qx * qx + qy * qy)
            ],
        ], dtype=np.float64)

        translation_vector = np.array([tx, ty, tz], dtype=np.float64)

        return rotation_matrix, translation_vector


def main(args=None):
    rclpy.init(args=args)

    node = PointCloudColorizer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()