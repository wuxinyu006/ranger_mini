#!/usr/bin/env python3

import math

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2

import tf2_ros


def quat_to_rot(qx, qy, qz, qw):
    xx = qx * qx
    yy = qy * qy
    zz = qz * qz
    xy = qx * qy
    xz = qx * qz
    yz = qy * qz
    wx = qw * qx
    wy = qw * qy
    wz = qw * qz

    return [
        [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy)],
        [2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
        [2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy)]
    ]


def mat_vec_mul(R, p):
    return [
        R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2],
        R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2],
        R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2],
    ]


class LidarProjectionNoCV(Node):
    def __init__(self):
        super().__init__('lidar_projection_no_cv')

        self.camera_frame = self.declare_parameter(
            'camera_frame',
            'calib_camera_optical_frame'
        ).value

        self.image_topic = self.declare_parameter(
            'image_topic',
            '/camera/image_raw'
        ).value

        self.camera_info_topic = self.declare_parameter(
            'camera_info_topic',
            '/camera/camera_info'
        ).value

        self.cloud_topic = self.declare_parameter(
            'cloud_topic',
            '/rslidar_points'
        ).value

        self.point_step = int(self.declare_parameter(
            'point_step',
            3
        ).value)

        self.max_depth = float(self.declare_parameter(
            'max_depth',
            20.0
        ).value)

        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None

        self.latest_cloud = None

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            10
        )

        self.create_subscription(
            PointCloud2,
            self.cloud_topic,
            self.cloud_callback,
            10
        )

        self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            10
        )

        self.pub = self.create_publisher(
            Image,
            '/lidar_projection/image',
            10
        )

        self.get_logger().info('Started lidar projection without cv2/numpy.')
        self.get_logger().info(f'Camera frame: {self.camera_frame}')
        self.get_logger().info(f'Image topic: {self.image_topic}')
        self.get_logger().info(f'CameraInfo topic: {self.camera_info_topic}')
        self.get_logger().info(f'Cloud topic: {self.cloud_topic}')

    def camera_info_callback(self, msg):
        self.fx = msg.k[0]
        self.fy = msg.k[4]
        self.cx = msg.k[2]
        self.cy = msg.k[5]

    def cloud_callback(self, msg):
        self.latest_cloud = msg

    def draw_point(self, data, width, height, step, encoding, u, v, color):
        radius = 2

        for dv in range(-radius, radius + 1):
            for du in range(-radius, radius + 1):
                uu = u + du
                vv = v + dv

                if uu < 0 or uu >= width or vv < 0 or vv >= height:
                    continue

                idx = vv * step + uu * 3

                if encoding == 'rgb8':
                    data[idx + 0] = color[0]
                    data[idx + 1] = color[1]
                    data[idx + 2] = color[2]
                elif encoding == 'bgr8':
                    data[idx + 0] = color[2]
                    data[idx + 1] = color[1]
                    data[idx + 2] = color[0]

    def image_callback(self, img_msg):
        if self.latest_cloud is None:
            return

        if self.fx is None:
            self.get_logger().warn('No camera_info received yet.')
            return

        if img_msg.encoding not in ['rgb8', 'bgr8']:
            self.get_logger().warn(
                f'Unsupported image encoding: {img_msg.encoding}. '
                'Please use rgb8 or bgr8.'
            )
            return

        cloud_msg = self.latest_cloud
        source_frame = cloud_msg.header.frame_id

        if source_frame == '':
            self.get_logger().warn('PointCloud2 frame_id is empty.')
            return

        try:
            tf = self.tf_buffer.lookup_transform(
                self.camera_frame,
                source_frame,
                rclpy.time.Time()
            )
        except Exception as e:
            self.get_logger().warn(
                f'Cannot lookup TF {source_frame} -> {self.camera_frame}: {e}'
            )
            return

        t = tf.transform.translation
        q = tf.transform.rotation

        R = quat_to_rot(q.x, q.y, q.z, q.w)
        trans = [t.x, t.y, t.z]

        width = img_msg.width
        height = img_msg.height
        step = img_msg.step
        encoding = img_msg.encoding

        out_data = bytearray(img_msg.data)

        points = point_cloud2.read_points(
            cloud_msg,
            field_names=('x', 'y', 'z'),
            skip_nans=True
        )

        count = 0
        projected = 0

        for p in points:
            count += 1
            if count % self.point_step != 0:
                continue

            x_l = float(p[0])
            y_l = float(p[1])
            z_l = float(p[2])

            pc = mat_vec_mul(R, [x_l, y_l, z_l])

            X = pc[0] + trans[0]
            Y = pc[1] + trans[1]
            Z = pc[2] + trans[2]

            # camera optical frame:
            # X right, Y down, Z forward
            if Z <= 0.05:
                continue

            if Z > self.max_depth:
                continue

            u = int(self.fx * X / Z + self.cx)
            v = int(self.fy * Y / Z + self.cy)

            if 0 <= u < width and 0 <= v < height:
                ratio = min(Z / self.max_depth, 1.0)

                # near = red, mid = green, far = blue
                r = int(255 * (1.0 - ratio))
                g = int(255 * (1.0 - abs(ratio - 0.5) * 2.0))
                b = int(255 * ratio)

                self.draw_point(
                    out_data,
                    width,
                    height,
                    step,
                    encoding,
                    u,
                    v,
                    (r, g, b)
                )
                projected += 1

        out_msg = Image()
        out_msg.header = img_msg.header
        out_msg.header.frame_id = self.camera_frame
        out_msg.height = height
        out_msg.width = width
        out_msg.encoding = encoding
        out_msg.is_bigendian = img_msg.is_bigendian
        out_msg.step = step
        out_msg.data = bytes(out_data)

        self.pub.publish(out_msg)

        if projected == 0:
            self.get_logger().warn(
                'No lidar points projected into image. '
                'Check TF direction, camera_frame, or extrinsic.'
            )


def main(args=None):
    rclpy.init(args=args)
    node = LidarProjectionNoCV()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
