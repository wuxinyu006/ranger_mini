#!/usr/bin/env python3
import math
from typing import List, Tuple, Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class LidarObstacleDetector(Node):
    def __init__(self):
        super().__init__('lidar_obstacle_detector')

        self.declare_parameter('scan_topic', '/lidar')
        self.declare_parameter('front_half_angle_deg', 20.0)
        self.declare_parameter('cluster_gap_m', 0.5)
        self.declare_parameter('min_cluster_points', 3)
        self.declare_parameter('max_report_clusters', 10)

        self.scan_topic = str(self.get_parameter('scan_topic').value)
        self.front_half_angle_deg = float(self.get_parameter('front_half_angle_deg').value)
        self.cluster_gap_m = float(self.get_parameter('cluster_gap_m').value)
        self.min_cluster_points = int(self.get_parameter('min_cluster_points').value)
        self.max_report_clusters = int(self.get_parameter('max_report_clusters').value)

        # 日志去重相关变量
        self.last_log_content = None      # 上一次打印的内容
        self.last_log_time = self.get_clock().now()
        self.min_log_interval = 0.5       # 最小打印间隔（秒），避免变化过于频繁时刷屏

        self.sub = self.create_subscription(
            LaserScan,
            self.scan_topic,
            self.scan_callback,
            10
        )

        self.get_logger().info(
            f'已订阅话题 {self.scan_topic}，前方检测范围 ±{self.front_half_angle_deg:.1f} 度'
        )

    def scan_callback(self, msg: LaserScan) -> None:
        points = self.scan_to_points(msg)

        if not points:
            self.smart_log('未检测到有效激光点。')
            return

        front_obstacle = self.find_front_nearest(points)
        clusters = self.cluster_points(points)

        # 构建当前日志内容
        lines = []

        if front_obstacle is None:
            lines.append('前方最近障碍物：无')
        else:
            dist, angle_deg, x, y = front_obstacle
            lines.append(
                f'前方最近障碍物：距离 {dist:.2f} 米，'
                f'方位 {angle_deg:.1f} 度，'
                f'坐标 ({x:.2f}, {y:.2f})'
            )

        if not clusters:
            lines.append('检测到障碍物簇：0 个')
        else:
            lines.append(f'检测到障碍物簇：{len(clusters)} 个')
            for i, cluster in enumerate(clusters[:self.max_report_clusters], start=1):
                cx, cy, dist, angle_deg, npts = cluster
                lines.append(
                    f'  [{i}] 中心 ({cx:.2f}, {cy:.2f})，'
                    f'距离 {dist:.2f} 米，方位 {angle_deg:.1f} 度，点数 {npts}'
                )

        current_content = '\n'.join(lines)
        self.smart_log(current_content)

    def smart_log(self, content: str) -> None:
        """仅当内容变化且满足最小时间间隔时才打印日志"""
        now = self.get_clock().now()
        dt = (now - self.last_log_time).nanoseconds / 1e9

        # 内容相同则不打印
        if content == self.last_log_content:
            return

        # 内容变化但时间间隔过短，等待下一次（但更新内容记录，避免遗漏最新状态）
        if dt < self.min_log_interval:
            self.last_log_content = content
            return

        # 打印并更新记录
        self.get_logger().info(content)
        self.last_log_content = content
        self.last_log_time = now

    def scan_to_points(self, msg: LaserScan) -> List[Tuple[float, float, float]]:
        points = []
        angle = msg.angle_min

        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                points.append((x, y, angle))
            angle += msg.angle_increment

        return points

    def find_front_nearest(
        self,
        points: List[Tuple[float, float, float]]
    ) -> Optional[Tuple[float, float, float, float]]:
        limit = math.radians(self.front_half_angle_deg)
        front = []

        for x, y, angle in points:
            if abs(angle) <= limit:
                dist = math.hypot(x, y)
                front.append((dist, math.degrees(angle), x, y))

        if not front:
            return None

        return min(front, key=lambda p: p[0])

    def cluster_points(
        self,
        points: List[Tuple[float, float, float]]
    ) -> List[Tuple[float, float, float, float, int]]:
        if not points:
            return []

        clusters = []
        current = [points[0]]

        for prev, curr in zip(points[:-1], points[1:]):
            px, py, _ = prev
            cx, cy, _ = curr
            gap = math.hypot(cx - px, cy - py)

            if gap <= self.cluster_gap_m:
                current.append(curr)
            else:
                if len(current) >= self.min_cluster_points:
                    clusters.append(self.cluster_summary(current))
                current = [curr]

        if len(current) >= self.min_cluster_points:
            clusters.append(self.cluster_summary(current))

        clusters.sort(key=lambda c: c[2])
        return clusters

    def cluster_summary(
        self,
        cluster: List[Tuple[float, float, float]]
    ) -> Tuple[float, float, float, float, int]:
        xs = [p[0] for p in cluster]
        ys = [p[1] for p in cluster]

        cx = sum(xs) / len(xs)
        cy = sum(ys) / len(ys)
        dist = math.hypot(cx, cy)
        angle_deg = math.degrees(math.atan2(cy, cx))

        return (cx, cy, dist, angle_deg, len(cluster))


def main(args=None):
    rclpy.init(args=args)
    node = LidarObstacleDetector()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()