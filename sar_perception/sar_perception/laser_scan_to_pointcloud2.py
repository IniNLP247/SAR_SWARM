import math
from typing import List, Tuple

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


class LaserScanToPointCloud2(Node):
    def __init__(self):
        super().__init__("laser_scan_to_pointcloud2")

        self.declare_parameter("scan_topic", "/x500/lidar")
        self.declare_parameter("pointcloud_topic", "/x500/lidar/pointcloud")
        self.declare_parameter("min_range", 0.0)
        self.declare_parameter("max_range", 1.0e9)

        self._scan_topic = self.get_parameter("scan_topic").value
        self._pc_topic = self.get_parameter("pointcloud_topic").value
        self._min_range = float(self.get_parameter("min_range").value)
        self._max_range = float(self.get_parameter("max_range").value)

        self._pub = self.create_publisher(PointCloud2, self._pc_topic, 10)
        self._sub = self.create_subscription(LaserScan, self._scan_topic, self._on_scan, 10)

        self.get_logger().info(f"Converting {self._scan_topic} -> {self._pc_topic}")

    def _laser_scan_to_points(self, msg: LaserScan) -> List[Tuple[float, float, float]]:
        # Assumes the LaserScan lies in the sensor's X-Y plane (Z=0) and uses TF to place it in 3D.
        points: List[Tuple[float, float, float]] = []

        angle = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and self._min_range <= r <= self._max_range and r >= msg.range_min and r <= msg.range_max:
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                points.append((float(x), float(y), 0.0))
            angle += msg.angle_increment

        return points

    def _on_scan(self, msg: LaserScan):
        points = self._laser_scan_to_points(msg)
        header = msg.header

        # Using XYZ32 is usually enough for RViz.
        pc2_msg = point_cloud2.create_cloud_xyz32(header, points)
        self._pub.publish(pc2_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LaserScanToPointCloud2()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

