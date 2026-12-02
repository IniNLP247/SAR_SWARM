#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np

class DepthToColor(Node):
    def __init__(self):
        super().__init__('depth_to_color')
        self.bridge = CvBridge()

        # We subscribe directly to the remapped ROS2 topics from parameter_bridge
        topic_fwd = '/camera_forward/depth/image_raw'
        topic_down = '/camera_down/depth/image_raw'

        self.sub_fwd = self.create_subscription(Image, topic_fwd, self.fwd_cb, 5)
        self.pub_fwd = self.create_publisher(Image, '/camera_forward/depth/heatmap', 5)

        self.sub_down = self.create_subscription(Image, topic_down, self.down_cb, 5)
        self.pub_down = self.create_publisher(Image, '/camera_down/depth/heatmap', 5)
        
        self.get_logger().info("DepthToColor normalizer node started.")

    def process(self, msg, pub):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            
            # Replace NaNs or Infs with 0
            cv_image = np.nan_to_num(cv_image, nan=0.0, posinf=0.0, neginf=0.0)

            # Normalize dynamically
            min_val = np.min(cv_image)
            max_val = np.max(cv_image)

            if max_val - min_val > 0.001:
                normalized = (cv_image - min_val) / (max_val - min_val) * 255.0
            else:
                normalized = np.zeros_like(cv_image)

            normalized = normalized.astype(np.uint8)

            # Apply OpenCV Jet colormap (Heat signature)
            heatmap = cv2.applyColorMap(normalized, cv2.COLORMAP_JET)

            heatmap_msg = self.bridge.cv2_to_imgmsg(heatmap, encoding='bgr8')
            heatmap_msg.header = msg.header
            pub.publish(heatmap_msg)
        except Exception as e:
            self.get_logger().error(f"Failed to process depth image: {e}")

    def fwd_cb(self, msg):
        self.process(msg, self.pub_fwd)

    def down_cb(self, msg):
        self.process(msg, self.pub_down)

def main(args=None):
    rclpy.init(args=args)
    node = DepthToColor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
