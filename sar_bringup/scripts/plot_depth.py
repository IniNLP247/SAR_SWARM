#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data
import numpy as np
import matplotlib.pyplot as plt

class PlotDepth(Node):
    def __init__(self):
        super().__init__('plot_depth')
        self.bridge = CvBridge()
        self.sub = self.create_subscription(
            Image, '/camera_forward/depth/image_raw', self.image_callback, qos_profile_sensor_data)
        self.get_logger().info("Listening to /camera_forward/depth/image_raw for PyPlot visualization...")
        
        plt.ion()
        self.fig, self.ax = plt.subplots()
        self.im = None

    def image_callback(self, msg):
        self.get_logger().info(f"Received depth frame! Size: {msg.width}x{msg.height}")
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            cv_image = np.nan_to_num(cv_image, nan=0.0, posinf=0.0, neginf=0.0)

            if self.im is None:
                self.im = self.ax.imshow(cv_image, cmap='jet')
                self.fig.colorbar(self.im, ax=self.ax, label='Depth (meters)')
                self.ax.set_title('Real-Time Depth Feed')
            else:
                self.im.set_data(cv_image)
                self.im.set_clim(vmin=np.min(cv_image), vmax=np.max(cv_image))
            
            plt.pause(0.01)
        except Exception as e:
            self.get_logger().error(f"Error plotting image: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = PlotDepth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
