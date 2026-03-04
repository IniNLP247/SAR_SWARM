import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from ultralytics import YOLO
import cv2

class PersonDetection(Node):
    def __init__(self):
        super().__init__('person_detection')

        self.bridge = CvBridge()
        self.model = YOLO('yolo11n.pt')
        self.sub = self.create_subscription(Image, '/world/forest/model/x500/link/camera_link/sensor/camera/image', self.image_callback, 10)
        self.get_logger().info('Person detection node initialized')

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        results = self.model(frame, classes=[0], verbose=False)
        annotated_frame = results[0].plot()
        cv2.imshow('Argus Panoptes', annotated_frame)
        cv2.waitKey(1)

    
def main(args=None):
    rclpy.init(args=args)
    node = PersonDetection()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
