import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from roboflow import Roboflow
import os


class PersonDetection(Node):
    def __init__(self):
        super().__init__('person_detection')

        self.bridge = CvBridge()
        self.last_inference = 0
        self.inference_interval = 0.3

        rf = Roboflow(api_key=os.environ.get('ROBOFLOW_API_KEY', 'gs0RDAcdOh4HO23i6jhw'))
        project = rf.workspace().project("sar-top-down-detection")
        self.model = project.version("1").model

        self.sub = self.create_subscription(
            Image,
            '/world/forest/model/x500/link/camera_link/sensor/camera/image',
            self.image_callback,
            10
        )

        self.get_logger().info('Person detection node started')

    def image_callback(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_inference < self.inference_interval:
            return
        self.last_inference = now

        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # Save temp file for roboflow prediction
        cv2.imwrite('/tmp/frame.jpg', frame)

        try:
            results = self.model.predict('/tmp/frame.jpg', confidence=40).json()

            for pred in results['predictions']:
                x, y, w, h = int(pred['x']), int(pred['y']), int(pred['width']), int(pred['height'])
                conf = pred['confidence']
                cv2.rectangle(frame, (x - w//2, y - h//2), (x + w//2, y + h//2), (0, 255, 0), 2)
                cv2.putText(frame, f"person {conf:.2f}",
                           (x - w//2, y - h//2 - 10),
                           cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        except Exception as e:
            self.get_logger().warn(f'Inference error: {e}')

        cv2.imshow('Argus Panoptes', frame)
        cv2.waitKey(1)


def main(args=None):
    rclpy.init(args=args)
    node = PersonDetection()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()