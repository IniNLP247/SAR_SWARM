import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import time
import ultralytics
from ultralytics.models import YOLO
import threading
from concurrent.futures import ThreadPoolExecutor

class PersonDetection(Node):
    def __init__(self):
        super().__init__('person_detection')

        self.bridge = CvBridge()
        self.frames_received = 0
        self.last_inference_time = 0.0
        self.inference_interval = 0.3 # 3Hz inference
        
        # Threading for non-blocking inference
        self._executor = ThreadPoolExecutor(max_workers=1)
        self._inflight = None
        self._lock = threading.Lock()
        
        # Storage for last known results to draw on every frame
        self._last_results = None
        self._last_infer_ms = 0.0

        # Load Local Model
        model_path = '/home/inigo/ros2_ws/run_300_H100_Clean/weights/best.pt'
        self.get_logger().info(f'Loading local model from {model_path}...')
        self.model = YOLO(model_path)

        # Gazebo Forest Camera Topic
        self.sub = self.create_subscription(
            Image,
            '/world/forest/model/x500/link/camera_link/sensor/camera/image',
            self.image_callback,
            10
        )
        self.pub = self.create_publisher(Image, '/person_detection/annotated', 10)

        self.get_logger().info('Local YOLO Detection Node Started')

    def _run_inference(self, frame_bgr):
        """Runs local YOLO inference on a numpy array."""
        t0 = time.monotonic()
        # Direct inference on the frame. No tempfiles needed!
        # stream=True is more memory efficient for video
        results = self.model.predict(
            source=frame_bgr, 
            conf=0.80, 
            imgsz=1024, 
            device=0, # Use RTX 3060
            verbose=False
        )
        infer_ms = (time.monotonic() - t0) * 1000.0
        return results[0], infer_ms

    def image_callback(self, msg):
        now = time.monotonic()
        self.frames_received += 1
        
        # Convert ROS Image to OpenCV
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 1. Process Finished Inference
        with self._lock:
            if self._inflight is not None and self._inflight.done():
                try:
                    res, ms = self._inflight.result()
                    if res is not None and hasattr(res, 'boxes'):
                        self._last_results = res
                        self._last_infer_ms = ms
                        # Using .__len__() or checking boxes directly
                        count = len(res.boxes) if res.boxes is not None else 0
                        self.get_logger().info(f"Targets: {count} | {ms:.1f}ms")
                except Exception as e:
                    self.get_logger().error(f'Inference Error: {e}')
                finally:
                    self._inflight = None

        # 2. Trigger New Inference (Throttled)
        if now - self.last_inference_time >= self.inference_interval:
            with self._lock:
                if self._inflight is None:
                    self.last_inference_time = now
                    # Pass a copy to avoid race conditions if the frame is modified
                    self._inflight = self._executor.submit(self._run_inference, frame.copy())

        # 3. Draw Results (Using built-in Ultralytics plot or manual CV2)
        if self._last_results is not None:
            # We use the results.plot() utility for easy visualization
            # Or you can iterate results.boxes for manual control (x1, y1, x2, y2)
            frame = self._last_results.plot() 

        # 4. Publish Annotated Frame
        annotated_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        annotated_msg.header = msg.header
        self.pub.publish(annotated_msg)

def main(args=None):
    rclpy.init(args=args)
    node = PersonDetection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()