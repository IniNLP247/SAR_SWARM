import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from roboflow import Roboflow
import os
import time
import tempfile
import threading
from concurrent.futures import ThreadPoolExecutor


class PersonDetection(Node):
    def __init__(self):
        super().__init__('person_detection')

        self.bridge = CvBridge()
        self.frames_received = 0
        self.last_inference = 0
        self.inference_interval = 0.3
        self._executor = ThreadPoolExecutor(max_workers=1)
        self._inflight = None
        self._lock = threading.Lock()
        self._last_preds = []
        self._last_infer_ms = None

        rf = Roboflow(api_key=os.environ.get('ROBOFLOW_API_KEY', 'gs0RDAcdOh4HO23i6jhw'))
        project = rf.workspace().project("sar-top-down-detection")
        self.model = project.version("1").model

        self.sub = self.create_subscription(
            Image,
            '/world/forest/model/x500/link/camera_link/sensor/camera/image',
            self.image_callback,
            10
        )
        self.pub = self.create_publisher(Image, '/person_detection/annotated', 10)

        self.get_logger().info('Person detection node started')

    def _infer_roboflow(self, frame_bgr):
        t0 = time.monotonic()
        # Roboflow SDK expects a filepath.
        with tempfile.NamedTemporaryFile(suffix=".jpg", delete=True) as f:
            cv2.imwrite(f.name, frame_bgr)
            results = self.model.predict(f.name, confidence=40).json()
        preds = results.get("predictions", [])
        infer_ms = (time.monotonic() - t0) * 1000.0
        return preds, infer_ms

    def image_callback(self, msg):
        # Use monotonic time for throttling so inference cannot stall if ROS time
        # is paused (e.g., use_sim_time enabled but /clock not advancing).
        now = time.monotonic()
        self.frames_received += 1
        if self.frames_received in (1, 10, 30) or (self.frames_received % 60) == 0:
            self.get_logger().info(
                f"Received camera frames: {self.frames_received} (encoding={msg.encoding}, {msg.width}x{msg.height})"
            )
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # Always consume finished inference, even on frames where we skip starting a new one.
        with self._lock:
            if self._inflight is not None and self._inflight.done():
                try:
                    preds, infer_ms = self._inflight.result()
                    self._last_preds = preds
                    self._last_infer_ms = infer_ms
                    self.get_logger().info(f"Roboflow preds={len(preds)} infer_ms={infer_ms:.0f}")
                except Exception as e:
                    self.get_logger().warn(f'Inference error: {e}')
                finally:
                    self._inflight = None

        # Start a new inference on a timer.
        if now - self.last_inference >= self.inference_interval:
            self.last_inference = now
            with self._lock:
                if self._inflight is None:
                    self._inflight = self._executor.submit(self._infer_roboflow, frame.copy())

        # Draw most recent predictions (even on frames where we skip inference).
        preds = self._last_preds
        for pred in preds:
            try:
                x, y, w, h = int(pred['x']), int(pred['y']), int(pred['width']), int(pred['height'])
                conf = float(pred.get('confidence', 0.0))
                label = pred.get('class', 'person')
                cv2.rectangle(frame, (x - w//2, y - h//2), (x + w//2, y + h//2), (0, 255, 0), 2)
                cv2.putText(
                    frame,
                    f"{label} {conf:.2f}",
                    (x - w//2, y - h//2 - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (0, 255, 0),
                    2
                )
            except Exception:
                continue

        annotated_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        annotated_msg.header = msg.header
        self.pub.publish(annotated_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PersonDetection()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()