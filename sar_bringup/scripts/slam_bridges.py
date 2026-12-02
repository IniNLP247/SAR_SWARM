import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from px4_msgs.msg import SensorGps
import time

#The ENU to NED quaternion.
_INV_SQRT2 = 1.0 / math.sqrt(2.0)
ENU_TO_NED = (0.0, _INV_SQRT2, _INV_SQRT2, 0.0)


PX4_QOS = QoSProfile(
    reliability = ReliabilityPolicy.BEST_EFFORT,
    durability = DurabilityPolicy.VOLATILE,
    history = HistoryPolicy.KEEP_LAST,
    depth = 1,
)

def quat_multiply(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return (
         w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2, 
    )

class SlamBridge(Node):
    def __init__(self):
        super().__init__('slam_bridge')
        self.create_subscription(Odometry, '/kiss/odometry', self._odom_cb, 10)
        self._pub = self.create_publisher(VehicleOdometry, '/fmu/in/vehicle_visual_odometry', PX4_QOS)
        self._last_odom: VehicleOdometry | None = None
        self.create_timer(0.1, self._timer_cb)   # 10 Hz republish

    
    def _timer_cb(self):
        if self._last_odom is None:
            return
        msg = self._last_odom
        t = int(time.time() * 1e6)
        msg.timestamp = t
        msg.timestamp_sample = t
        self._pub.publish(msg)


    def _odom_cb(self, msg:Odometry) -> None:
        p = msg.pose.pose.position
        x_ned = p.y
        y_ned = p.x
        z_ned = -p.z

        q_ros = msg.pose.pose.orientation
        q_enu = (q_ros.w, q_ros.x, q_ros.y, q_ros.z)
        q_ned = quat_multiply(ENU_TO_NED, q_enu)
        odom = VehicleOdometry()
        odom.timestamp = int(time.time() * 1e6)
        odom.timestamp_sample = int(time.time() * 1e6)
        odom.quality = 100
        odom.pose_frame = VehicleOdometry.POSE_FRAME_NED
        odom.position = [float(x_ned), float(y_ned), float(z_ned)]
        odom.q = [float(q_ned[0]), float(q_ned[1]), float(q_ned[2]), float(q_ned[3])]
        odom.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
        odom.velocity = [float('nan')] * 3
        odom.angular_velocity = [float('nan')] * 3
        odom.position_variance = [0.1, 0.1, 0.1]
        odom.orientation_variance = [0.1, 0.1, 0.1]
        odom.velocity_variance = [float('nan')] * 3
        self._last_odom = odom


def main(args=None):
    rclpy.init(args=args)
    node = SlamBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


