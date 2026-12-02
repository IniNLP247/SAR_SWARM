#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from px4_msgs.msg import ActuatorMotors, VehicleOdometry, VehicleImu
from actuator_msgs.msg import Actuators
from sensor_msgs.msg import Imu, NavSatFix

MAX_ROT_VEL = 1000.0
_INV_SQRT2 = 1.0 / math.sqrt(2.0)
_IMU_DT_US = 4000  # 250 Hz → 4000 µs

PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
IMU_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class HitlBridge(Node):
    def __init__(self):
        super().__init__('hitl_bridge')

        self._imu_pub = self.create_publisher(VehicleImu, '/fmu/in/vehicle_imu', IMU_QOS)
        self._odom_pub = self.create_publisher(VehicleOdometry, '/fmu/in/vehicle_visual_odometry', PX4_QOS)

        self.create_subscription(ActuatorMotors, '/fmu/out/actuator_motors', self._actuator_cb, PX4_QOS)
        self.create_subscription(Imu, '/world/forest/model/x500/link/base_link/sensor/imu_sensor/imu', self._imu_cb, IMU_QOS)
        self.create_subscription(NavSatFix, '/world/forest/model/x500/link/base_link/sensor/navsat_sensor/navsat', self._navsat_cb, IMU_QOS)
        self._ref_lat = 0.0
        self._ref_lon = 0.0
        self._ref_alt = 0.0
        self._ref_set = False
        self._last_imu_us = None


        self._motor_pub = self.create_publisher(Actuators, '/x500/command/motor_speed', 10)

    def _actuator_cb(self, msg: ActuatorMotors):
        out = Actuators()
        out.header.stamp = self.get_clock().now().to_msg()
        out.velocity = [float(msg.control[i]) * MAX_ROT_VEL for i in range(4)]
        self._motor_pub.publish(out)

    def _imu_cb(self, msg: Imu):
        now_us = self.get_clock().now().nanoseconds // 1000
        if self._last_imu_us is not None:
            dt_us = int(now_us - self._last_imu_us)
            dt_us = max(2000, min(20000, dt_us))  # clamp 2–20 ms
        else:
            dt_us = _IMU_DT_US
        self._last_imu_us = now_us

        vi = VehicleImu()
        vi.timestamp = now_us
        vi.timestamp_sample = now_us
        dt_s = dt_us * 1e-6
        vi.delta_angle = [
            float(msg.angular_velocity.x) * dt_s,
            float(-msg.angular_velocity.y) * dt_s,
            float(-msg.angular_velocity.z) * dt_s,
        ]
        vi.delta_velocity = [
            float(msg.linear_acceleration.x) * dt_s,
            float(-msg.linear_acceleration.y) * dt_s,
            float(-msg.linear_acceleration.z) * dt_s,
        ]
        vi.delta_angle_dt = dt_us
        vi.delta_velocity_dt = dt_us
        vi.delta_angle_clipping = 0
        vi.delta_velocity_clipping = 0
        vi.accel_calibration_count = 0
        vi.gyro_calibration_count = 0
        vi.accel_device_id = 1310988
        vi.gyro_device_id = 1310988
        self._imu_pub.publish(vi)



    def _navsat_cb(self, msg: NavSatFix):
        if not self._ref_set:
            self._ref_lat = msg.latitude
            self._ref_lon = msg.longitude
            self._ref_alt = msg.altitude
            self._ref_set = True
            return
        R = 6378137.0
        dlat = math.radians(msg.latitude - self._ref_lat)
        dlon = math.radians(msg.longitude - self._ref_lon)
        east = R * math.cos(math.radians(self._ref_lat)) * dlon
        north = R * dlat
        up = msg.altitude - self._ref_alt
        odom = VehicleOdometry()
        now_us = self.get_clock().now().nanoseconds // 1000
        odom.timestamp = now_us
        odom.timestamp_sample = now_us
        odom.pose_frame = VehicleOdometry.POSE_FRAME_NED
        odom.position = [float(north), float(east), float(-up)]
        odom.q = [1.0, 0.0, 0.0, 0.0]
        odom.velocity_frame = VehicleOdometry.VELOCITY_FRAME_UNKNOWN
        odom.velocity = [float('nan')] * 3
        odom.angular_velocity = [float('nan')] * 3
        odom.position_variance = [0.5, 0.5, 1.0]
        odom.orientation_variance = [0.01, 0.01, 0.01]
        odom.velocity_variance = [float('nan')] * 3
        self._odom_pub.publish(odom)


def main():
    rclpy.init()
    rclpy.spin(HitlBridge())
    rclpy.shutdown()


if __name__ == '__main__':
    main()
