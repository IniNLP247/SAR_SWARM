#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleAttitude
from sensor_msgs.msg import LaserScan
from pynput import keyboard
from pymavlink import mavutil
import math
import struct


NAN = float('nan')

PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

# Ticks at 10 Hz
PREFLIGHT_TICKS  = 40  # 3 s — stream setpoints before any commands
OFFBOARD_TICKS   = 30  # 2 s — switch to offboard mode first
ARMING_TICKS     = 40  # 2 s — arm after offboard mode is engaged
CLIMB_RATE      = 1.0  # m/s upward (NED: negative z)
TARGET_ALT_M    = 10.0  # metres above takeoff
HORIZONTAL_SPEED = 2.0  # m/s
YAW_RATE = 0.5  # rad/s


class MovementSitlNode(Node):
    def __init__(self):
       super().__init__('movement_sitl')
       self._offboard_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', PX4_QOS)
       self._trajectory_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', PX4_QOS)
       self._vehicle_command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', PX4_QOS)
       self._keys_held = set()
       self._gnss_enabled = True
       self._mav = mavutil.mavlink_connection('udpout:localhost:14580', source_system=254)
       self._listener = keyboard.Listener(on_press=self._on_press, on_release=self._on_release)
       self._listener.start()
       self._ticks = 0
       self._landing_triggered = False

       self._timer = self.create_timer(0.1, self._loop)

       self._heading = 0.0
       self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self._attitude_cb, PX4_QOS)

    def _attitude_cb(self, msg: VehicleAttitude) -> None:
        q = msg.q

        self._heading = math.atan2(
            2.0 * (q[0] * q[3] + q[1] * q[2]),
            1.0 - 2.0 * (q[2] * q[2] + q[3] * q[3])
        )
    
    def _on_press(self, key) -> None:
        try:
            ch = key.char.lower()
        except (AttributeError, KeyError):
            return
        if ch == 'g' and ch not in self._keys_held:  # edge-triggered: one toggle per press
            self._toggle_gnss()
        self._keys_held.add(ch)

    def _toggle_gnss(self) -> None:
        # CMD 420 (INJECT_FAILURE / SENSOR_GPS) is only handled by SimulatorMavlink, not gz_bridge,
        # so instead flip EKF2_GPS_CTRL / EKF2_EV_CTRL at runtime. EKF2 re-reads on parameter_update.
        self._gnss_enabled = not self._gnss_enabled
        gps_ctrl = 7 if self._gnss_enabled else 0  # 7 = lat/lon | alt | 3D vel
        ev_ctrl = 0 if self._gnss_enabled else 7   # 7 = horiz pos | vert pos | 3D vel
        self._mav.mav.param_set_send(
            1, 1, b'EKF2_GPS_CTRL',
            struct.unpack('<f', struct.pack('<i', gps_ctrl))[0],
            mavutil.mavlink.MAV_PARAM_TYPE_INT32)
        self._mav.mav.param_set_send(
            1, 1, b'EKF2_EV_CTRL',
            struct.unpack('<f', struct.pack('<i', ev_ctrl))[0],
            mavutil.mavlink.MAV_PARAM_TYPE_INT32)
        if self._gnss_enabled:
            self.get_logger().info('GNSS fusion RESTORED (EKF2_GPS_CTRL=7, EKF2_EV_CTRL=0)')
        else:
            self.get_logger().warn('GNSS fusion CUT (EKF2_GPS_CTRL=0) - handing off to EV (EKF2_EV_CTRL=7)')

    def _on_release(self, key) -> None:
        try:
            self._keys_held.discard(key.char.lower())
        except (AttributeError, KeyError):
            pass

    def _send_command(self, command: int, param1: float = 0.0, param2: float = 0.0) -> None:
        vc = VehicleCommand()
        vc.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        vc.command = command
        vc.param1 = param1
        vc.param2 = param2
        vc.target_system = 1
        vc.target_component = 1
        vc.source_system = 1
        vc.source_component = 1
        vc.from_external = True
        self._vehicle_command_pub.publish(vc)

    def _loop(self) -> None:
        now_us = int(self.get_clock().now().nanoseconds / 1000)
        ocm = OffboardControlMode()
        ocm.timestamp = now_us
        ocm.velocity = True
        self._offboard_pub.publish(ocm)
        tsp = TrajectorySetpoint()
        tsp.timestamp = now_us
        tsp.position = [NAN, NAN, NAN]
        tsp.acceleration = [NAN, NAN, NAN]
        tsp.yaw = NAN

        vx_body = 0.0
        if 'w' in self._keys_held: vx_body += HORIZONTAL_SPEED
        elif 's' in self._keys_held: vx_body -= HORIZONTAL_SPEED

        vy_body = 0.0
        if 'a' in self._keys_held: vy_body -= HORIZONTAL_SPEED
        elif 'd' in self._keys_held: vy_body += HORIZONTAL_SPEED

        vz = 0.0
        if 'z' in self._keys_held: vz -= CLIMB_RATE #NED: up is negative z
        if 'x' in self._keys_held: vz += CLIMB_RATE

        yawspeed = 0.0
        if 'e' in self._keys_held: yawspeed += YAW_RATE
        if 'q' in self._keys_held: yawspeed -= YAW_RATE

        
        #Landing function
        if 'c' in self._keys_held and not self._landing_triggered:
            self._send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.get_logger().info('Landing command sent. Auto-landing in process....')
            self._landing_triggered = True

        vx_world = vx_body * math.cos(self._heading) - vy_body * math.sin(self._heading)
        vy_world = vx_body * math.sin(self._heading) + vy_body * math.cos(self._heading)

        tsp.velocity = [vx_world, vy_world, vz]
        tsp.yawspeed = yawspeed
        self._trajectory_pub.publish(tsp)

        self._ticks += 1

        t = self._ticks

        offboard_end = PREFLIGHT_TICKS + OFFBOARD_TICKS
        arm_end = offboard_end + ARMING_TICKS

        if t < arm_end:
            tsp.velocity = [0.0, 0.0, 0.0]
            tsp.yawspeed = 0.0
        else:
            tsp.velocity = [vx_world, vy_world, vz]
            tsp.yawspeed = yawspeed

        if t < PREFLIGHT_TICKS:
            pass
        elif t < offboard_end:
            self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)  # set mode to offboard
            if t == PREFLIGHT_TICKS:
                self.get_logger().info('Switching to offboard mode')
        elif t < arm_end:
            self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)  # arm
            if t == arm_end:
                self.get_logger().info('Arming UAV...')
        else:
            if t == arm_end:
                self.get_logger().info('UAV armed and on standby')




def main(args=None):
    rclpy.init(args=args)
    node = MovementSitlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
