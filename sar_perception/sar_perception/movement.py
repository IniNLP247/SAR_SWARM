#!/usr/bin/env python3
import math
import sys
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
)

HELP = """
Commands:
  vz <m/s>      climb rate (positive = up)
  speed <m/s>   loiter horizontal speed
  radius <m>    loiter circle radius
  start         arm and fly
  stop          disarm and stop
  status        show current settings
"""

NAN = float('nan')

# PX4 uXRCE-DDS uses best-effort QoS
PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class DroneNode(Node):
    def __init__(self):
        super().__init__('drone_node')

        self._vz = 3.0
        self._speed = 2.0
        self._radius = 10.0
        self._running = False
        self._agl: float | None = None
        self._heading: float = 0.0  # yaw in radians, NED (clockwise from north)

        # Publishers → PX4
        self._offboard_mode_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', PX4_QOS)
        self._trajectory_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', PX4_QOS)
        self._vehicle_cmd_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', PX4_QOS)

        # Subscribers
        self.create_subscription(
            LaserScan, '/x500/altitude', self._rangefinder_cb, 10)
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position',
            self._local_pos_cb, PX4_QOS)

        # Control loop at 10 Hz — must publish offboard setpoints continuously
        self.create_timer(0.1, self._loop)

        print(HELP)
        self._print_status()

        threading.Thread(target=self._stdin_reader, daemon=True).start()

    # ------------------------------------------------------------------ #
    # Callbacks
    # ------------------------------------------------------------------ #

    def _rangefinder_cb(self, msg: LaserScan) -> None:
        if msg.ranges and math.isfinite(msg.ranges[0]) and msg.ranges[0] > 0.0:
            self._agl = msg.ranges[0]

    def _local_pos_cb(self, msg: VehicleLocalPosition) -> None:
        self._heading = msg.heading  # radians, NED convention

    # ------------------------------------------------------------------ #
    # CLI
    # ------------------------------------------------------------------ #

    def _stdin_reader(self) -> None:
        for line in sys.stdin:
            self._handle(line.strip())

    def _handle(self, line: str) -> None:
        if not line:
            return
        parts = line.split()
        cmd = parts[0].lower()

        if cmd == 'start':
            self._running = True
            self._arm_and_offboard()
            print('[>] Started.')
        elif cmd == 'stop':
            self._running = False
            self._disarm()
            print('[>] Stopped.')
        elif cmd == 'vz' and len(parts) == 2:
            self._vz = float(parts[1])
            print(f'[✓] vz = {self._vz} m/s')
        elif cmd == 'speed' and len(parts) == 2:
            self._speed = float(parts[1])
            print(f'[✓] speed = {self._speed} m/s')
        elif cmd == 'radius' and len(parts) == 2:
            self._radius = float(parts[1])
            print(f'[✓] radius = {self._radius} m')
        elif cmd == 'status':
            self._print_status()
        else:
            print('[!] Unknown command.')

    def _print_status(self) -> None:
        agl = f'{self._agl:.1f} m' if self._agl is not None else 'N/A'
        print(f'  running={self._running}  AGL={agl}')
        print(f'  vz={self._vz} m/s  speed={self._speed} m/s  radius={self._radius} m')

    # ------------------------------------------------------------------ #
    # PX4 commands
    # ------------------------------------------------------------------ #

    def _publish_vehicle_command(self, command: int,
                                  param1: float = 0.0,
                                  param2: float = 0.0) -> None:
        cmd = VehicleCommand()
        cmd.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        cmd.command = command
        cmd.param1 = param1
        cmd.param2 = param2
        cmd.target_system = 1
        cmd.target_component = 1
        cmd.source_system = 1
        cmd.source_component = 1
        cmd.from_external = True
        self._vehicle_cmd_pub.publish(cmd)

    def _arm_and_offboard(self) -> None:
        # The _loop timer is already publishing OffboardControlMode at 10 Hz,
        # satisfying PX4's requirement before the mode switch.
        # Switch to offboard mode (MAV_CMD_DO_SET_MODE, custom mode 6)
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        # Arm
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)

    def _disarm(self) -> None:
        self._publish_vehicle_command(
            VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)

    # ------------------------------------------------------------------ #
    # Control loop
    # ------------------------------------------------------------------ #

    def _loop(self) -> None:
        # OffboardControlMode must be published continuously at >2 Hz
        ocm = OffboardControlMode()
        ocm.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        ocm.position = False
        ocm.velocity = True
        ocm.acceleration = False
        ocm.attitude = False
        ocm.body_rate = False
        self._offboard_mode_pub.publish(ocm)

        sp = TrajectorySetpoint()
        sp.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        sp.position = [NAN, NAN, NAN]   # unused — velocity mode
        sp.acceleration = [NAN, NAN, NAN]
        sp.yaw = NAN

        if not self._running:
            # Hover in place
            sp.velocity = [0.0, 0.0, 0.0]
            sp.yawspeed = 0.0
        else:
            # Loiter circle: body-frame forward velocity rotated into NED world frame
            # using the drone's current heading from VehicleLocalPosition.
            # NED convention: x=north, y=east, z=down  (z positive = descending)
            yaw_rate = self._speed / self._radius if self._radius > 0.0 else 0.0
            sp.velocity = [
                self._speed * math.cos(self._heading),   # vx NED
                self._speed * math.sin(self._heading),   # vy NED
                -self._vz,                               # vz NED (negative = climbing)
            ]
            sp.yawspeed = yaw_rate  # rad/s, positive = clockwise in NED

        self._trajectory_pub.publish(sp)


def main(args=None):
    rclpy.init(args=args)
    node = DroneNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
