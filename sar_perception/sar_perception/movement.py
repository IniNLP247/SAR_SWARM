#!/usr/bin/env python3
"""
Minimal flight test: stream setpoints for 2 s, arm, climb for 10 s, then hover.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand

NAN = float('nan')

PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

# Ticks at 10 Hz
PREFLIGHT_TICKS = 100  # 10 s — let EKF2 fully converge before arming
ARMING_TICKS    = 20   # 2 s  — repeat arm + mode-switch commands for reliability
CLIMB_RATE      = 1.5  # m/s upward


class ClimbHoverNode(Node):
    def __init__(self):
        super().__init__('climb_hover_node')

        self._offboard_pub = self.create_publisher(
            OffboardControlMode, '/fmu/in/offboard_control_mode', PX4_QOS)
        self._setpoint_pub = self.create_publisher(
            TrajectorySetpoint, '/fmu/in/trajectory_setpoint', PX4_QOS)
        self._command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', PX4_QOS)

        self._tick = 0
        self.create_timer(0.1, self._loop)
        self.get_logger().info('Starting — preflighting for 2 s...')

    def _send_command(self, command: int, param1: float = 0.0, param2: float = 0.0) -> None:
        msg = VehicleCommand()
        msg.timestamp = int(self.get_clock().now().nanoseconds / 1000)
        msg.command = command
        msg.param1 = param1
        msg.param2 = param2
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        self._command_pub.publish(msg)

    def _loop(self) -> None:
        now_us = int(self.get_clock().now().nanoseconds / 1000)

        # OffboardControlMode must stream continuously at > 2 Hz
        ocm = OffboardControlMode()
        ocm.timestamp = now_us
        ocm.velocity = True
        self._offboard_pub.publish(ocm)

        sp = TrajectorySetpoint()
        sp.timestamp = now_us
        sp.position = [NAN, NAN, NAN]
        sp.acceleration = [NAN, NAN, NAN]
        sp.yaw = NAN

        t = self._tick

        if t < PREFLIGHT_TICKS:
            # Stream zero velocity — satisfies PX4's pre-offboard requirement
            sp.velocity = [0.0, 0.0, 0.0]
            sp.yawspeed = 0.0

        elif t < PREFLIGHT_TICKS + ARMING_TICKS:
            # Arm first, then request offboard mode — repeat each tick for reliability
            sp.velocity = [0.0, 0.0, 0.0]
            sp.yawspeed = 0.0
            self._send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
            self._send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            if t == PREFLIGHT_TICKS:
                self.get_logger().info('Arming and switching to offboard...')

        else:
            # Climb indefinitely — NED convention: negative z = up
            sp.velocity = [0.0, 0.0, -CLIMB_RATE]
            sp.yawspeed = 0.0
            if t == PREFLIGHT_TICKS + ARMING_TICKS:
                self.get_logger().info('Climbing...')

        self._setpoint_pub.publish(sp)
        self._tick += 1


def main(args=None):
    rclpy.init(args=args)
    node = ClimbHoverNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
