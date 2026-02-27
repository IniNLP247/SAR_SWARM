import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
import sys
import select
import threading
import math


class CircleFlight(Node):
    def __init__(self):
        super().__init__('circle_flight')

        self.cmd_pub = self.create_publisher(Twist, '/x500/cmd_vel', 10)
        self.enable_pub = self.create_publisher(Bool, '/x500/enable', 10)

        # Flight parameters (tunable)
        self.radius = 10.0
        self.speed = 2.0
        self.takeoff_height = 10.0
        self.takeoff_speed = 1.0
        self.cruise_altitude_hold = 0.3

        self.state = 'enabling'
        self.takeoff_start = None
        self.circle_start = None
        self.landing_start = None

        self.timer = self.create_timer(0.1, self.loop)

        # Start CLI in a background thread
        self.cli_thread = threading.Thread(target=self.cli, daemon=True)
        self.cli_thread.start()

        self.get_logger().info('Circle flight node started')
        self.print_help()

    def print_help(self):
        print("""
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
 SAR Drone Flight Controller
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
 Commands:
   land          → initiate landing now
   takeoff       → takeoff and start loitering
   set radius X  → set circle radius in meters
   set speed X   → set forward speed in m/s
   set alt X     → set takeoff altitude in meters
   set vz X      → set altitude hold bias
   status        → print current state and params
   help          → show this menu
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
""")

    def cli(self):
        while True:
            try:
                cmd = input('drone> ').strip().lower()
            except EOFError:
                break

            if cmd == 'land':
                if self.state in ('loiter', 'takeoff'):
                    self.get_logger().info('Manual land command received')
                    self.state = 'landing'
                    self.landing_start = self.get_clock().now().nanoseconds / 1e9
                else:
                    print(f'Cannot land from state: {self.state}')

            elif cmd == 'takeoff':
                if self.state == 'idle':
                    self.state = 'enabling'
                else:
                    print(f'Already in state: {self.state}')

            elif cmd.startswith('set radius'):
                parts = cmd.split()
                if len(parts) < 3:
                    try:
                        val = input('  radius (m): ')
                        self.radius = float(val)
                        print(f'Radius set to {self.radius} m')
                    except ValueError:
                        print('Invalid value')
                else:
                    try:
                        self.radius = float(parts[-1])
                        print(f'Radius set to {self.radius} m')
                    except ValueError:
                        print('Usage: set radius 10.0')

            elif cmd.startswith('set speed'):
                parts = cmd.split()
                if len(parts) < 3:
                    try:
                        val = input('  speed (m/s): ')
                        self.speed = float(val)
                        print(f'Speed set to {self.speed} m/s')
                    except ValueError:
                        print('Invalid value')
                else:
                    try:
                        self.speed = float(parts[-1])
                        print(f'Speed set to {self.speed} m/s')
                    except ValueError:
                        print('Usage: set speed 2.0')

            elif cmd.startswith('set alt'):
                parts = cmd.split()
                if len(parts) < 3:
                    try:
                        val = input('  altitude (m): ')
                        self.takeoff_height = float(val)
                        print(f'Altitude set to {self.takeoff_height} m')
                    except ValueError:
                        print('Invalid value')
                else:
                    try:
                        self.takeoff_height = float(parts[-1])
                        print(f'Altitude set to {self.takeoff_height} m')
                    except ValueError:
                        print('Usage: set alt 10.0')

            elif cmd.startswith('set vz'):
                parts = cmd.split()
                if len(parts) < 3:
                    try:
                        val = input('  vz bias (m/s): ')
                        self.cruise_altitude_hold = float(val)
                        print(f'Alt hold bias set to {self.cruise_altitude_hold} m/s')
                    except ValueError:
                        print('Invalid value')
                else:
                    try:
                        self.cruise_altitude_hold = float(parts[-1])
                        print(f'Alt hold bias set to {self.cruise_altitude_hold} m/s')
                    except ValueError:
                        print('Usage: set vz 0.3')

            elif cmd == 'status':
                print(f"""
  State:      {self.state}
  Radius:     {self.radius} m
  Speed:      {self.speed} m/s
  Altitude:   {self.takeoff_height} m
  Alt hold:   {self.cruise_altitude_hold} m/s
""")
            elif cmd == 'help':
                self.print_help()

            else:
                print(f'Unknown command: "{cmd}". Type help for options.')

    def enable(self):
        msg = Bool()
        msg.data = True
        self.enable_pub.publish(msg)

    def send_vel(self, vx=0.0, vy=0.0, vz=0.0, yaw_rate=0.0):
        msg = Twist()
        msg.linear.x = vx
        msg.linear.y = vy
        msg.linear.z = vz
        msg.angular.z = yaw_rate
        self.cmd_pub.publish(msg)

    def loop(self):
        now = self.get_clock().now().nanoseconds / 1e9

        if self.state == 'enabling':
            self.enable()
            self.state = 'takeoff'
            self.takeoff_start = now
            self.get_logger().info('Taking off!')

        elif self.state == 'takeoff':
            elapsed = now - self.takeoff_start
            if elapsed < self.takeoff_height / self.takeoff_speed:
                self.send_vel(vz=self.takeoff_speed)
            else:
                self.get_logger().info(f'Reached {self.takeoff_height}m — loitering. Type "land" to land.')
                self.state = 'loiter'
                self.circle_start = now

        elif self.state == 'loiter':
            yaw_rate = self.speed / self.radius
            self.send_vel(vx=self.speed, vz=self.cruise_altitude_hold, yaw_rate=yaw_rate)

        elif self.state == 'landing':
            elapsed = now - self.landing_start
            if elapsed < self.takeoff_height / self.takeoff_speed:
                self.send_vel(vz=-self.takeoff_speed)
            else:
                self.get_logger().info('Landed.')
                self.send_vel()
                self.state = 'idle'
                self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = CircleFlight()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()