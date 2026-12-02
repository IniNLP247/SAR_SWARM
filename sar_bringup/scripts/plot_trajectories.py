#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Pose
from px4_msgs.msg import VehicleLocalPosition
import matplotlib.pyplot as plt
    
class TrajectoryPlotter(Node):
    def __init__(self):
        super().__init__('trajectory_plotter')    
        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )    
        slam_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )    
        # 1. SAR-LIVO Tightly-Coupled Odometry
        self.sub_livo = self.create_subscription(
            Odometry, '/sar/lio/odometry', self.livo_cb, slam_qos)    
        # 2. PX4 Fused Local Position
        self.sub_ekf = self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.ekf_cb, px4_qos)    
        # 3. Gazebo Ground Truth
        self.sub_gt = self.create_subscription(
            Pose, '/model/x500/pose', self.gt_cb, slam_qos)  

        self.livo_x, self.livo_y = [], []
        self.ekf_x, self.ekf_y = [], []
        self.gt_x, self.gt_y = [], []
        self.gt_origin = None    

        self.get_logger().info("Listening for trajectories (/sar/lio/odometry, /fmu/out/vehicle_local_position_v1, /model/x500/pose)...")
        self.get_logger().info("Press Ctrl+C when flight finishes to generate plot.")  

    def livo_cb(self, msg):
        self.livo_x.append(msg.pose.pose.position.x)
        self.livo_y.append(msg.pose.pose.position.y) 

    def ekf_cb(self, msg):
        # PX4 NED (x=North, y=East) -> Gazebo ENU / Startup-FLU (X=East, Y=North)
        self.ekf_x.append(msg.y)      
        self.ekf_y.append(msg.x)       

    def gt_cb(self, msg):
        # Zero-reference Gazebo world pose (-31.735, -10.158) to takeoff origin (0, 0)
        if self.gt_origin is None:
            self.gt_origin = (msg.position.x, msg.position.y)
        self.gt_x.append(msg.position.x - self.gt_origin[0])
        self.gt_y.append(msg.position.y - self.gt_origin[1])

    def plot(self):
        if not self.livo_x and not self.ekf_x:
            print("No trajectory data recorded!")
            return    

        plt.figure(figsize=(10, 8))    
        if self.gt_x:
            plt.plot(self.gt_x, self.gt_y, label='Gazebo Ground Truth', color='green', linewidth=1.5, linestyle=':')    
        if self.livo_x:
            plt.plot(self.livo_x, self.livo_y, label='SAR-LIVO (Tightly-Coupled LIO)', color='blue', linewidth=2)
            plt.scatter(self.livo_x[0], self.livo_y[0], color='blue', marker='o', label='Start')    
        if self.ekf_x:
            plt.plot(self.ekf_x, self.ekf_y, label='PX4 EKF2 (Fused Odometry)', color='red', linestyle='dashed')    
        plt.title('SAR-LIVO vs PX4 EKF2 vs Ground Truth')
        plt.xlabel('X [m] (Forward / North)')
        plt.ylabel('Y [m] (Left / East)')
        plt.legend()
        plt.grid(True)
        plt.axis('equal')            
        output_path = '/home/inigo/ros2_ws/drift_analysis.png'
        plt.savefig(output_path, dpi=300)
        print(f"Trajectory plot saved to: {output_path}")    
def main(args=None):
    rclpy.init(args=args)
    node = TrajectoryPlotter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.plot()
    finally:
        node.destroy_node()
        rclpy.shutdown()
if __name__ == '__main__':
    main()
