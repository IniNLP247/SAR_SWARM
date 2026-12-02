import rclpy                                                                                                                                                               
from rclpy.node import Node                                                                                                                                                
from ros_gz_interfaces.srv import SetEntityPose                                                                                                                            
import random                                                                                                                                                              
import math                                                                                                                                                                
import time                                                                                                                                                                
from PIL import Image   


class ForestDeployer(Node):                                                                                                                                                
    def __init__(self, sector_x=0.0, sector_y=0.0, radius=100.0):                                                                                                           
        super().__init__('forest_deployer')                                                                                                                                                                                                                                                                                                               
        self.num_trees = 500                                                                                                                                               
        self.world_size = 3000.0                                                                                                                                           
        self.max_height = 500.0                                                                                                                                                                                                                                                                                                                           
        # 1. Load the heightmap image                                                                                                                                      
        heightmap_path = '/home/inigo/ros2_ws/sar_simulation/models/TerrainHeightmap/materials/textures/argus_heightmap.png'                                               
        self.img = Image.open(heightmap_path)                                                                                                                              
        self.img_width, self.img_height = self.img.size                                                                                                                                                                                                                                                                                                   
        is_16_bit = (self.img.mode == 'I' or self.img.mode == 'I;16')                                                                                                      
        self.max_pixel_val = 65535.0 if is_16_bit else 255.0                                                                                                                                                                                                                                                                                              
        # 2. Setup Gazebo teleport service client                                                                                                                          
        self.pose_client = self.create_client(SetEntityPose, '/world/forest/set_pose')                                                                                     
        while not self.pose_client.wait_for_service(timeout_sec=1.0):                                                                                                      
            self.get_logger().info('Waiting for Gazebo set_pose service...')                                                                                                                                                                                                                                                                              
        self.get_logger().info(f'Deploying {self.num_trees} trees to Sector ({sector_x}, {sector_y})')                                                                                                                                                                                                                                                    
        # 3. Teleport Loop                                                                                                                                                 
        for i in range(self.num_trees):                                                                                                                                    
            name = f'real_tree_{i}'                                                                                                                                                                                                                                                                                                                       
            # Scatter within the sector                                                                                                                                    
            angle = random.uniform(0, 2 * math.pi)                                                                                                                         
            r = random.uniform(0, radius)                                                                                                                                                                                                                                                                                                                 
            x = sector_x + r * math.cos(angle)                                                                                                                             
            y = sector_y + r * math.sin(angle)                                                                                                                             
            z = self.get_height_at(x, y)                                                                                                                                                                                                                                                                                                                  
            self.teleport_tree(name, x, y, z)                                                                                                                                                                                                                                                                                                             
        self.get_logger().info('All teleport commands sent.')


    def get_height_at(self, x, y):                                                                                                                                         
        col = int((x + (self.world_size / 2)) / self.world_size * self.img_width)                                                                                          
        row = int(((self.world_size / 2) - y) / self.world_size * self.img_height)                                                                                                                                                                                                                                                                        
        col = max(0, min(self.img_width - 1, col))                                                                                                                         
        row = max(0, min(self.img_height - 1, row))                                                                                                                                                                                                                                                                                                       
        pixel = self.img.getpixel((col, row))                                                                                                                              
        if isinstance(pixel, tuple):                                                                                                                                       
            pixel = pixel[0]                                                                                                                                                                                                                                                                                                                              
        world_z = (pixel / self.max_pixel_val) * self.max_height                                                                                                           
        return world_z - random.uniform(0.5, 1.5) 


    def teleport_tree(self, name, x, y, z):                                                                                                                                
        req = SetEntityPose.Request()                                                                                                                                      
        req.entity.name = name                                                                                                                                             
        req.entity.type = 2  # MODEL                                                                                                                                       
        req.pose.position.x = float(x)                                                                                                                                     
        req.pose.position.y = float(y)                                                                                                                                     
        req.pose.position.z = float(z)                                                                                                                                                                                                                                                                                                                    
        yaw = random.uniform(0, 6.28)                                                                                                                                      
        req.pose.orientation.w = math.cos(yaw / 2)                                                                                                                         
        req.pose.orientation.z = math.sin(yaw / 2)                                                                                                                         
        req.pose.orientation.x = 0.0                                                                                                                                       
        req.pose.orientation.y = 0.0                                                                                                                                                                                                                                                                                                                      
        # Async call, we don't wait for the response to keep it fast                                                                                                       
        self.pose_client.call_async(req)

def main(args=None):                                                                                                                                                       
    rclpy.init(args=args)                                                                                                                                                  
    # You can change the sector_x and sector_y here to move the mission area
    node = ForestDeployer(sector_x=-500.0, sector_y=-500.0, radius=100.0)        
    # Spin briefly to ensure the ROS network transmits the async packets
    rclpy.spin_once(node, timeout_sec=2.0)        
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()