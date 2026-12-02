import os                                                                                                                                                                  
import random                                                                                                                                                              
import csv                                                                                                                                                                 
from PIL import Image                                                                                                                                                                                                                                                                                                                                     
def build_world(base_sdf_path, output_sdf_path, heightmap_path):                                                                                                           
    NUM_FAKE_TREES = 2500                                                                                                                                                  
    NUM_REAL_TREES = 50                                                                                                                                                    
    NUM_CLUSTERS = 50                                                                                                                                                      
    TREES_PER_CLUSTER = NUM_FAKE_TREES // NUM_CLUSTERS                                                                                                                                                                                                                                                                                                    
    WORLD_SIZE = 3000.0                                                                                                                                                    
    MAX_HEIGHT = 500.0                                                                                                                                                     
    img = Image.open(heightmap_path)                                                                                                                                       
    img_width, img_height = img.size                                                                                                                                       
    is_16_bit = (img.mode == 'I' or img.mode == 'I;16')                                                                                                                    
    max_pixel_val = 65535.0 if is_16_bit else 255.0                                                                                                                                                                                                                                                                                                       
    print(f"[World Compiler] Generating {NUM_FAKE_TREES} Fake X-Trees in {NUM_CLUSTERS} clusters...")                                                                                                                                                                                                                                                     
    # Pre-calculate random cluster centers                                                                                                                                 
    clusters = [(random.uniform(-WORLD_SIZE/2, WORLD_SIZE/2), random.uniform(-WORLD_SIZE/2, WORLD_SIZE/2)) for _ in range(NUM_CLUSTERS)]                                                                                                                                                                                                                  
    xml_output = """    <!-- PROCEDURALLY GENERATED MEGA-FOREST -->                                                                                                        
    <model name="Fake_Forest">                                                                                                                                             
        <static>true</static>                                                                                                                                                
        <link name="forest_link">                                                                                                                                            
"""                                                                                                                                                                                                                                                                                                                                                       
    tree_data = [] # For the CSV                                                                                                                                                                                                                                                                                                                          
    for i in range(NUM_FAKE_TREES):                                                                                                                                        
        # Pick which cluster this tree belongs to                                                                                                                          
        cluster_idx = i // TREES_PER_CLUSTER                                                                                                                               
        cx, cy = clusters[cluster_idx]                                                                                                                                                                                                                                                                                                                    
        # Spawn tree tightly around the cluster center (Gaussian distribution)                                                                                             
        world_x = cx + random.gauss(0, 5.0)                                                                                                                                
        world_y = cy + random.gauss(0, 5.0)                                                                                                                                                                                                                                                                                                               
        col = int((world_x + (WORLD_SIZE / 2)) / WORLD_SIZE * img_width)                                                                                                   
        row = int(((WORLD_SIZE / 2) - world_y) / WORLD_SIZE * img_height)                                                                                                                                                                                                                                                                                 
        if col < 0 or col >= img_width or row < 0 or row >= img_height:                                                                                                    
            continue                                                                                                                                                                                                                                                                                                                                      
        pixel = img.getpixel((col, row))                                                                                                                                   
        if isinstance(pixel, tuple):                                                                                                                                       
            pixel = pixel[0]                                                                                                                                                                                                                                                                                                                              
        world_z = (pixel / max_pixel_val) * MAX_HEIGHT                                                                                                                                                                                                                                                                                                    
        sink_depth = random.uniform(0.5, 1.5)                                                                                                                              
        final_z = world_z - sink_depth                                                                                                                                     
        yaw = random.uniform(0, 3.14159 * 2)                                                                                                                                                                                                                                                                                                              
        z_center = final_z + 10.0                                                                                                                                          
        yaw_2 = yaw + 1.5708                                                                                                                                                                                                                                                                                                                              
        # Save to our CSV list!                                                                                                                                            
        tree_data.append([world_x, world_y, final_z, yaw])                                                                                                                                                                                                                                                                                                
        # Inject the raw visual planes                                                                                                                                     
        xml_output += f"""                                                                                                                                                 
        <visual name="tree_{i}_plane_1">                                                                                                                                   
            <cast_shadows>false</cast_shadows>                                                                                                                               
            <pose>{world_x:.2f} {world_y:.2f} {z_center:.2f} 0 0 {yaw:.2f}</pose>                                                                                            
            <geometry><plane><normal>0 -1 0</normal><size>10 20</size></plane></geometry>                                                                                    
            <material>                                                                                                                                                       
            <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><double_sided>true</double_sided>                                                                          
            <pbr><metal>                                                                                                                                                   
                <albedo_map>model://TerrainHeightmap/materials/textures/pine_tree.png</albedo_map>                                                                           
                <emissive_map>model://TerrainHeightmap/materials/textures/pine_tree.png</emissive_map>                                                                       
                <roughness>1.0</roughness><metalness>0.0</metalness>                                                                                                         
                <alpha_type>mask</alpha_type><alpha_threshold>0.5</alpha_threshold>                                                                                          
            </metal></pbr>                                                                                                                                                 
            </material>                                                                                                                                                      
        </visual>                                                                                                                                                          
        <visual name="tree_{i}_plane_2">                                                                                                                                   
            <cast_shadows>false</cast_shadows>                                                                                                                               
            <pose>{world_x:.2f} {world_y:.2f} {z_center:.2f} 0 0 {yaw_2:.2f}</pose>                                                                                          
            <geometry><plane><normal>0 -1 0</normal><size>10 20</size></plane></geometry>                                                                                    
            <material>                                                                                                                                                       
            <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><double_sided>true</double_sided>                                                                          
            <pbr><metal>                                                                                                                                                   
                <albedo_map>model://TerrainHeightmap/materials/textures/pine_tree.png</albedo_map>                                                                           
                <emissive_map>model://TerrainHeightmap/materials/textures/pine_tree.png</emissive_map>                                                                       
                <roughness>1.0</roughness><metalness>0.0</metalness>                                                                                                         
                <alpha_type>mask</alpha_type><alpha_threshold>0.5</alpha_threshold>                                                                                          
            </metal></pbr>                                                                                                                                                 
            </material>                                                                                                                                                      
        </visual>                                                                                                                                                          
"""                                                                                                                                                                                                                                                                                                                                                       
    xml_output += """                                                                                                                                                      
        </link>                                                                                                                                                              
    </model>                                                                                                                                                               
"""                                                                                                                                                                                                                                                                                                                                                       
    # --- INJECT THE 50 UNDERGROUND REAL TREES ---                                                                                                                         
    xml_output += "\n    <!-- PRE-LOADED REAL TREES (UNDERGROUND) -->\n"                                                                                                   
    for j in range(NUM_REAL_TREES):                                                                                                                                        
        xml_output += f"""    <include>                                                                                                                                    
        <uri>model://Optimized_Pine_Tree</uri>                                                                                                                             
        <name>real_tree_{j}</name>                                                                                                                                         
        <pose>0 0 -100 0 0 0</pose>                                                                                                                                        
    </include>\n"""                                                                                                                                                          
    # --- SAVE THE CSV FOR THE DIRECTOR ---
    csv_path = '/home/inigo/ros2_ws/fake_trees.csv'
    with open(csv_path, 'w', newline='') as csvfile:
        writer = csv.writer(csvfile)
        writer.writerow(['X', 'Y', 'Z', 'Yaw']) # Header
        writer.writerows(tree_data)
    print(f"[World Compiler] Saved {len(tree_data)} tree coordinates to {csv_path}")