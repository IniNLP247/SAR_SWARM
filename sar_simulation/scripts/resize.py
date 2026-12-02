import cv2

img_path = '/home/inigo/ros2_ws/sar_simulation/heightmaps/argus_heightmap.png' 
img = cv2.imread(img_path, cv2.IMREAD_UNCHANGED)

resize = cv2.resize(img, (1025, 1025), interpolation=cv2.INTER_AREA)

out_path = '/home/inigo/ros2_ws/sar_simulation/models/TerrainHeightmap/materials/textures/argus_heightmap.png'
cv2.imwrite(out_path, resize)

print("16-bit heightmap successfully resize and saved")