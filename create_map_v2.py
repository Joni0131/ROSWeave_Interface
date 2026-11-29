import numpy as np
import cv2
import yaml
import os

map_dir = 'nav2_ws/maps'
if not os.path.exists(map_dir):
    os.makedirs(map_dir)

# 100x100 pixels, each 0.05m -> 5m x 5m map
width = 100
height = 100
resolution = 0.05

map_data = np.zeros((height, width), dtype=np.uint8)
# Create some walls
map_data[0:height, 0] = 255
map_data[0:height, width-1] = 255
map_data[0, 0:width] = 255
map_data[height-1, 0:width] = 255

# Add a wall in the middle
map_data[40:60, 40:60] = 255

cv2.imwrite(os.path.join(map_dir, 'map.pgm'), map_data)

map_yaml = {
    'image': 'map.pgm',
    'resolution': resolution,
    'origin': [0.0, 0.0, 0.0],
    'occupied_thresh': 0.65,
    'free_thresh': 0.196,
    'negate': False,
    'mode': 'trinary'
}

with open(os.path.join(map_dir, 'map.yaml'), 'w') as f:
    yaml.dump(map_yaml, f, default_flow_style=False)

print("Map created successfully in nav2_ws/maps")
