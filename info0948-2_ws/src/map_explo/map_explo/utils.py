import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from geometry_msgs.msg import PoseStamped
import math

import numpy as np
import scipy

ROBOT_WIDTH = 0.22
GROUND_THRESH = 50
NB_WALL_NEIGHBOUR = 2

def get_borders(map_o, resolution, robot_pos):
    map = np.copy(map_o)
    kernel = np.full((3,3), 1)

    ground = (0 <= map) & (map < GROUND_THRESH)
    ground = scipy.ndimage.binary_dilation(ground, kernel)
    wall = (map >= GROUND_THRESH)

    wall = map_conv = scipy.signal.convolve2d(wall, kernel)[1:-1,1:-1]
    wall = (wall > NB_WALL_NEIGHBOUR + 1)

    dilation_size = int(ROBOT_WIDTH // resolution) + 1
    dilation = scipy.ndimage.binary_dilation(wall, np.full((dilation_size, dilation_size), 1))
    
    labeled_map, _ = scipy.ndimage.label(ground & ~dilation, kernel)

    map[:,:] = 0
    map[labeled_map == labeled_map[robot_pos[1], robot_pos[0]]] = 1
    map[dilation] = -10
    
    undetermined = (map == 0)
    undetermined = scipy.ndimage.binary_dilation(undetermined, np.full((2*dilation_size, 2*dilation_size), 1))
    map[undetermined & ~dilation] = 0

    map_conv = scipy.signal.convolve2d(map, kernel)[1:-1,1:-1]
    return (map_conv > 3) & (map_conv < 7)

def get_pois(frontier):
    kernel = np.full((3,3), 1)
    labeled_border, nb_comp = scipy.ndimage.label(frontier, kernel)
    
    mesh_grid = np.mgrid[0:frontier.shape[0], 0:frontier.shape[1]]
    
    poi = []
    for i in range(nb_comp):
        a = (labeled_border == (i+1))
        center = (a * mesh_grid).sum(1).sum(1)/a.sum()
        poi.append((center[1], center[0]))

    return poi

def compute_path_length(path):
    length = 0.0
    poses = path.poses
    for i in range(1, len(poses)):
        dx = poses[i].pose.position.x - poses[i - 1].pose.position.x
        dy = poses[i].pose.position.y - poses[i - 1].pose.position.y
        length += math.hypot(dx, dy)
    return length

def compute_intermediate_path(map, x, y, resolution, path, max_segment, wall_cdt=True):
    print(f"max_segment={max_segment}")
    target_poses = []

    length = 0.0
    poses = path.poses

    if len(poses) == 0:
        return None

    for i in range(1, len(poses)):
        dx = poses[i].pose.position.x - poses[i - 1].pose.position.x
        dy = poses[i].pose.position.y - poses[i - 1].pose.position.y
        length += math.hypot(dx, dy)

        map_value =  map[int((poses[i].pose.position.y - y) // resolution), int((poses[i].pose.position.x - x) // resolution)]
        if wall_cdt and (map_value >= GROUND_THRESH or map_value == -1):
            if target_poses == []:
                print("-------------")
                print(f"above threshold: {map_value}")
            if i - 10 >= 0:
                print(f"i - 10: {i - 10}")
                target_poses.append(poses[i - 10])
            break

        if length > max_segment:
            target_poses.append(poses[i - 1])
            length = 0.0

    if target_poses == []:
        target_poses.append(poses[-1])

    return target_poses