import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from geometry_msgs.msg import PoseStamped
import math

import math

def compute_path_length(path):
    length = 0.0
    poses = path.poses
    for i in range(1, len(poses)):
        dx = poses[i].pose.position.x - poses[i - 1].pose.position.x
        dy = poses[i].pose.position.y - poses[i - 1].pose.position.y
        length += math.hypot(dx, dy)
    return length

def compute_intermediate_path(path, max_segment):
    target_poses = []
    
    length = 0.0
    poses = path.poses
    for i in range(1, len(poses)):
        dx = poses[i].pose.position.x - poses[i - 1].pose.position.x
        dy = poses[i].pose.position.y - poses[i - 1].pose.position.y
        length += math.hypot(dx, dy)
        
        if length > max_segment:
            target_poses.append(poses[i - 1])
            length = 0.0
            
    return target_poses