import scipy.ndimage
from geometry_msgs.msg import PoseStamped
import math

from collections import deque
from enum import Enum
import numpy as np
import scipy

ROBOT_WIDTH = 0.3
GROUND_THRESH = 50
NB_WALL_NEIGHBOUR = 2

class State(Enum):
    EXPLO = 1
    ARUCO = 2
    DELIVERY = 3
    FAIL = 4

def create_PoseStamped(stamp, frame_id, x, y, z):
    pose = PoseStamped()
        
    pose.header.frame_id = frame_id
    pose.header.stamp = stamp

    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    
    pose.pose.orientation.x = 0.0
    pose.pose.orientation.y = 0.0
    pose.pose.orientation.z = 0.0
    pose.pose.orientation.w = 1.0
    
    return pose

def get_borders(map_o, resolution, robot_pos):
    map = np.copy(map_o)
    kernel = np.full((3,3), 1)

    ground = (0 <= map) & (map < GROUND_THRESH)
    ground = scipy.ndimage.binary_dilation(ground, kernel)
    wall = (map >= GROUND_THRESH)

    wall = scipy.signal.convolve2d(wall, kernel)[1:-1,1:-1]
    wall = (wall > NB_WALL_NEIGHBOUR + 1)

    dilation_size = int(ROBOT_WIDTH // resolution) + 1
    dilation = scipy.ndimage.binary_dilation(wall, np.full((dilation_size, dilation_size), 1))
    
    labeled_map, _ = scipy.ndimage.label(ground & ~dilation, kernel)

    for i in range(1, labeled_map.max() + 1):
        mask = np.zeros_like(labeled_map)
        mask[labeled_map == i] = True
        mask = scipy.ndimage.binary_dilation(mask, np.full((dilation_size, dilation_size), 1))
        labeled_map[mask] = i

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

""" def compute_path_length(path):
    length = 0.0
    poses = path.poses
    for i in range(1, len(poses)):
        dx = poses[i].pose.position.x - poses[i - 1].pose.position.x
        dy = poses[i].pose.position.y - poses[i - 1].pose.position.y
        length += math.hypot(dx, dy)
    return length """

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

def get_filtered_map(map_o, resolution, origin):
    map = np.copy(map_o)
    kernel = np.full((3,3), 1)
    
    ground = (0 <= map) & (map < GROUND_THRESH)
    ground = scipy.ndimage.binary_dilation(ground, kernel)
    wall = (map >= GROUND_THRESH)
    
    wall_conv = scipy.signal.convolve2d(wall, kernel)[1:-1,1:-1]
    wall = (wall & (wall_conv > NB_WALL_NEIGHBOUR + 1))
    
    dilation_size = int(ROBOT_WIDTH // resolution) + 1
    dilation = scipy.ndimage.binary_dilation(wall, np.full((dilation_size, dilation_size), 1))
    
    labeled_map, _ = scipy.ndimage.label(ground & ~dilation, kernel)
    
    return labeled_map == labeled_map[origin[1], origin[0]]

def find_skeleton_dead_end(skeleton):
    neighbors = scipy.ndimage.convolve(skeleton.astype(np.uint8), np.ones((3, 3)), mode='constant')
    
    dead_ends = np.argwhere((skeleton == 1) & (neighbors == 2))
    #junctions = np.argwhere((skeleton == 1) & (neighbors >= 4))

    return dead_ends#, junctions

def euclidean_dist(p1, p2):
    return np.linalg.norm(np.array(p1) - np.array(p2))

def filter_nearest_points(points, masks, distance):
    filtered_points = []
    
    for p1 in points:
        if all(euclidean_dist(p1, p2) >= distance for p2 in masks):
            filtered_points.append(p1)
    
    return filtered_points

def get_graph_from_point(skeleton, corners):
    pixel_queue = deque()

    KERNEL_SIZE = 3
    MAX_PATH_LENGTH = 9

    graph_map = np.full(skeleton.shape, -1)
    height, width = skeleton.shape

    neighbour_pixel = [(1,0), (-1,0), (0,1), (0,-1), (1,1), (-1,1), (1,-1), (-1,-1)]

    end_corners = corners.copy()
    graph_node_count = len(corners)
    graph_edges = []

    for i, p in enumerate(corners):
        p = p.astype(np.int64)
        x = slice(max(0, p[0]-KERNEL_SIZE), min(height, p[0]+KERNEL_SIZE), 1)
        y = slice(max(0, p[1]-KERNEL_SIZE), min(width, p[1]+KERNEL_SIZE), 1)
        
        skel = skeleton[x, y].astype(np.int32)
        graph_map[x, y] = -1 + skel * (i+1)
        
        rows, cols = np.where(skel == 1)
        
        for j in range(len(rows)):
            pixel_queue.append((rows[j]+x.start, cols[j]+y.start, 0))
        
    while len(pixel_queue) > 0:
        x, y, dist = pixel_queue.popleft()
        color = graph_map[x, y]
        
        for offset in neighbour_pixel:
            x_, y_ = x+offset[0], y+offset[1]
            
            if not(0 < x_ < skeleton.shape[0] and 0 < y_ < skeleton.shape[1]):
                continue
            
            if skeleton[x_, y_] and graph_map[x_, y_] == -1:
                graph_map[x_, y_] = color
                pixel_queue.append((x_, y_, dist+1))
                
            if skeleton[x_, y_] and graph_map[x_, y_] != -1 and graph_map[x_, y_] != color:
                color2 = graph_map[x_, y_]
                if dist > MAX_PATH_LENGTH and color < color2:
                    end_corners.append(np.array([x_, y_]))

                    graph_edges.append((color, graph_node_count))
                    graph_edges.append((color2, graph_node_count))
                    graph_node_count += 1
                    #print(color, color2, graph_node_count)
                    
                elif color < color2:
                    graph_edges.append((color, color2))
                    #print(color, color2)
                    
    graph = {node: [] for node in list(range(graph_node_count))}
    for u, v in graph_edges:
        graph[u].append(v)
        graph[v].append(u)
                    
    return graph, end_corners, graph_edges

def find_path(start, graph):
    length = [0 for _ in range(len(graph.keys()))]
    
    def dfs_length(graph, current, origin, visited):
        if current in visited:
            return 0
        
        visited.add(current)
        max_depth = 0
        
        for i, next in enumerate(graph[current]):
            if next == origin:
                continue
            
            next_length = dfs_length(graph, next, current, visited.copy())
            max_depth = max(max_depth, next_length)
        
        length[current] = max(length[current], max_depth)
        return max_depth + 1

    path = []
    def dfs_rec(graph, current, visited):
        if current in visited:
            return
    
        path.append(current)
        visited.add(current)
        for next in graph[current]:
            dfs_rec(graph, next, visited)
                
    dfs_length(graph, start, None, set())
    
    for key, edges in graph.items():
        graph[key] = sorted(edges, key=lambda x: length[x])
    
    dfs_rec(graph, start, set())
    return path

def get_graph_from_aruco(ground_map, corners):
    corners = np.flip(np.array(corners), axis=1)
    pixel_queue = deque()

    graph_map = np.full(ground_map.shape, -1)
    distance_map = np.full(ground_map.shape, 0)
    
    height, width = ground_map.shape
     
    neighbour_pixel = [(1,0), (-1,0), (0,1), (0,-1)]
    graph_edges = {}

    for i, p in enumerate(corners):
        p = p.astype(np.int64)
        
        KERNEL_SIZE = 0 if ground_map[p[0], p[1]] else 6
        
        x = slice(max(0, p[0]-KERNEL_SIZE), min(height, p[0]+KERNEL_SIZE+1), 1)
        y = slice(max(0, p[1]-KERNEL_SIZE), min(width, p[1]+KERNEL_SIZE+1), 1)
        
        ground = ground_map[x, y].astype(np.int32)
        graph_map[x, y] = -1 + ground * (i+1)
        #print(-1 + ground * (i+1), graph_map[x, y].shape)
        
        rows, cols = np.where(ground == 1)
        
        for j in range(len(rows)):
            pixel_queue.append((rows[j]+x.start, cols[j]+y.start, 0))
        
    while len(pixel_queue) > 0:
        x, y, dist = pixel_queue.popleft()
        color = graph_map[x, y]
        
        for offset in neighbour_pixel:
            x_, y_ = x+offset[0], y+offset[1]
            
            if not(0 < x_ < ground_map.shape[0] and 0 < y_ < ground_map.shape[1]):
                continue
            
            if ground_map[x_, y_] and graph_map[x_, y_] == -1:
                graph_map[x_, y_] = color
                distance_map[x_, y_] = dist+1
                pixel_queue.append((x_, y_, dist+1))
                
            if ground_map[x_, y_] and graph_map[x_, y_] != -1 and graph_map[x_, y_] != color:
                color2 = graph_map[x_, y_] 

                if (color > color2) and (color, color2) not in graph_edges.keys():
                    graph_edges[(color, color2)] = dist+distance_map[x_, y_]
                
    graph = {node: [] for node in list(range(len(corners)))}
    for u, v in graph_edges:
        graph[u].append(v)
        graph[v].append(u)
                    
    return graph, corners, graph_edges, graph_map

def graph_to_spanning_tree_bfs(graph, start):
    visited = set()
    spanning_tree = {node: [] for node in graph}
    queue = deque()

    visited.add(start)
    queue.append(start)

    while queue:
        current = queue.popleft()
        for neighbor in graph[current]:
            if neighbor not in visited:
                visited.add(neighbor)
                queue.append(neighbor)

                spanning_tree[current].append(neighbor)
                spanning_tree[neighbor].append(current)

    return spanning_tree

def pos_matrix_to_real(pos, originx, originy, resolution):
    return float(pos[0]) * resolution + originx, float(pos[1]) * resolution + originy

def pos_real_to_matrix(pos, originx, originy, resolution):
    return int((float(pos[0])-originx) / resolution), int((float(pos[1])-originy) / resolution)

def plot_skeleton_with_points(maze, skeleton, dead_ends = None, junctions = None, ax=None):

    if ax is None:
        fig, ax = plt.subplots(figsize=(6,6))
    ax.imshow(maze, cmap='gray', interpolation='nearest')
    
    # Overlay skeleton in gray (semi-transparent)
    ax.imshow(np.ma.masked_where(skeleton == 0, skeleton), cmap='Greys', alpha=0.6)
    
    # Plot key points
    if dead_ends is None:
        return ax
    for y, x in dead_ends:
        ax.plot(x, y, 'ro', label='Dead End' if 'Dead End' not in ax.get_legend_handles_labels()[1] else "")
    
    if junctions is None:
        return ax
    for y, x in junctions:
        ax.plot(x, y, 'bo', label='Junction' if 'Junction' not in ax.get_legend_handles_labels()[1] else "")
        
    return ax