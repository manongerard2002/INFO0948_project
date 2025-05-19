import math

from geometry_msgs.msg import PoseArray, Pose, TransformStamped, PoseStamped

from action_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose, ComputePathToPose, FollowWaypoints
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from std_msgs.msg import Int32MultiArray, Empty

import matplotlib.pyplot as plt

DEFAULT_PATH_LENGTH = 3

# aller prendre celle de utils directement
GROUND_THRESH = 50
def compute_intermediate_path(map, x, y, resolution, path, max_segment):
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
        if map_value >= GROUND_THRESH or map_value == -1:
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

class Delivery(Node):

    def __init__(self):
        super().__init__('delivery')

        self.map_sub = self.create_subscription(OccupancyGrid, 'map', self.update_map_callback, 10)
        self.delivery_client_id_sub = self.create_subscription(Int32MultiArray, "delivery_locations", self.delivery_locations_callback, 10)
        self.location_sub = self.create_subscription(PoseArray, "pizza_client_locations", self.location_callback, 10)
        self.explored_sub = self.create_subscription(Empty, "explored", self.explored_callback, 10)

        self.compute_path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.waypoints_client = ActionClient(self, FollowWaypoints, 'follow_waypoints')

        self.delivery_ids = None
        self.pizza_client_locations = None
        self.delivery_locations = []
        self.map_discovered = False
        self.map = None
        self.resolution = None
        self.x = None
        self.y = None
        self.find_order = True
        self.go_to_delivery = False
        self.waypoint_destination = False
        self.path_length = DEFAULT_PATH_LENGTH #m

    def delivery_locations_callback(self, msg):
        if self.delivery_ids is None:
            self.delivery_ids = msg.data
            self.get_logger().info(f'Delivery required for clients: {self.delivery_ids}')
        # self.delivery_client_id_sub.destroy() # crée une erreur

    def location_callback(self, msg):
        if self.pizza_client_locations is None:
            self.get_logger().info(f'All arucos detected!')
            self.pizza_client_locations = msg.poses
        #self.location_sub.destroy() # crée une erreur

    def explored_callback(self, msg):
        if not self.map_discovered:
            self.get_logger().info(f'Exploration finished!')
            self.map_discovered = True
        #self.explored_sub.destroy() # crée une erreur

    def update_map_callback(self, msg: OccupancyGrid):
        if self.delivery_ids is not None and self.pizza_client_locations is not None and self.find_order: # and self.map_discovered:
            self.find_order = False
            self.resolution = msg.info.resolution
            self.map = np.array(msg.data).reshape(msg.info.height, msg.info.width)
            self.x, self.y = msg.info.origin.position.x, msg.info.origin.position.y
            plt.imshow(self.map)
            for i, pose in enumerate(self.pizza_client_locations):
                if i != 0 and i != 5:
                    continue
                loc = ((pose.position.x - self.x) // self.resolution, (pose.position.y - self.y) // self.resolution)
                plt.scatter(*loc, color='green')
                plt.text(loc[0]+1, loc[1]+1, f"{i} ({loc[0]}, {loc[1]})", color='white', fontsize=8)
            plt.savefig(f"output/delivery.jpeg")
            plt.close('all')

            self.get_logger().info(f'loc={self.pizza_client_locations}  ids={self.delivery_ids}')
            self.delivery_locations = [self.pizza_client_locations[i] for i in self.delivery_ids]
            self.go_to_delivery = True
            
            # TO DO: trouver ordre of delivery
            """ nb_delivery = len(self.delivery_locations)
            paths = np.array((nb_delivery+1, nb_delivery+1), dtype=object)
            for i, start_pose in enumerate(self.delivery_locations):
                for j, goal_pose in enumerate(self.delivery_locations):
                    if i == j:
                        paths[i, j] = None
                    else:
                        paths[i, j] = self.compute_path(start_pose, goal_pose)
                        self.get_logger().info(f'Path from {i} to {j}: {self.path[i, j]}') """

        if self.go_to_delivery:
            print("-- in go to delivery")
            if self.delivery_locations == []:
                print("-- delivery = []")
                return
            self.go_to_delivery = False
            if self.waypoint_destination:
                print("-- in waypoint_destination")
                """ # Does not work to only do that since path too long
                waypoints = []
                for loc in self.delivery_locations:
                    pose = PoseStamped()
                    pose.header.frame_id = 'map'
                    pose.pose = loc
                    waypoints.append(pose)
                goal_msg = FollowWaypoints.Goal()
                goal_msg.poses = waypoints """
                waypoint = []
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.pose = self.delivery_locations[0]
                waypoint.append(pose)
                goal_msg = FollowWaypoints.Goal()
                goal_msg.poses = waypoint
                self.waypoints_client.wait_for_server()
                self.get_logger().info(f'Sending waypoint : {pose.pose}')
                goal = self.waypoints_client.send_goal_async(goal_msg)
                goal.add_done_callback(self.waypoint_response_callback)
            else:
                print("-- not waypoint_destination: find path")
                # Get path
                goal_msg = ComputePathToPose.Goal()
                goal_msg.goal = self.create_PoseStamped('map', self.delivery_locations[0].position.x, self.delivery_locations[0].position.y, 0.0)
                goal_msg.use_start = False

                self.compute_path_client.wait_for_server()
                self.get_logger().info(f'Sending path goal : {goal_msg.goal}')
                goal = self.compute_path_client.send_goal_async(goal_msg)
                goal.add_done_callback(self.path_response_callback)

    def create_PoseStamped(self, frame_id, x, y, z):
        pose = PoseStamped()
            
        pose.header.frame_id = frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
    
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = z
        
        pose.pose.orientation.x = 0.0
        pose.pose.orientation.y = 0.0
        pose.pose.orientation.z = 0.0
        pose.pose.orientation.w = 1.0
        
        return pose

    def path_response_callback(self, future):
        path_handle = future.result()
        if not path_handle.accepted:
            self.get_logger().info('Path rejected :(')
            return
        self.get_logger().info('Path accepted :)')

        self._get_result_future = path_handle.get_result_async()
        self._get_result_future.add_done_callback(self.path_result_callback)
        
    def path_result_callback(self, future):
        result = future.result().result
        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Path creation successful.')
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().warn('Path was aborted.')
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn('Path was canceled.')
        else:
            self.get_logger().warn(f'Unexpected result status: {status}')

        path = result

        goal = [self.delivery_locations[0].position.x, self.delivery_locations[0].position.y]
        self.get_logger().info(f'poi goal : {goal}')
        if path is not None:
            path = path.path
            path_points = compute_intermediate_path(self.map, self.x, self.y, self.resolution, path, self.path_length)
            
            if path_points is not None:
                self.get_logger().info(f'path_points : {path_points}')
                goal[0] = path_points[0].pose.position.x
                goal[1] = path_points[0].pose.position.y
                if len(path_points) == 1:
                    self.waypoint_destination = True
                else:
                    self.waypoint_destination = False
        else:
            self.get_logger().info(f'No path => using final goal')
            self.waypoint_destination = True
        self.get_logger().info(f"value of map on the goal: {self.map[int((goal[1] - self.y) // self.resolution), int((goal[0] - self.x) // self.resolution)]}")

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.create_PoseStamped('map', goal[0], goal[1], 0.0)

        self.nav_to_pose_client.wait_for_server()
        self.get_logger().info(f'Sending navigation goal : Position: x={goal_msg.pose.pose.position.x:.3f}, y={goal_msg.pose.pose.position.y:.3f}, z={goal_msg.pose.pose.position.z:.3f} - Orientation: x={goal_msg.pose.pose.orientation.x:.3f}, y={goal_msg.pose.pose.orientation.y:.3f}, z={goal_msg.pose.pose.orientation.z:.3f}, w={goal_msg.pose.pose.orientation.w:.3f}')
        goal = self.nav_to_pose_client.send_goal_async(goal_msg)
        goal.add_done_callback(self.navigate_response_callback)

    def navigate_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            self.go_to_delivery = True
            return
        self.get_logger().info('Goal accepted :)')

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.navigate_result_callback)

    def navigate_result_callback(self, future):
        result = future.result().result
        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Goal reached successfully.')
            if self.path_length != DEFAULT_PATH_LENGTH:
                self.path_length = DEFAULT_PATH_LENGTH
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().error('Goal aborted. Path planning or control failed.')
            self.path_length /= 2
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn('Goal was canceled.')
            self.path_length /= 2
        else:
            self.get_logger().warn(f'Unexpected result status: {status}')
            self.path_length /= 2

        self.go_to_delivery = True # Compute a new goal

    def waypoint_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Waypoint rejected :(')
            return
        self.get_logger().info('Waypoint accepted :)')

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.waypoint_result_callback)

    def waypoint_result_callback(self, future):
        result = future.result().result
        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Waypooint reached successfully.')
            if self.path_length != DEFAULT_PATH_LENGTH:
                self.path_length = DEFAULT_PATH_LENGTH
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().error('Waypoint aborted. Path planning or control failed.')
            self.path_length /= 2
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn('Waypoint was canceled.')
            self.path_length /= 2
        else:
            self.get_logger().warn(f'Waypoint: Unexpected result status: {status}')
            self.path_length /= 2
        
        self.waypoint_destination = False
        self.go_to_delivery = True # Compute a new goal
        self.get_logger().info(f'before: self.delivery_locations={self.delivery_locations}')
        self.delivery_locations.pop(0) #remove location
        self.get_logger().info(f'after: self.delivery_locations={self.delivery_locations}')

def main():
    rclpy.init()
    node = Delivery()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()
