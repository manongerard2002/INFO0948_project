import math

from geometry_msgs.msg import PoseArray, Pose, TransformStamped, PoseStamped

from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import FollowWaypoints
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from std_msgs.msg import Int32MultiArray, Empty

import matplotlib.pyplot as plt

class Delivery(Node):

    def __init__(self):
        super().__init__('delivery')

        self.map_sub = self.create_subscription(OccupancyGrid, 'map', self.update_map_callback, 10)
        self.delivery_client_id_sub = self.create_subscription(Int32MultiArray, "delivery_locations", self.delivery_locations_callback, 10)
        self.location_sub = self.create_subscription(PoseArray, "pizza_client_locations", self.location_callback, 10)
        self.explored_sub = self.create_subscription(Empty, "explored", self.explored_callback, 10)

        self.waypoints_client = ActionClient(self, FollowWaypoints, 'follow_waypoints')

        self.delivery_ids = None
        self.pizza_client_locations = None
        self.map_discovered = False
        self.find_order = True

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

    def update_map_callback(self, pose: OccupancyGrid):
        if self.delivery_ids is not None and self.pizza_client_locations is not None and self.find_order: # and self.map_discovered:
            resolution = pose.info.resolution
            x, y = pose.info.origin.position.x, pose.info.origin.position.y
            map = np.array(pose.data).reshape(pose.info.height, pose.info.width)
            plt.imshow(map)
            for i, pose in enumerate(self.pizza_client_locations):
                if i != 0 and i != 9:
                    continue
                loc = ((pose.position.x - x) // resolution, (pose.position.y - y) // resolution)
                plt.scatter(*loc, color='green')
                plt.text(loc[0]+1, loc[1]+1, f"{i} ({loc[0]}, {loc[1]})", color='white', fontsize=8)
            plt.savefig(f"output/delivery.jpeg")
            plt.close('all')

            self.get_logger().info(f'loc={self.pizza_client_locations}  ids={self.delivery_ids}')
            self.delivery_locations = [self.pizza_client_locations[i] for i in self.delivery_ids]
            goal_msg = FollowWaypoints.Goal()

            waypoints = []
            for loc in self.delivery_locations:
                pose = PoseStamped()
                pose.header.frame_id = 'map'
                pose.pose = loc
                waypoints.append(pose)
            goal_msg = FollowWaypoints.Goal()
            goal_msg.poses = waypoints
            self.waypoints_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)

            """ nb_delivery = len(self.delivery_locations)
            paths = np.array((nb_delivery+1, nb_delivery+1), dtype=object)
            for i, start_pose in enumerate(self.delivery_locations):
                for j, goal_pose in enumerate(self.delivery_locations):
                    if i == j:
                        paths[i, j] = None
                    else:
                        paths[i, j] = self.compute_path(start_pose, goal_pose)
                        self.get_logger().info(f'Path from {i} to {j}: {self.path[i, j]}') """
            # TO DO: trouver ordre of delivery + publish l'ordre avec l'attente de 3secondes

            #TEST: aller au aruco avec id 1

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(f'Received feedback: {feedback}')

def main():
    rclpy.init()
    node = Delivery()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()
