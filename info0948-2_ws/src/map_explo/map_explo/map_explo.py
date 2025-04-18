import scipy.ndimage
import scipy.signal
import rclpy
import numpy as np

from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose, PoseStamped
from PIL import Image

from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
import rclpy.time
import tf2_ros
import tf_transformations
import tf2_geometry_msgs
import math

import matplotlib.pyplot as plt
import scipy

ROBOT_WIDTH = 0.2
GROUND_THRESH = 50

class MapDiscover(Node):
    def __init__(self):
        super().__init__('map_discover')
        
        self.sub = self.create_subscription(OccupancyGrid, 'map', self.update_map_callback, 10)
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        self.map = True
        
        # self.broadcaster = tf2_ros.TransformBroadcaster(self)
        # self.tf_buffer = tf2_ros.Buffer()
        # self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def get_border(self, map_o, resolution, origin):
        map = np.copy(map_o)
        kernel = np.full((3,3), 1)
        
        ground = (0 <= map) & (map < GROUND_THRESH)
        ground = scipy.ndimage.binary_dilation(ground, kernel)
        wall = (map >= GROUND_THRESH)
        
        dilation_size = int(ROBOT_WIDTH // resolution) + 1
        dilation = scipy.ndimage.binary_dilation(wall, np.full((dilation_size, dilation_size), 1))
        
        labeled_map, _ = scipy.ndimage.label(ground & ~dilation, kernel)

        map[:,:] = 0
        map[labeled_map == labeled_map[origin[1], origin[0]]] = 1
        map[dilation] = -10
        
        map_conv = scipy.signal.convolve2d(map, kernel)[1:-1,1:-1]
        return (map_conv > 3) & (map_conv < 7)

    def get_poi(self, frontier):
        kernel = np.full((3,3), 1)
        labeled_border, nb_comp = scipy.ndimage.label(frontier, kernel)
        
        mesh_grid = np.mgrid[0:frontier.shape[0], 0:frontier.shape[1]]
        
        poi = []
        for i in range(nb_comp):
            a = (labeled_border == (i+1))
            center = (a * mesh_grid).sum(1).sum(1)/a.sum()
            poi.append((center[1], center[0]))

        return poi
    
    def goal_response_callback(self):
        self.map = True

    def update_map_callback(self, msg: OccupancyGrid):
        if not self.map:
            return
        
        self.map = False
        
        height, width = msg.info.height, msg.info.width
        resolution = msg.info.resolution
        
        origin = msg.info.origin
        x, y = -origin.position.x, -origin.position.y
        argx, argy = int(x//resolution), int(y//resolution)
        self.get_logger().info(f"resolution {resolution} | argx {argx} | argy {argy}")
        
        map = np.array(msg.data).reshape(height, width)

        self.get_logger().info(f"---------------------------------------------------------------------------------------------------------------")
        self.get_logger().info(f"map: {map}")
        
        plt.imshow(map)
        plt.savefig("map.jpeg", )
        np.save("map.npy", map)
        self.get_logger().info(f"saved image")

        borders = self.get_border(map, resolution, (argx, argy))
        plt.imshow(borders)
        plt.savefig("borders.jpeg", )
        np.save("borders.npy", borders)
        self.get_logger().info(f"saved borders")
        self.get_logger().info(f"---------------------------------------------------------------------------------------------------------------")
        
        poi = self.get_poi(borders)
        plt.imshow(borders)
        for p in poi:
            plt.scatter(*p)
        plt.savefig("borders_poi.jpeg", )
        
        self.get_logger().info(f"POI : {poi}")

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.pose.position.x = poi[0][0] * resolution + x
        goal_msg.pose.pose.position.y = poi[0][1] * resolution + y

        self.nav_to_pose_client.wait_for_server()
        self.get_logger().info(f"Sending naviagation goal (first POI) : {goal_msg.pose}--------------------------------------")
        self._send_goal_future = self.nav_to_pose_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        self.get_logger().info(f"Navigation goal sent-------------------------------")
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        self.get_logger().info(f"Goal response callback-------------------------------")
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(----------------------------------------')
            return
        self.get_logger().info('Goal accepted :)-----------------------------------------------')

        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        self.get_logger().info(f"result callback-------------------------------------------------------")
        result = future.result().result
        self.get_logger().info('Result: {0}'.format(result.sequence))
        self.get_logger().info(f"TO DO: compute a new goal")
        rclpy.shutdown()

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info('Received feedback: {0}'.format(feedback.partial_sequence))

def main(args=None):
    rclpy.init(args=args)
    map_discover = MapDiscover()
    rclpy.spin(map_discover)

    map_discover.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
