import scipy.ndimage
import scipy.signal
import rclpy
import numpy as np

from action_msgs.msg import GoalStatus
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose, PoseStamped, Twist, Point
from PIL import Image

from std_msgs.msg import Empty, Header
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose, ComputePathToPose
import rclpy.time
import tf2_ros
import tf_transformations
import tf2_geometry_msgs
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from nav2_msgs.action import Spin
from rclpy.duration import Duration

import math

import matplotlib.pyplot as plt
import scipy
from time import sleep

from map_explo import utils

DEFAULT_PATH_LENGTH = 3

class MapDiscover(Node):
    def __init__(self):
        super().__init__('map_discover')

        self.sub = self.create_subscription(OccupancyGrid, 'map', self.update_map_callback, 10)
        self.explored_pub = self.create_publisher(Empty, 'explored', 10)
        
        self.compute_path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        self._action_client = ActionClient(self, Spin, 'spin')

        self.goal = None
        self.goal_handle = None

        self.map_available = True
        self.map = None
        self.resolution = None
        self.x = None
        self.y = None
        self.closest_poi = None
        
        self.rotation_finished = False

        self.path_length = DEFAULT_PATH_LENGTH #m

        self.step = 1

        # self.broadcaster = tf2_ros.TransformBroadcaster(self)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def update_map_callback(self, msg: OccupancyGrid):
        if not self.map_available:
            return

        self.map_available = False
        self.map = msg
        self.get_logger().info('---update_map_callback---')

        self.get_logger().info('Waiting for rotate_angle action server...')
        self._action_client.wait_for_server()

        goal_msg = Spin.Goal()
        goal_msg.target_yaw = math.radians(360)  # 360° in radians
        goal_msg.time_allowance = Duration(seconds=20).to_msg()

        self.get_logger().info('Sending 360° rotation goal...')
        send_goal_future = self._action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.spin_response_callback)

        
            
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

        goal = [self.closest_poi[0] * self.resolution + self.x, self.closest_poi[1] * self.resolution + self.y]
        self.get_logger().info(f'poi goal : {goal}')
        if path is not None:
            path = path.path
            path_points = utils.compute_intermediate_path(self.map, self.x, self.y, self.resolution, path, self.path_length)
            
            if path_points is not None:
                self.get_logger().info(f'path_points : {path_points}')
                goal[0] = path_points[0].pose.position.x
                goal[1] = path_points[0].pose.position.y
        else:
            self.get_logger().info(f'No path => using final goal')
        self.get_logger().info(f"value of map on the goal: {self.map[int((goal[1] - self.y) // self.resolution), int((goal[0] - self.x) // self.resolution)]}")

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.create_PoseStamped('map', goal[0], goal[1], 0.0)

        self.nav_to_pose_client.wait_for_server()
        self.goal_handle = None
        self.get_logger().info(f'Sending navigation goal : Position: x={goal_msg.pose.pose.position.x:.3f}, y={goal_msg.pose.pose.position.y:.3f}, z={goal_msg.pose.pose.position.z:.3f} - Orientation: x={goal_msg.pose.pose.orientation.x:.3f}, y={goal_msg.pose.pose.orientation.y:.3f}, z={goal_msg.pose.pose.orientation.z:.3f}, w={goal_msg.pose.pose.orientation.w:.3f}')
        self.goal = self.nav_to_pose_client.send_goal_async(goal_msg)
        self.goal.add_done_callback(self.goal_response_callback)

        self.step += 1

    def goal_response_callback(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            self.map_available = True
            return
        self.get_logger().info('Goal accepted :)')

        self._get_result_future = self.goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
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

        self.map_available = True # Compute a new goal

    def spin_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Rotation goal was rejected.')
            return

        self.get_logger().info('Rotation goal accepted.')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_spin_callback)

    def get_spin_callback(self, future):
        result = future.result().result
        self.get_logger().info('Rotation complete.')
        
        # Retrieve map information
        msg = self.map
        self.resolution = msg.info.resolution
        self.map = np.array(msg.data).reshape(msg.info.height, msg.info.width)
        self.x, self.y = msg.info.origin.position.x, msg.info.origin.position.y
        """ argx, argy = int((-x)//self.resolution), int((-y)//self.resolution)
        self.get_logger().info(f"self.resolution {self.resolution} | argx {argx} | argy {argy}") """

        # Get robot position
        try:
            transform = self.tf_buffer.lookup_transform(
                'map',
                'base_link', # a voir lequel mettre
                rclpy.time.Time())

            robot_x = int((transform.transform.translation.x - self.x) // self.resolution)
            robot_y = int((transform.transform.translation.y - self.y) // self.resolution)
            self.get_logger().info(f'robot position: {robot_x}, {robot_y}')
        except TransformException as ex:
            self.get_logger().info(f'Could not transform to get the robot position: {ex}')
            self.map_available = True
            return

        """ plt.imshow(self.map)
        plt.savefig(f"output/map_{self.step}.jpeg", ) """
        np.save(f"output/map_{self.step}.npy", self.map)

        borders = utils.get_borders(self.map, self.resolution, (robot_x, robot_y))
        """ plt.imshow(borders)
        plt.savefig(f"output/borders_{self.step}.jpeg", )
        plt.close('all')
        np.save(f"output/borders_{self.step}.npy", borders) """
        
        pois = utils.get_pois(borders)
        """ plt.imshow(borders)
        for poi in pois:
            plt.scatter(*poi)
        plt.savefig(f"output/borders_poi_{self.step}.jpeg", )
        plt.close('all') """
        
        self.get_logger().info(f"POIs : {pois}")

        if len(pois) != 0:
            distances = [(poi[0] - robot_x)**2 + (poi[1] - robot_y)**2 for poi in pois] #euclidean norm mais sans sqrt car inutile
            closest_idx = np.argmin(distances)
            self.closest_poi = pois[closest_idx]
            self.get_logger().info(f'The poi selected is {self.closest_poi}')

            fig, axs = plt.subplots(1, 2, figsize=(12, 6))
            axs[0].imshow(self.map)
            axs[0].scatter(robot_x, robot_y, color='blue', s=20)
            for i, poi in enumerate(pois):
                axs[0].scatter(*poi, color='green' if i == closest_idx else 'red')
                axs[0].text(poi[0]+1, poi[1]+1, f"{i} ({poi[0]}, {poi[1]}) {distances[i]:.0f}", color='white', fontsize=8)
            axs[0].text(robot_x+1, robot_y+1, f"({robot_x}, {robot_y})", color='white', fontsize=8)
            axs[0].set_title("Map")

            axs[1].imshow(borders)
            axs[1].scatter(robot_x, robot_y, color='blue', s=20)
            for i, poi in enumerate(pois):
                axs[1].scatter(*poi, color='green' if i == closest_idx else 'red')
                axs[1].text(poi[0]+1, poi[1]+1, f"{i} ({poi[0]}, {poi[1]}) {distances[i]:.0f}", color='white', fontsize=8)
            axs[1].set_title("Borders and POIs")
            plt.savefig(f"output/map_et_borders_poi_{self.step}.jpeg")
            plt.close('all')

            # Get path
            goal_msg = ComputePathToPose.Goal()
            goal_msg.goal = self.create_PoseStamped('map',
                                                   self.closest_poi[0] * self.resolution + self.x,
                                                   self.closest_poi[1] * self.resolution + self.y,
                                                   0.0)
            goal_msg.use_start = False

            self.compute_path_client.wait_for_server()
            self.get_logger().info(f'Sending path goal : {goal_msg.goal}')
            goal = self.compute_path_client.send_goal_async(goal_msg)
            goal.add_done_callback(self.path_response_callback)

            """ self.get_logger().warn(f"ComputePathToPose result status : {future.status}")
            self.path = future.result """
        else:
            # Shutdown the node
            self.get_logger().info(f"No more navigation goal: shutdown")
            plt.imshow(self.map)
            plt.savefig(f"output/map_final.jpeg", )
            np.save(f"output/map_final.npy", self.map)
            self.explored_pub.publish(Empty())
            # TO DO: save la self.map dans le format de ros pour savoir relancer la task2 si il y a un souci
            """ if self.goal_handle is not None:
                self.get_logger().info(f"Canceling last goal since no more POI")
                self.goal_handle.cancel_goal_async() """
            self.nav_to_pose_client.destroy()
            self.sub.destroy()
            self.destroy_node()
            rclpy.shutdown()

def main(args=None):
    rclpy.init(args=args)
    map_discover = MapDiscover()
    rclpy.spin(map_discover)

    print('Destroy node')
    map_discover.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

# m = 2/3 r - 5 
# r = real position
# m = measured position
# r = 3/2 * (m + 5)