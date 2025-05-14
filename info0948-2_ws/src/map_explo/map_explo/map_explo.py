import scipy.ndimage
import scipy.signal
import rclpy
import numpy as np

from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose, PoseStamped, Twist
from PIL import Image

from std_msgs.msg import Empty
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose, ComputePathToPose
import rclpy.time
import tf2_ros
import tf_transformations
import tf2_geometry_msgs
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

import math

import matplotlib.pyplot as plt
import scipy
from time import sleep

ROBOT_WIDTH = 0.2
GROUND_THRESH = 50
NB_WALL_NEIGHBOUR = 2

class MapDiscover(Node):
    def __init__(self):
        super().__init__('map_discover')

        self.sub = self.create_subscription(OccupancyGrid, 'map', self.update_map_callback, 10)
        self.explored_pub = self.create_publisher(Empty, "explored", 10)
        
        self.compute_path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # Create a timer to periodically check for new better goals
        self.timer = self.create_timer(15.0, self.periodic_check_callback)
        self.rotation_pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.goal = None
        self.goal_handle = None

        self.map = True

        self.step = 1
        
        # self.broadcaster = tf2_ros.TransformBroadcaster(self)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def get_borders(self, map_o, resolution, robot_pos):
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

        map_conv = scipy.signal.convolve2d(map, kernel)[1:-1,1:-1]
        return (map_conv > 3) & (map_conv < 7)

    def get_pois(self, frontier):
        kernel = np.full((3,3), 1)
        labeled_border, nb_comp = scipy.ndimage.label(frontier, kernel)
        
        mesh_grid = np.mgrid[0:frontier.shape[0], 0:frontier.shape[1]]
        
        poi = []
        for i in range(nb_comp):
            a = (labeled_border == (i+1))
            center = (a * mesh_grid).sum(1).sum(1)/a.sum()
            poi.append((center[1], center[0]))

        return poi

    def update_map_callback(self, msg: OccupancyGrid):
        if not self.map:
            return
        
        self.map = False
        
        height, width = msg.info.height, msg.info.width
        resolution = msg.info.resolution
        
        origin = msg.info.origin
        x, y = origin.position.x, origin.position.y
        argx, argy = int((-x)//resolution), int((-y)//resolution)
        self.get_logger().info("---------------------")
        self.get_logger().info(f"resolution {resolution} | argx {argx} | argy {argy}")
        
        map = np.array(msg.data).reshape(height, width)

        # Get robot position
        try:
            transform = self.tf_buffer.lookup_transform(
                'map',
                'base_link', # a voir lequel mettre
                rclpy.time.Time())

            robot_x = int((transform.transform.translation.x - x) // resolution)
            robot_y = int((transform.transform.translation.y - y) // resolution)
            self.get_logger().info(f'robot position: {robot_x}, {robot_y}')
        except TransformException as ex:
            self.get_logger().info(f'Could not transform to get the robot position: {ex}')
            self.map = True
            return

        """ plt.imshow(map)
        plt.savefig(f"output/map_{self.step}.jpeg", ) """
        np.save(f"output/map_{self.step}.npy", map)

        borders = self.get_borders(map, resolution, (robot_x, robot_y))
        """ plt.imshow(borders)
        plt.savefig(f"output/borders_{self.step}.jpeg", )
        plt.close('all')
        np.save(f"output/borders_{self.step}.npy", borders) """
        
        pois = self.get_pois(borders)
        """ plt.imshow(borders)
        for poi in pois:
            plt.scatter(*poi)
        plt.savefig(f"output/borders_poi_{self.step}.jpeg", )
        plt.close('all') """
        
        self.get_logger().info(f"POIs : {pois}")

        if len(pois) != 0:
            distances = [(poi[0] - robot_x)**2 + (poi[1] - robot_y)**2 for poi in pois] #euclidean norm mais sans sqrt car inutile
            closest_idx = np.argmin(distances)
            closest_poi = pois[closest_idx]
            self.get_logger().info(f'The poi selected is {closest_poi}')

            fig, axs = plt.subplots(1, 2, figsize=(12, 6))
            axs[0].imshow(map)
            axs[0].scatter(robot_x, robot_y, color='blue', s=20)
            axs[0].text(robot_x+1, robot_y+1, f"({robot_x}, {robot_y})", color='white', fontsize=8)
            axs[0].set_title("Map")

            axs[1].imshow(borders)
            axs[1].scatter(robot_x, robot_y, color='blue', s=20)
            for i, poi in enumerate(pois):
                axs[1].scatter(*poi, color='green' if i == closest_idx else 'red')
                axs[1].text(poi[0]+1, poi[1]+1, f"{i} ({distances[i]:.1f})", color='white', fontsize=8)
            axs[1].set_title("Borders and POIs")
            plt.savefig(f"output/map_et_borders_poi_{self.step}.jpeg")
            plt.close('all')

            goal_msg = NavigateToPose.Goal()
            goal_msg.pose = PoseStamped()
            
            goal_msg.pose.header.frame_id = 'map'
            goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        
            goal_msg.pose.pose.position.x = closest_poi[0] * resolution + x
            goal_msg.pose.pose.position.y = closest_poi[1] * resolution + y
            goal_msg.pose.pose.position.z = 0.0

            self.get_logger().info(f"waiting for server")
            self.nav_to_pose_client.wait_for_server()
            self.goal_handle = None
            self.get_logger().info(f"Sending navigation goal : {goal_msg.pose}")
            self.goal = self.nav_to_pose_client.send_goal_async(goal_msg) #, feedback_callback=self.feedback_callback)
            self.goal.add_done_callback(self.goal_response_callback)

            self.step += 1
        else:
            # Shutdown the node
            self.get_logger().info(f"No more navigation goal: shutdown")
            plt.imshow(map)
            plt.savefig(f"output/map_final.jpeg", )
            np.save(f"output/map_final.npy", map)
            self.explored_pub.publish(Empty())
            # TO DO: save la map dans le format de ros pour savoir relancer la task2 si il y a un souci
            """ if self.goal_handle is not None:
                self.get_logger().info(f"Canceling last goal since no more POI")
                self.goal_handle.cancel_goal_async() """
            self.nav_to_pose_client.destroy()
            self.sub.destroy()
            self.destroy_node()
            rclpy.shutdown()

    def goal_response_callback(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            self.map = True
            return
        self.get_logger().info('Goal accepted :)')

        self._get_result_future = self.goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        status = future.result().status

        if status == 3:
            self.get_logger().info("Goal reached successfully.")
        elif status == 4:
            self.get_logger().error("Goal aborted. Path planning or control failed.")
        elif status == 5:
            self.get_logger().warn("Goal was canceled.")
        else:
            self.get_logger().warn(f"Unexpected result status: {status}")

        self.map = True # Compute a new goal

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(f"Received feedback: {feedback}")

    def periodic_check_callback(self):
        if self.goal is None or not self.goal.done():
            return  # No goal sent yet or still being accepted

        self.get_logger().info(f"Allow to find a new POI {rclpy.time.Time()}")
        self.map = True
    
    """def rotate(self):
        twist = Twist()
        twist.angular.z = -1.90 # 1.57 radians = 90 degrees
        self.rotation_pub.publish(twist)
        #rospy.sleep(2*np.PI/twist.angular.z)
        twist.angular.z = 0
        self.rotation_pub.publish(twist)
        twist.linear.x = 0.2"""

def main(args=None):
    rclpy.init(args=args)
    map_discover = MapDiscover()
    rclpy.spin(map_discover)

    print("Destroy node")
    map_discover.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
