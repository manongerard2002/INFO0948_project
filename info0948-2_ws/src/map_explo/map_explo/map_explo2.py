# This is a modular ROS2 node refactor of your monolithic MapDiscover node.
# It splits functionality into 5 nodes. All node code is included in this file for convenience,
# but each node would typically reside in its own file/module.

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Bool
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Point, PoseStamped
import numpy as np
import math
import tf2_ros
import matplotlib.pyplot as plt
from nav2_msgs.action import Spin, ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from action_msgs.msg import GoalStatus
from map_explo import utils

DEFAULT_PATH_LENGTH = 3

# Node 1: Map Handler
class MapHandler(Node):
    def __init__(self):
        super().__init__('map_handler')
        self.sub = self.create_subscription(OccupancyGrid, 'map', self.map_callback, 10)
        self.map_pub = self.create_publisher(Bool, 'map_ready', 10)
        self.map = None

    def map_callback(self, msg):
        self.map = msg
        self.get_logger().info('Map received and saved.')
        self.map_pub.publish(Bool(data=True))
        np.save("/tmp/current_map.npy", np.array(msg.data).reshape(msg.info.height, msg.info.width))

# Node 2: Rotation Controller
class RotationController(Node):
    def __init__(self):
        super().__init__('rotation_controller')
        self.client = ActionClient(self, Spin, 'spin')
        self.trigger_sub = self.create_subscription(Bool, 'map_ready', self.trigger_rotation, 10)
        self.done_pub = self.create_publisher(Bool, 'rotation_done', 10)

    def trigger_rotation(self, msg):
        if msg.data:
            self.client.wait_for_server()
            goal = Spin.Goal()
            goal.target_yaw = math.radians(360)
            goal.time_allowance = Duration(seconds=20).to_msg()
            self.client.send_goal_async(goal).add_done_callback(self.rotation_response)

    def rotation_response(self, future):
        result = future.result().get_result_async()
        result.add_done_callback(lambda _: self.done_pub.publish(Bool(data=True)))

# Node 3: POI Finder
class POIFinder(Node):
    def __init__(self):
        super().__init__('poi_finder')
        self.sub = self.create_subscription(Bool, 'rotation_done', self.process_map, 10)
        self.pub = self.create_publisher(Point, 'closest_poi', 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def process_map(self, msg):
        if not msg.data:
            return

        map_data = np.load("/tmp/current_map.npy")
        transform = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        robot_x = int((transform.transform.translation.x + 10) // 0.05)
        robot_y = int((transform.transform.translation.y + 10) // 0.05)

        borders = utils.get_borders(map_data, 0.05, (robot_x, robot_y))
        pois = utils.get_pois(borders)

        if not pois:
            return

        distances = [(p[0]-robot_x)**2 + (p[1]-robot_y)**2 for p in pois]
        idx = np.argmin(distances)
        poi = pois[idx]

        pt = Point(x=poi[0] * 0.05 - 10, y=poi[1] * 0.05 - 10, z=0.0)
        self.pub.publish(pt)

# Node 4: Path Planner
class PathPlanner(Node):
    def __init__(self):
        super().__init__('path_planner')
        self.sub = self.create_subscription(Point, 'closest_poi', self.handle_poi, 10)
        self.pub = self.create_publisher(PoseStamped, 'refined_goal', 10)
        self.client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')

    def handle_poi(self, poi):
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = 'map'
        goal.goal.pose.position = poi
        goal.goal.pose.orientation.w = 1.0
        goal.use_start = False

        self.client.wait_for_server()
        self.client.send_goal_async(goal).add_done_callback(self.path_callback)

    def path_callback(self, future):
        result = future.result().get_result_async()
        result.add_done_callback(lambda f: self.pub.publish(f.result().result.path.poses[0]))

# Node 5: Navigation Controller
class Navigator(Node):
    def __init__(self):
        super().__init__('navigator')
        self.sub = self.create_subscription(PoseStamped, 'refined_goal', self.navigate_to_goal, 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.explored_pub = self.create_publisher(Empty, 'explored', 10)

    def navigate_to_goal(self, pose):
        goal = NavigateToPose.Goal()
        goal.pose = pose

        self.client.wait_for_server()
        self.client.send_goal_async(goal).add_done_callback(self.goal_response)

    def goal_response(self, future):
        result = future.result().get_result_async()
        result.add_done_callback(self.check_result)

    def check_result(self, future):
        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Navigation succeeded.')
        else:
            self.get_logger().warn('Navigation failed.')

        self.explored_pub.publish(Empty())

# Launcher (for testing multiple nodes together in one process)
def main(args=None):
    rclpy.init(args=args)
    nodes = [MapHandler(), RotationController(), POIFinder(), PathPlanner(), Navigator()]
    for node in nodes:
        rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
