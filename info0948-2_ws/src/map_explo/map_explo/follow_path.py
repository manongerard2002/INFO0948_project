import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose, ComputePathToPose, Wait
from geometry_msgs.msg import Twist
from tf2_ros import TransformException

import tf2_ros

import numpy as np

from map_explo import utils
from ros2_goal_interfaces.srv import GoalStamped

DEFAULT_PATH_LENGTH = 4

# TODO: a comparer: les args de compute intermediate path
# TODO: wait 3 secondes a faire
# TODO: gestion des erreurs/canceled/... a faire
# TODO: TSP

class FollowPath(Node):

    def __init__(self):
        super().__init__('follow_path')
        self.map_sub = self.create_subscription(OccupancyGrid, 'map', self.update_map_callback, 10)
        self.compute_path_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.spin_publisher = self.create_publisher(Twist, 'cmd_vel', 10)
        self.wait_client = ActionClient(self, Wait, 'wait')

        self.goal_provider_client = self.create_client(GoalStamped, 'goal_provider')
        self.goal_provider_request = GoalStamped.Request()

        timer_period = 1  # seconds
        self.goal_requested = True
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.previous_goal_reached = False # a verifier dans le code
        self.result = None

        self.map_requested = True
        self.map = None
        self.resolution = None
        self.x = None
        self.y = None

        self.angular_speed = 0.8 # A REMETTRE TOD0 0.35 # rad/s

        self.path_length = DEFAULT_PATH_LENGTH #m

    def update_map_callback(self, msg: OccupancyGrid):
        if not self.map_requested:
            return
        self.get_logger().info(f'Updating map')

        self.map_requested = False
        # Retrieve map information
        self.resolution = msg.info.resolution
        self.map = np.array(msg.data).reshape(msg.info.height, msg.info.width)
        self.x, self.y = msg.info.origin.position.x, msg.info.origin.position.y

    def timer_callback(self):
        if self.map is not None and self.goal_requested:
            self.goal_request()

    def goal_request(self):
        self.get_logger().info(f'goal request')
        self.goal_requested = False

        # Get robot position
        try:
            transform = self.tf_buffer.lookup_transform(
                'map',
                'base_link', # a voir lequel mettre
                rclpy.time.Time())
            robot_x, robot_y = transform.transform.translation.x, transform.transform.translation.y
        except TransformException as ex:
            self.get_logger().info(f'Could not transform to get the robot position: {ex}')
            self.map_requested = True
            self.goal_requested = True
            return

        #TO DO: envoyer vrai pos du robot
        self.goal_provider_request.robot_x = robot_x
        self.goal_provider_request.robot_y = robot_y
        self.goal_provider_request.previous_goal_reached = self.previous_goal_reached
        self.get_logger().info(f'requesting a goal: robot position: {robot_x}, {robot_y} and prev goal reached={self.previous_goal_reached}')
        self.goal_provider_client.wait_for_service()
        future = self.goal_provider_client.call_async(self.goal_provider_request)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        self.result = future.result()
        self.get_logger().info(f'got a result: State:{self.result.state} - Position: x={self.result.pose.pose.position.x:.1f}, y={self.result.pose.pose.position.y:.1f}, z={self.result.pose.pose.position.z:.1f} - Orientation: x={self.result.pose.pose.orientation.x:.1f}, y={self.result.pose.pose.orientation.y:.1f}, z={self.result.pose.pose.orientation.z:.1f}, w={self.result.pose.pose.orientation.w:.1f}')

        if self.result.state == utils.State.FAIL.value:
            self.get_logger().info('Received result with state FAIL')
            # self.previous_goal_reached = False # a voir
            self.map_requested = True
            self.goal_requested = True
            return
        else:
            if self.result.state == utils.State.EXPLO.value or self.result.state == utils.State.ARUCO.value:
                # SPIN: voir si c'est a faire aussi aux pts intermediaires ?
                # et si ca se fait ici ou apres le goal
                twist = Twist()
                twist.linear.x = 0.0
                twist.angular.z = self.angular_speed

                angle = 2 * 3.14159  # ~360 degrees in radians
                duration = angle / self.angular_speed

                self.get_logger().info("Starting rotation")
                start_time = self.get_clock().now().seconds_nanoseconds()[0]

                while rclpy.ok():
                    now = self.get_clock().now().seconds_nanoseconds()[0]
                    if now - start_time >= duration:
                        break
                    self.spin_publisher.publish(twist)
                    #time.sleep(0.1)

                twist.angular.z = 0.0
                self.spin_publisher.publish(twist)
                self.get_logger().info("Rotation complete")

            # Get path
            goal_msg = ComputePathToPose.Goal()
            goal_msg.goal = self.result.pose
            goal_msg.use_start = False

            self.compute_path_client.wait_for_server()
            self.get_logger().info(f'Sending path goal: Position: x={goal_msg.goal.pose.position.x:.1f}, y={goal_msg.goal.pose.position.y:.1f}, z={goal_msg.goal.pose.position.z:.1f} - Orientation: x={goal_msg.goal.pose.orientation.x:.1f}, y={goal_msg.goal.pose.orientation.y:.1f}, z={goal_msg.goal.pose.orientation.z:.1f}, w={goal_msg.goal.pose.orientation.w:.1f}')

            goal = self.compute_path_client.send_goal_async(goal_msg)
            goal.add_done_callback(self.path_response_callback)
        
    def path_response_callback(self, future):
        path_handle = future.result()
        #TO DO: deal with this
        if not path_handle.accepted:
            self.get_logger().info('Path rejected :(')
            self.goal_requested = True
            self.map_requested = True
            return

        self._get_result_future = path_handle.get_result_async()
        self._get_result_future.add_done_callback(self.path_result_callback)
        
    def path_result_callback(self, future):
        result = future.result().result
        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Path creation successful.')
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().warn('Path was aborted.')
            self.previous_goal_reached = False
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn('Path was canceled.')
            self.previous_goal_reached = False
        else:
            self.get_logger().warn(f'Unexpected result status: {status}')
            self.previous_goal_reached = False
        
        # previosu foal reached va etre réécrit, donc il faut bie stopper en cas de probleme ici
        
        # ici si ca a aborted/canceled/... est-ce que ca n'a pas de sens de quand même tenter? ca bloquera aussi ?

        path = result

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self.result.pose
        if path is not None:
            path = path.path
            path_points = utils.compute_intermediate_path(self.map, self.x, self.y, self.resolution, path, 1000, False) #, self.path_length)
            
            if path_points is not None:
                self.get_logger().info(f'path_points : {path_points}')
                goal_msg.pose.pose.position.x = path_points[0].pose.position.x
                goal_msg.pose.pose.position.y = path_points[0].pose.position.y
                if len(path_points) == 1:
                    self.previous_goal_reached = True
                else:
                    self.previous_goal_reached = False
        else:
            self.get_logger().info(f'No path => using final goal') # est-ce que ca a du sens de quand même faire qqch
            self.previous_goal_reached = True # ?
        self.get_logger().info(f"value of map on the goal: {self.map[int((goal_msg.pose.pose.position.y - self.y) // self.resolution), int((goal_msg.pose.pose.position.x - self.x) // self.resolution)]}")

        self.nav_to_pose_client.wait_for_server()
        self.goal_handle = None
        self.get_logger().info(f'Sending navigation goal : Position: x={goal_msg.pose.pose.position.x:.1f}, y={goal_msg.pose.pose.position.y:.1f}, z={goal_msg.pose.pose.position.z:.1f} - Orientation: x={goal_msg.pose.pose.orientation.x:.1f}, y={goal_msg.pose.pose.orientation.y:.1f}, z={goal_msg.pose.pose.orientation.z:.1f}, w={goal_msg.pose.pose.orientation.w:.1f}')
        self.goal = self.nav_to_pose_client.send_goal_async(goal_msg)
        self.goal.add_done_callback(self.navigate_response_callback)

    def navigate_response_callback(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            self.previous_goal_reached = False
            self.map_requested = True
            self.goal_requested = True
            return

        self._get_result_future = self.goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.navigate_result_callback)

    # TO DO: revoir si la logique est tjrs ok
    def navigate_result_callback(self, future):
        #result = future.result().result
        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Goal reached successfully.')
            if self.path_length != DEFAULT_PATH_LENGTH:
                self.path_length = DEFAULT_PATH_LENGTH
        elif status == GoalStatus.STATUS_ABORTED:
            self.get_logger().error('Goal aborted. Path planning or control failed.')
            self.previous_goal_reached = False
            self.path_length /= 2
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().warn('Goal was canceled.')
            self.previous_goal_reached = False
            self.path_length /= 2
        else:
            self.get_logger().warn(f'Unexpected result status: {status}')
            self.previous_goal_reached = False
            self.path_length /= 2
        
        # Ici ca n'a pas de sens de wait si il y a une une erreur

        self.map_requested = True

        if self.result.state == utils.State.DELIVERY.value and self.previous_goal_reached:
            # ici mettre un vrai wait ction client
            # wait 3secondes
            """ start_time = self.get_clock().now().seconds_nanoseconds()[0]
            while rclpy.ok():
                now = self.get_clock().now().seconds_nanoseconds()[0]
                if now - start_time >= 3:
                    break """
            self.get_logger().info("Waiting for 3 seconds")
            goal_msg = Wait.Goal()
            goal_msg.time.sec = 3 #seconds
            self.send_goal_future = self.wait_client.send_goal_async(goal_msg)
            self.send_goal_future.add_done_callback(self.wait_callback)
        else:
            self.goal_requested = True
        
    def wait_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Wait was rejected.')
            self.goal_requested = True
            return
        self.get_logger().info('Wait accepted.')
        
        # Get notified when the goal is done
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.wait_result_callback)

    def wait_result_callback(self, future):
        self.get_logger().info('Wait finished.')
        self.goal_requested = True

def main():
    rclpy.init()
    node = FollowPath()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()