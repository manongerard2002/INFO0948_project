import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

DEFAULT_PATH_LENGTH = 3

class FollowPath(Node):

    def __init__(self):
        super().__init__('follow_path')
        self.goal_provider_client = self.create_client(???, 'goal_provider')
        self.goal_provider_request = ???.Request()

    def send_goal_provider_request(self):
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

        future = self.cli.call_async(self.goal_provider_request)
        rclpy.spin_until_future_complete(self, future)
        return self.future.result() #return un poseStamped

def main():
    rclpy.init()
    node = FollowPath()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()