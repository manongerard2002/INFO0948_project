import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import Spin
from rclpy.duration import Duration
import math

class TestAction(Node):
    def __init__(self):
        super().__init__('test_action')

        # Create action client for rotate_angle
        self._action_client = ActionClient(self, Spin, 'spin')

        # Give time for action server to start
        self.timer = self.create_timer(1.0, self.send_rotation_goal)
        self.goal_sent = False

    def send_rotation_goal(self):
        if self.goal_sent:
            return  # Don't send multiple times
        self.goal_sent = True

        self.get_logger().info('Waiting for rotate_angle action server...')
        self._action_client.wait_for_server()

        goal_msg = Spin.Goal()
        goal_msg.target_yaw = math.radians(356)  # 360° in radians
        goal_msg.time_allowance = Duration(seconds=20).to_msg()

        self.get_logger().info('Sending 360° rotation goal...')
        send_goal_future = self._action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Rotation goal was rejected.')
            return

        self.get_logger().info('Rotation goal accepted.')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info('Rotation complete.')
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    map_discover = TestAction()
    rclpy.spin(map_discover)
    map_discover.destroy_node()
    #rclpy.shutdown()

if __name__ == '__main__':
    main()
