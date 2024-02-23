import rclpy
import numpy as np

from rclpy.node import Node
from geometry_msgs.msg import Pose


class RelPosePublisher(Node):

    def __init__(self):
        super().__init__('vector_publisher')
        self.publisher_ = self.create_publisher(Pose, 'rel_pose', 10)
        timer_period = 2.0
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.iteration = 0
    
    def timer_callback(self):
        # Formatting msg
        msg = Pose()
        angle = (self.iteration / 5) * (np.pi / 4)

        # Encoding position
        msg.position.x = 3.0 * np.cos(angle)
        msg.position.y = 3.0 * np.sin(angle)
        msg.position.z = 0.0

        # encoding orientation
        tmp = np.sqrt(3)/3 * np.sin(angle/2)
        msg.orientation.x = tmp
        msg.orientation.y = tmp
        msg.orientation.z = tmp
        msg.orientation.w = np.cos(angle/2)
        
        # Publishing
        self.publisher_.publish(msg)
        self.get_logger().info('Publishing new relative pose.')
        self.iteration = (self.iteration + 1) % 40

def main(args=None):
    rclpy.init(args=args)
    rel_pose_publisher = RelPosePublisher()
    rclpy.spin(rel_pose_publisher)

    rel_pose_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
