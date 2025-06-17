import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool
import time

class SlowTwist(Node):
    def __init__(self):
        super().__init__('twist_publisher')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        
        self.ang_velocity = 0.5 # rad/s

    def trigger_callback(self, msg: Bool):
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
            self.publisher.publish(twist)
            #time.sleep(0.1)

        twist.angular.z = 0.0
        self.publisher.publish(twist)
        self.get_logger().info("Rotation complete")

def main(args=None):
    rclpy.init(args=args)
    node = SlowTwist()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down...')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
