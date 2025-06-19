import rclpy
import yaml
import os

from rclpy.node import Node

from std_msgs.msg import Int32MultiArray, MultiArrayDimension


class PizzaClientPublisher(Node):

    def __init__(self):
        super().__init__('pizza_client_publisher')
        
        # Read the aruco IDs to visit from yaml file
        self.msg = Int32MultiArray()
        
        with open('/home/laptop01/group10/info0948-introduction-to-intelligent-robotics/info0948-2_ws/src/exam_info0948/exam_info0948/pizza_clients.yaml', 'r') as file:
            self.msg.data = yaml.safe_load(file)['IDs']
            self.msg.layout.data_offset = 0
            self.msg.layout.dim = [MultiArrayDimension()]
            self.msg.layout.dim[0].label = "pizza_cleint_ids"
            self.msg.layout.dim[0].size = len(self.msg.data)
            self.msg.layout.dim[0].stride = 0

        # Create publisher
        self.publisher_ = self.create_publisher(Int32MultiArray, 'delivery_locations', 10)
        timer_period = 1  # seconds
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.i = 0

    def timer_callback(self):
        self.publisher_.publish(self.msg)


def main(args=None):
    rclpy.init(args=args)
    pizza_client_publisher = PizzaClientPublisher()
    rclpy.spin(pizza_client_publisher)
    pizza_client_publisher.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
