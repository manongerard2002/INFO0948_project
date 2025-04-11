import rclpy
import numpy as np

from rclpy.node import Node
# from geometry_msgs.msg import Pose, PoseStamped
from PIL import Image

from nav_msgs.msg import OccupancyGrid
import rclpy.time
import tf2_ros
import tf_transformations
import tf2_geometry_msgs
import math

import matplotlib.pyplot as plt

class MapDiscover(Node):
    def __init__(self):
        super().__init__('map_discover')
        
        self.sub = self.create_subscription(
            OccupancyGrid, 
            'map',
            self.update_map_callback,
            10)
        
        self.map = None
        
        # self.broadcaster = tf2_ros.TransformBroadcaster(self)
        # self.tf_buffer = tf2_ros.Buffer()
        # self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def update_map_callback(self, msg: OccupancyGrid):
        height, width = msg.info.height, msg.info.width
        map = np.array(msg.data).reshape(height, width)
        map[map == -1] = -50

        self.get_logger().info(f"---------------------------------------------------------------------------------------------------------------")
        self.get_logger().info(f"map: {map}")
        
        plt.imshow(map)
        plt.savefig("../../map.jpeg", )
        self.get_logger().info(f"saved image")
        self.get_logger().info(f"---------------------------------------------------------------------------------------------------------------")


def main(args=None):
    rclpy.init(args=args)
    map_discover = MapDiscover()
    rclpy.spin(map_discover)

    map_discover.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()