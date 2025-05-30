import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from tf2_ros import TransformException

import numpy as np
from enum import Enum

from map_explo import utils

class State(Enum):
    EXPLO = 1
    ARUCO = 2
    DELIVERY = 3

class GoalProvider(Node):

    def __init__(self):
        super().__init__('goal_provider')
        self.state = State.EXPLO.value

        # request: robot_x, robot_y
        # response PoseStamped : position du next goal
        self.goal_provider_srv = self.create_service(???, 'goal_provider', self.goal_provider_callback)

    # REsponsible of snding in the response the next goal (not intermeditae) to which the robot must go
    def goal_provider_callback(self, request, response):
        self.logger.info(f'In goal provider callback with request')
        if self.state == State.EXPLO.value:
            # Retrieve map information
            msg = request.map
            self.resolution = msg.info.resolution
            self.map = np.array(msg.data).reshape(msg.info.height, msg.info.width)
            self.x, self.y = msg.info.origin.position.x, msg.info.origin.position.y

            np.save(f"output/map_{self.step}.npy", self.map)

            borders = utils.get_borders(self.map, self.resolution, (robot_x, robot_y))
            pois = utils.get_pois(borders)
            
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
            else:
                # Shutdown the node
                self.get_logger().info(f"No more navigation goal: shutdown")
                plt.imshow(self.map)
                plt.savefig(f"output/map_final.jpeg", )
                np.save(f"output/map_final.npy", self.map)
                self.explored_pub.publish(Empty())
                #if self.goal_handle is not None:
                #    self.get_logger().info(f"Canceling last goal since no more POI")
                #    self.goal_handle.cancel_goal_async()
                self.nav_to_pose_client.destroy()
                self.sub.destroy()
                self.destroy_node()

        elif self.state == State.ARUCO.value:

        elif self.state == State.DELIVERY.value:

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

def main():
    rclpy.init()
    node = GoalProvider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()