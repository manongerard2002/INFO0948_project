import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped, PoseArray
from std_msgs.msg import Int32MultiArray
from tf2_ros import TransformException

import numpy as np
import matplotlib.pyplot as plt

import cv2
from map_explo import utils

from skimage.morphology import medial_axis

from ros2_goal_interfaces.srv import GoalStamped

DEFAULT_X = 1000.0

# A tester: ajouter une gestion d'un nouveau aruco détecté lors d'une livraison: recalcul de l'ordre de la livraison pour ceux pas encore livré SI il s'agit d'un arucos qu'on devait livré, sinon osef
# AJOUTER TRUC D'ADRIEN: need to find real order of delivery

# verifier la logique en cas de FAIL

class GoalProvider(Node):

    def __init__(self):
        super().__init__('goal_provider')
        self.state = utils.State.EXPLO

        self.goal_provider_srv = self.create_service(GoalStamped, 'goal_provider', self.goal_provider_callback)

        self.map_sub = self.create_subscription(OccupancyGrid, 'map', self.update_map_callback, 10)
        self.delivery_client_id_sub = self.create_subscription(Int32MultiArray, "delivery_locations", self.delivery_locations_callback, 10)
        self.location_sub = self.create_subscription(PoseArray, "pizza_client_locations", self.location_callback, 10)

        self.step = 1

        self.map = None
        self.resolution = None
        self.x = None
        self.y = None

        self.all_arucos_detected = False
        self.aruco_path = None

        self.delivery_ids = None
        self.pizza_client_locations = None
        self.delivery_locations = []
        self.find_delivery_order = True
        self.not_delivered_ids = []
        self.delivered_ids = []

    # Faut gerer le fait que la map doit etre maj qu'a des moments spécifiques
    def update_map_callback(self, msg: OccupancyGrid):
        # Retrieve map information
        self.resolution = msg.info.resolution
        self.map = np.array(msg.data).reshape(msg.info.height, msg.info.width)
        self.x, self.y = msg.info.origin.position.x, msg.info.origin.position.y

    # Responsible of sending back the next goal (not intermediate) to which the robot must go
    def goal_provider_callback(self, request, response):
        self.get_logger().info(f'In goal provider callback with request = {request}')

        if self.map is None:
            self.get_logger().warning("Map not received yet, cannot provide goal.")
            response.state = utils.State.FAIL.value  # ?
            return response

        if self.state == utils.State.DELIVERY:
            if request.previous_goal_reached:
                id, _ = self.delivery_locations.pop(0)
                self.delivered_ids.append(id)
                self.not_delivered_ids.remove(id)
            if len(self.delivery_locations) != 0:
                self.get_logger().info("End of delivery :) ")
                # renvoyer fail
                response.state = utils.State.FAIL.value
            else:
                response.state = self.state.value
                self.get_delivery_goal(request, response)
            return response

        borders = utils.get_borders(self.map, self.resolution, (request.robot_x, request.robot_y))
        pois = utils.get_pois(borders)
        self.get_logger().info(f"POIs : {pois}")

        if len(pois) != 0:
            self.state = utils.State.EXPLO
            self.aruco_path = None
            response.state = self.state.value
            self.get_explo_goal(request, response, borders, pois)
        else:
            self.get_logger().info(f"No more POIs {self.step}")
            #plt.imshow(self.map)
            #plt.savefig(f"output/map_{self.step}.jpeg", )
            np.save(f"output/map_{self.step}.npy", self.map)

            self.get_logger().info(f"self.aruco_path= {self.aruco_path}")
            if self.aruco_path is not None or self.aruco_path != [] and request.previous_goal_reached:
                self.aruco_path.pop(0)
    
            if self.all_arucos_detected or self.aruco_path == []:
                self.state = utils.State.DELIVERY
                response.state = self.state.value
                self.get_delivery_goal(request, response)
            else:
                self.state = utils.State.ARUCO
                response.state = self.state.value
                self.get_aruco_goal(request, response)

        self.get_logger().info(f'Sending goal response: State:{response.state} - Position: x={response.pose.pose.position.x:.3f}, y={response.pose.pose.position.y:.3f}, z={response.pose.pose.position.z:.3f} - Orientation: x={response.pose.pose.orientation.x:.3f}, y={response.pose.pose.orientation.y:.3f}, z={response.pose.pose.orientation.z:.3f}, w={response.pose.pose.orientation.w:.3f}')

        return response

    def get_explo_goal(self, request, response, borders, pois):
        print("get_explo_goal")
        robot_x = request.robot_x
        robot_y = request.robot_y
        distances = [(poi[0] - robot_x)**2 + (poi[1] - robot_y)**2 for poi in pois] #euclidean norm mais sans sqrt car inutile
        closest_idx = np.argmin(distances)
        closest_poi = pois[closest_idx]
        self.get_logger().info(f'The poi selected is {closest_poi}')

        np.save(f"output/map_{self.step}.npy", self.map)
        """ _, axs = plt.subplots(1, 2, figsize=(12, 6))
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
        plt.close('all') """

        response.pose = utils.create_PoseStamped(self.get_clock().now().to_msg(), 'map', closest_poi[0] * self.resolution + self.x, closest_poi[1] * self.resolution + self.y, 0.0)

        return response

    # Possible que x et y soient inversés
    def get_aruco_goal(self, request, response):
        print("get_aruco_goal")
        if self.aruco_path is None:
            robot_pos = (request.robot_x, request.robot_y)
            filtered_map = utils.get_filtered_map(self.map, 0.05, robot_pos)

            skeleton = medial_axis(filtered_map)
            dead_ends = utils.find_skeleton_dead_end(skeleton)

            corners = np.flip(cv2.goodFeaturesToTrack(skeleton.astype(np.uint8), 50, 0.1, 10).reshape(-1, 2), axis=1)
            filtered_corners = utils.filter_nearest_points(corners, dead_ends, 3)

            graph, nodes, _ =  utils.get_graph_from_point(skeleton, filtered_corners)

            node_distance = [utils.euclidean_dist(robot_pos, node) for node in nodes]
            start_node = np.argmin(node_distance)
            path = utils.find_path(start_node, graph)
            
            self.aruco_path = [nodes[p] for p in path]
            print(f"self.aruco_path={self.aruco_path}")

        # verifier ce if, je crois qu'il est useless
        if len(self.aruco_path) != 0:
            response.pose = utils.create_PoseStamped(self.get_clock().now().to_msg(), 'map', float(self.aruco_path[0][0]) * self.resolution + self.x, float(self.aruco_path[0][1]) * self.resolution + self.y, 0.0)
        else:
            response.state = utils.State.FAIL.value
            self.get_logger().info("Fail request: aruco path empty")

        return response

    def update_delivery_locations(self):
            """ plt.imshow(self.map)
            for i, pose in enumerate(self.pizza_client_locations):
                if i != 0 and i != 5:
                    continue
                loc = ((pose.position.x - self.x) // self.resolution, (pose.position.y - self.y) // self.resolution)
                plt.scatter(*loc, color='green')
                plt.text(loc[0]+1, loc[1]+1, f"{i} ({loc[0]}, {loc[1]})", color='white', fontsize=8)
            plt.savefig(f"output/delivery.jpeg")
            plt.close('all') """

            # TO DO: need to find real order of delivery
            # Deliver to the clients identified
            if self.pizza_client_locations is None:
                self.delivery_locations = []
            else:
                self.delivery_locations = [(i, self.pizza_client_locations[i]) for i in self.not_delivered_ids if self.pizza_client_locations[i].position.x != DEFAULT_X]
    
    def get_delivery_goal(self, request, response):
        print("get_delivery_goal")
        if self.find_delivery_order:
            self.get_logger().info("Start delivery !")
            self.update_delivery_locations()
            self.find_delivery_order = False

        if len(self.delivery_locations) != 0:
            response.pose = PoseStamped()
            response.pose.header.frame_id = 'map'
            response.pose.header.stamp = self.get_clock().now().to_msg()
            response.pose = self.delivery_locations[0][1]

        return response

    def delivery_locations_callback(self, msg):
        if self.delivery_ids is None:
            self.delivery_ids = msg.data
            self.not_delivered_ids = msg.data
            self.get_logger().info(f'Delivery required for clients: {self.delivery_ids}')

    def location_callback(self, msg):
        if not self.all_arucos_detected:
            if all(pose.position.x != DEFAULT_X for pose in msg.poses):
                self.get_logger().info(f'All arucos detected!')
                self.all_arucos_detected = True
            old_locations = self.pizza_client_locations
            self.pizza_client_locations = msg.poses

            for id, (new_pose, old_pose) in enumerate(zip(old_locations, self.pizza_client_locations)):
                if id in self.not_delivered_ids and old_pose.position.x == DEFAULT_X and new_pose.position.x != DEFAULT_X:
                    self.update_delivery_locations()
                    break

def main():
    rclpy.init()
    node = GoalProvider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()