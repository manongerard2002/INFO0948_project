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

# TODO: DEBUG DECOUVERTE ARUCO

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

        self.requested_delivery_ids = None
        self.detected_delivery_locations = None
        self.should_compute_delivery_location = True
        
        self.delivery_locations_order = None
        self.delivered_ids = []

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
            response.state = utils.State.FAIL.value
            return response
        self.get_logger().info(f'real robot pos = {utils.pos_real_to_matrix((request.robot_x, request.robot_y), self.x, self.y, self.resolution)}')

        if self.state == utils.State.DELIVERY:
            self.get_delivery_goal(request, response) 
            return response

        robot_x, robot_y = utils.pos_real_to_matrix((request.robot_x, request.robot_y), self.x, self.y, self.resolution)
        borders = utils.get_borders(self.map, self.resolution, (robot_x, robot_y))
        pois = utils.get_pois(borders)
        self.get_logger().info(f"POIs : {pois}")

        if len(pois) != 0:
            self.state = utils.State.EXPLO
            self.aruco_path = None
            response.state = self.state.value
            self.get_explo_goal(request, response, borders, pois)
        else:
            self.get_logger().info(f"No more POIs {self.step}")
            plt.imshow(self.map)
            plt.savefig(f"output/map_{self.step}.jpeg", )
            np.save(f"output/map_{self.step}.npy", self.map)
            self.step += 1

            self.get_logger().info(f"self.aruco_path= {self.aruco_path}")
            if self.aruco_path is not None and self.aruco_path != [] and request.previous_goal_reached:
                self.aruco_path.pop(0)
    
            if self.all_arucos_detected or self.aruco_path == []:
                self.state = utils.State.DELIVERY
                response.state = self.state.value
                self.get_delivery_goal(request, response)
            else:
                self.state = utils.State.ARUCO
                response.state = self.state.value
                self.get_aruco_goal(request, response)

        self.get_logger().info(f'Sending goal response: State:{response.state} - Position: x={response.pose.pose.position.x:.1f}, y={response.pose.pose.position.y:.1f}, z={response.pose.pose.position.z:.1f} - Orientation: x={response.pose.pose.orientation.x:.1f}, y={response.pose.pose.orientation.y:.1f}, z={response.pose.pose.orientation.z:.1f}, w={response.pose.pose.orientation.w:.1f}')

        return response

    def get_explo_goal(self, request, response, borders, pois):
        self.get_logger().info("get_explo_goal")
        robot_x = request.robot_x
        robot_y = request.robot_y
        robot_x, robot_y = utils.pos_real_to_matrix((robot_x, robot_y), self.x, self.y, self.resolution)
        
        distances = [(poi[0] - robot_x)**2 + (poi[1] - robot_y)**2 for poi in pois] #euclidean norm mais sans sqrt car inutile
        closest_idx = np.argmin(distances)
        closest_poi = pois[closest_idx]
        self.get_logger().info(f'The poi selected is {closest_poi}')

        np.save(f"output/map_{self.step}.npy", self.map)
        _, axs = plt.subplots(1, 2, figsize=(12, 6))
        axs[0].imshow(self.map)
        axs[0].scatter(robot_x, robot_y, color='blue', s=20)
        for i, poi in enumerate(pois):
            axs[0].scatter(*poi, color='green' if i == closest_idx else 'red')
            axs[0].text(poi[0]+1, poi[1]+1, f"{i} ({poi[0]:.1f}, {poi[1]:.1f}) {distances[i]:.0f}", color='white', fontsize=8)
        axs[0].text(robot_x+1, robot_y+1, f"({robot_x}, {robot_y})", color='white', fontsize=8)
        axs[0].set_title("Map")

        axs[1].imshow(borders)
        axs[1].scatter(robot_x, robot_y, color='blue', s=20)
        for i, poi in enumerate(pois):
            axs[1].scatter(*poi, color='green' if i == closest_idx else 'red')
            axs[1].text(poi[0]+1, poi[1]+1, f"{i} ({poi[0]:.1f}, {poi[1]:.1f}) {distances[i]:.0f}", color='white', fontsize=8)
        axs[1].set_title("Borders and POIs")
        plt.savefig(f"output/map_et_borders_poi_{self.step}.jpeg")
        plt.close('all')
        
        self.step += 1

        response.pose = utils.create_PoseStamped(self.get_clock().now().to_msg(), 'map', *utils.pos_matrix_to_real(closest_poi, self.x, self.y, self.resolution), 0.0)

        return response

    # Possible que x et y soient inversés
    def get_aruco_goal(self, request, response):
        self.get_logger().info("get_aruco_goal")
        if self.aruco_path is None:
            # To avoid issue due to map update during the dxecution of this function
            map = np.copy(self.map)
            x = self.x
            y = self.y
            res = self.resolution

            robot_pos = utils.pos_real_to_matrix((request.robot_x, request.robot_y), x, y, res)
            self.get_logger().info(f"x={x}, y={y}, robot_pos={robot_pos}")
            filtered_map = utils.get_filtered_map(map, 0.05, (robot_pos[0], robot_pos[1]))

            skeleton = medial_axis(filtered_map)
            dead_ends = utils.find_skeleton_dead_end(skeleton)

            corners = np.flip(cv2.goodFeaturesToTrack(skeleton.astype(np.uint8), 50, 0.1, 10).reshape(-1, 2), axis=1)
            filtered_corners = utils.filter_nearest_points(corners, dead_ends, 3)

            graph, nodes, edges =  utils.get_graph_from_point(skeleton, filtered_corners)

            node_distance = [utils.euclidean_dist(np.flip(robot_pos), node) for node in nodes]
            start_node = np.argmin(node_distance)
            self.get_logger().info(f"start_node")
            path = utils.find_path(start_node, graph)
            self.get_logger().info(f"path={path}")
            
            self.aruco_path = [utils.pos_matrix_to_real((nodes[p][1], nodes[p][0]), x, y, res) for p in path]
            self.get_logger().info(f"self.aruco_path={self.aruco_path}")

            fig, ax = plt.subplots(figsize=(6,6))
            for idx1, idx2 in edges:
                p1 = nodes[idx1]
                p2 = nodes[idx2]
                ax.plot([p1[1], p2[1]], [p1[0], p2[0]], c="tab:blue", linewidth=3)
            ax.scatter(robot_pos[0], robot_pos[1], color='blue', s=20)
            utils.plot_skeleton_with_points(~filtered_map, np.zeros_like(skeleton), nodes, ax=ax)
            plt.axis('off')
            plt.tight_layout()
            plt.savefig(f"output/graph_aruco_{self.step}.jpeg", dpi=200, bbox_inches='tight')
            plt.close('all')

            """ fig, ax = plt.subplots(figsize=(6,6))
            for i in range(len(path) - 1):
                idx1, idx2 = path[i], path[i+1]
                p1, p2 = nodes[idx1], nodes[idx2]
                dy, dx = p2 - p1
                self.get_logger().info(f"-- {np.flip(p1)}   {dx}   {dy}")
                ax.arrow(*np.flip(p1), dx, dy, color='tab:blue', linewidth=2, head_width=2, zorder=5, length_includes_head=True)
            ax.scatter(robot_pos[0], robot_pos[1], color='blue', s=20)
            utils.plot_skeleton_with_points(~filtered_map, np.zeros_like(skeleton), nodes, ax=ax)
            plt.axis('off')
            plt.tight_layout()
            plt.savefig(f"output/graph_aruco_v2_{self.step}.jpeg", dpi=200, bbox_inches='tight')
            plt.close('all') """

            fig, ax = plt.subplots(figsize=(6,6))
            plt.imshow(map)
            robot_x, robot_y = robot_pos
            for i in range(len(self.aruco_path) - 1):
                pos1 = utils.pos_real_to_matrix(self.aruco_path[i], x, y, res)
                pos2 = utils.pos_real_to_matrix(self.aruco_path[i+1], x, y, res)
                plt.scatter(*pos1, color='red')
                plt.text(pos1[0]+1, pos1[1]+1, f"{i} ({pos1[0]:.1f}, {pos1[1]:.1f})", color='white', fontsize=8)
                dx = pos2[0] - pos1[0]
                dy = pos2[1] - pos1[1]
                ax.arrow(*pos1, dx, dy, color='tab:blue', linewidth=2, head_width=2, zorder=5, length_includes_head=True)
            pos1 = utils.pos_real_to_matrix(self.aruco_path[-1], x, y, res)
            plt.scatter(*pos1, color='red')
            plt.text(pos1[0]+1, pos1[1]+1, f"{len(self.aruco_path)} ({pos1[0]:.1f}, {pos1[1]:.1f})", color='white', fontsize=8)
            plt.scatter(*robot_pos, color='blue', s=20)
            plt.text(robot_x+1, robot_y+1, f"({robot_x:.1f}, {robot_y:.1f})", color='white', fontsize=8)
            plt.savefig(f"output/map_aruco_left_{len(self.aruco_path)}_{self.step}.jpeg")
            plt.close('all')

        # verifier ce if, je crois qu'il est useless
        if len(self.aruco_path) != 0:
            response.pose = utils.create_PoseStamped(self.get_clock().now().to_msg(), 'map', *self.aruco_path[0], 0.0)

            map = np.copy(self.map)
            x = self.x
            y = self.y
            res = self.resolution
            fig, ax = plt.subplots(figsize=(6,6))
            plt.imshow(map)
            robot_pos = utils.pos_real_to_matrix((request.robot_x, request.robot_y), x, y, res)
            robot_x, robot_y = robot_pos
            for i in range(len(self.aruco_path) - 1):
                pos1 = utils.pos_real_to_matrix(self.aruco_path[i], x, y, res)
                pos2 = utils.pos_real_to_matrix(self.aruco_path[i+1], x, y, res)
                plt.scatter(*pos1, color='red')
                plt.text(pos1[0]+1, pos1[1]+1, f"{i} ({pos1[0]:.1f}, {pos1[1]:.1f})", color='white', fontsize=8)
                dx = pos2[0] - pos1[0]
                dy = pos2[1] - pos1[1]
                ax.arrow(*pos1, dx, dy, color='tab:blue', linewidth=2, head_width=2, zorder=5, length_includes_head=True)
            pos1 = utils.pos_real_to_matrix(self.aruco_path[-1], x, y, res)
            plt.scatter(*pos1, color='red')
            plt.text(pos1[0]+1, pos1[1]+1, f"{len(self.aruco_path)} ({pos1[0]:.1f}, {pos1[1]:.1f})", color='white', fontsize=8)
            plt.scatter(*robot_pos, color='blue', s=20)
            plt.text(robot_x+1, robot_y+1, f"({robot_x:.1f}, {robot_y:.1f})", color='white', fontsize=8)
            plt.savefig(f"output/map_aruco_left_{len(self.aruco_path)}_{self.step}.jpeg")
            plt.close('all')
        else:
            response.state = utils.State.FAIL.value
            self.get_logger().info("Fail request: aruco path empty")

        return response

    def update_delivery_locations(self, robot_pos):
        self.get_logger().info(f"self.requested_delivery_ids={self.requested_delivery_ids} self.detected_delivery_locations={self.detected_delivery_locations}")
        if self.requested_delivery_ids is None or self.detected_delivery_locations is None:
            self.get_logger().info("in update: return as no req ids or no detected deliv loc")
            return

        self.should_compute_delivery_location = False
        
        # To avoid issue due to map update during the dxecution of this function
        map = np.copy(self.map)
        x = self.x
        y = self.y
        res = self.resolution

        target_delivery_ids = [aruco_id for aruco_id in self.requested_delivery_ids 
                                    if aruco_id not in self.delivered_ids
                                    and self.detected_delivery_locations[aruco_id].position.x != DEFAULT_X]
        self.get_logger().info(f"target_delivery_ids={target_delivery_ids}")
        
        target_delivery_real_location = [robot_pos] + [(self.detected_delivery_locations[aruco_id].position.y,
                                            self.detected_delivery_locations[aruco_id].position.x) 
                                            for aruco_id in target_delivery_ids]
        self.get_logger().info(f"target_delivery_real_location={target_delivery_real_location}")

        target_delivery_location = [utils.pos_real_to_matrix(pos, y, x, res) for pos in target_delivery_real_location]
        self.get_logger().info(f"target_delivery_location={target_delivery_location}")
        self.get_logger().info(f"{map.shape}")

        plt.imshow(map)
        for i, pose in enumerate(target_delivery_location):
            id = target_delivery_ids[i - 1] if i >= 1 else -1
            self.get_logger().info(f"^^^^ {pose[1]}, {pose[0]}, {id}")
            self.get_logger().info("----------")
            plt.scatter(pose[1], pose[0], color='blue' if id == -1 else 'green')
            plt.text(pose[1]+1, pose[0]+1, f"{id} ({pose[1]:.1f}, {pose[0]:.1f})", color='white', fontsize=8)
        plt.savefig(f"output/delivery_v2.jpeg")
        plt.close('all')

        graph, nodes, edges, _ = utils.get_graph_from_aruco(map < 50, np.array(target_delivery_location))
        spanning_tree = utils.graph_to_spanning_tree_bfs(graph, 0)
        path = utils.find_path(0, spanning_tree)
        self.get_logger().info(f"path={path}")

        """ fig, ax = plt.subplots(figsize=(6,6))
        ax = utils.plot_skeleton_with_points(map<50, np.zeros_like(map), nodes, [nodes[0]], ax)
        for i in range(len(path) - 1):
            idx1, idx2 = path[i], path[i+1]
            p1, p2 = nodes[idx1], nodes[idx2]
            dy, dx = p2 - p1
            self.get_logger().info(f"-- {np.flip(p1)}   {dx}   {dy}")
            self.get_logger().info("----------")
            ax.arrow(*np.flip(p1), dx, dy, color='tab:blue', linewidth=2, head_width=2, zorder=5, length_includes_head=True)
        plt.axis('off')
        plt.tight_layout()
        plt.savefig(f"output/graph_delivery_orig_{self.step}.jpeg", dpi=200, bbox_inches='tight')
        plt.close('all') """

        fig, ax = plt.subplots(figsize=(6,6))
        for idx1, idx2 in edges:
            p1 = nodes[idx1]
            p2 = nodes[idx2]
            ax.plot([p1[1], p2[1]], [p1[0], p2[0]], c="tab:blue", linewidth=3)
        #ax.scatter(robot_pos[0], robot_pos[1], color='blue', s=20)
        utils.plot_skeleton_with_points(map<50, np.zeros_like(map), nodes, [nodes[0]], ax)
        plt.axis('off')
        plt.tight_layout()
        plt.savefig(f"output/graph_delivery_{self.step}.jpeg", dpi=200, bbox_inches='tight')
        plt.close('all')

        fig, ax = plt.subplots(figsize=(6,6))
        plt.imshow(map)
        plt.scatter(*robot_pos, color='blue', s=20)
        for i in range(len(path) - 1):
            idx1, idx2 = path[i], path[i+1]
            p1, p2 = np.flip(nodes[idx1]), np.flip(nodes[idx2])
            dy, dx = p2 - p1
            plt.scatter(*p1, color='red')
            plt.text(p1[0]+1, p1[1]+1, f"{i} ({p1[0]:.1f}, {p1[1]:.1f})", color='white', fontsize=8)
            dx = p2[0] - p1[0]
            dy = p2[1] - p1[1]
            self.get_logger().info(f"!! {p1}   {dx}   {dy}")
            self.get_logger().info("----------")
            ax.arrow(*p1, dx, dy, color='tab:blue', linewidth=2, head_width=2, zorder=5, length_includes_head=True)
        p1 = np.flip(nodes[path[-1]])
        plt.scatter(*p1, color='red')
        plt.text(p1[0]+1, p1[1]+1, f"{len(path)} ({p1[0]:.1f}, {p1[1]:.1f})", color='white', fontsize=8)
        #plt.text(robot_x+1, robot_y+1, f"({robot_x:.1f}, {robot_y:.1f})", color='white', fontsize=8)
        plt.savefig(f"output/map_delivery_{self.step}.jpeg")
        plt.close('all')

        self.delivery_locations_order = []
        for idx in path[1:]:
            target_id = target_delivery_ids[idx-1]
            self.delivery_locations_order.append((target_id, self.detected_delivery_locations[target_id]))
                
    def get_delivery_goal(self, request, response):
        if request.previous_goal_reached and self.delivery_locations_order is not None and len(self.delivery_locations_order) != 0:
            id, _ = self.delivery_locations_order.pop(0)
            self.delivered_ids.append(id)

        self.get_logger().info("get_delivery_goal")
        if self.delivery_locations_order is None or self.should_compute_delivery_location is True:
            self.get_logger().info("Start delivery or recomputing delivery!")

            robot_pos = (request.robot_y, request.robot_x)
            self.update_delivery_locations(robot_pos)
            self.get_logger().info(f"self.delivery_locations_order={self.delivery_locations_order}")

        if self.delivery_locations_order is not None and len(self.delivery_locations_order) != 0:
            self.get_logger().info(f"going to delivery client {self.delivery_locations_order[0][0]}")
            response.state = self.state.value
            response.pose = PoseStamped()
            response.pose.pose = self.delivery_locations_order[0][1]
            response.pose.header.frame_id = 'map'
            response.pose.header.stamp = self.get_clock().now().to_msg()

            fig, ax = plt.subplots(figsize=(6,6))
            plt.imshow(self.map)
            robot_pos = (request.robot_y, request.robot_x)
            plt.scatter(*robot_pos, color='blue', s=20)
            for i in range(len(self.delivery_locations_order) - 1):
                p1 = utils.pos_real_to_matrix((self.delivery_locations_order[i][1].position.x, self.delivery_locations_order[i][1].position.y), self.x, self.y, self.resolution)
                p2 = utils.pos_real_to_matrix((self.delivery_locations_order[i+1][1].position.x, self.delivery_locations_order[i+1][1].position.y), self.x, self.y, self.resolution)
                plt.scatter(*p1, color='red')
                plt.text(p1[0]+1, p1[1]+1, f"({p1[0]:.1f}, {p1[1]:.1f})", color='white', fontsize=8)
                dx = p2[0] - p1[0]
                dy = p2[1] - p1[1]
                ax.arrow(*p1, dx, dy, color='tab:blue', linewidth=2, head_width=2, zorder=5, length_includes_head=True)
            p1 = utils.pos_real_to_matrix((self.delivery_locations_order[-1][1].position.x, self.delivery_locations_order[-1][1].position.y), self.x, self.y, self.resolution)
            plt.scatter(*p1, color='red')
            plt.text(p1[0]+1, p1[1]+1, f"{len(self.delivery_locations_order)} ({p1[0]:.1f}, {p1[1]:.1f})", color='white', fontsize=8)
            #plt.text(robot_x+1, robot_y+1, f"({robot_x:.1f}, {robot_y:.1f})", color='white', fontsize=8)
            plt.savefig(f"output/map_delivery_left_{len(self.delivery_locations_order)}_{self.step}.jpeg")
            plt.close('all')

        else:
            # renvoyer fail
            if self.delivery_locations_order is not None and len(self.delivery_locations_order) == 0:
                self.get_logger().info("End of delivery :)")
            response.state = utils.State.FAIL.value

        return response

    def delivery_locations_callback(self, msg):
        if self.requested_delivery_ids is None:
            self.should_compute_delivery_location = True
            self.requested_delivery_ids = msg.data
            self.not_delivered_ids = msg.data
            self.get_logger().info(f'Delivery required for clients: {self.requested_delivery_ids}')

    def location_callback(self, msg):
        if self.all_arucos_detected:
            return
            
        if all(pose.position.x != DEFAULT_X for pose in msg.poses):
            self.get_logger().info(f'All arucos detected!')
            self.all_arucos_detected = True
            
        old_locations = self.detected_delivery_locations
        self.detected_delivery_locations = msg.poses

        if old_locations is None:
            return

        for id, (old_pose, new_pose) in enumerate(zip(old_locations, self.detected_delivery_locations)):
            if old_pose.position.x == DEFAULT_X and new_pose.position.x != DEFAULT_X and self.requested_delivery_ids is not None and id in self.requested_delivery_ids:
                self.get_logger().info(f"found location of a new aruco to deliver")
                self.should_compute_delivery_location = True
                return

def main():
    rclpy.init()
    node = GoalProvider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()