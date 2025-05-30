import math

from geometry_msgs.msg import PoseArray, Pose, TransformStamped

import numpy as np

import rclpy
from rclpy.node import Node

from tf2_ros import TransformBroadcaster

from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
#from tf2_ros import TransformBroadcaster

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from ros2_aruco_interfaces.msg import ArucoMarkers

from scipy.spatial.transform import Rotation as R

import matplotlib.pyplot as plt
from nav_msgs.msg import OccupancyGrid

NB_CLIENTS = 10 # DEBUG

def create_transformation_matrix(translation, rotation):
    tx, ty, tz = translation
    matrix = np.zeros((4, 4), dtype=np.float64)
    matrix[:3,:3] = R.from_quat(rotation).as_matrix()
    matrix[:4, 3] = [tx, ty, tz, 1]
    return matrix

def quaternion_from_matrix(matrix):
    return R.from_matrix(matrix[:3, :3]).as_quat()

class PizzaClientLocationsPublisher(Node):

    def __init__(self):
        super().__init__('pizza_client_locations_publisher')

        self.tf_static_broadcaster = StaticTransformBroadcaster(self)
        # self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(ArucoMarkers, "aruco_markers", self.aruco_marker_callback, 10)
        self.publisher = self.create_publisher(PoseArray, "pizza_client_locations", 10)

        # faire un dico
        self.pizza_client_locations = PoseArray()
        self.pizza_client_locations.poses = [Pose() for _ in range(NB_CLIENTS)]
        self.identified_client = [False for _ in range(NB_CLIENTS)]

        # TO DEBUG
        """ for i in [0,1,3,4,5,6,7,9]:
            self.identified_client[i] = True """
        self.map = None
        self.resolution = None
        self.x = None
        self.y = None
        self.map_sub = self.create_subscription(OccupancyGrid, 'map', self.update_map_callback, 10)

    def aruco_marker_callback(self, msg):
        # Probably a better way to avoid these useless computations
        if all(self.identified_client):
            #self.get_logger().info(f'Publishing pizza client locations: {self.pizza_client_locations}')
            self.publisher.publish(self.pizza_client_locations)
            return

        from_frame_rel = 'camera_link'
        to_frame_rel = 'map' # NECESSITE DE LANCER NAV2 + CARTOGRAPHER

        try:
            transform = self.tf_buffer.lookup_transform(
                to_frame_rel,
                from_frame_rel,
                rclpy.time.Time())
            self.get_logger().info(f'transform {from_frame_rel} -> map: translation = {transform.transform.translation} et rotation={transform.transform.rotation}')
        except TransformException as ex:
            self.get_logger().info(f'Could not transform {to_frame_rel} to {from_frame_rel}: {ex}')
            return

        self.get_logger().info(f'Pizza client locations found:')
        for i, identified in enumerate(self.identified_client):
            if identified:
                pose = self.pizza_client_locations.poses[i]
                self.get_logger().info(f'Client {i}: Position: x={pose.position.x:.3f}, y={pose.position.y:.3f}, z={pose.position.z:.3f} - Orientation: x={pose.orientation.x:.3f}, y={pose.orientation.y:.3f}, z={pose.orientation.z:.3f}, w={pose.orientation.w:.3f}')

        # Create transformation matrix from camera_link to map
        # A = map
        # B = camera_link
        ATB = create_transformation_matrix(
                [transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z],
                [transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z, transform.transform.rotation.w])
        #self.get_logger().info(f'ATB= {ATB}')

        # Create transformation matrix from camera_link to camera_link_optical
        # B = camera_link
        # C = camera_link_optical
        BTC = create_transformation_matrix((0,0,0), (-0.5, 0.5, -0.5, 0.5))

        # Create transformation matrix from position of aruco_marker to delivery location (facing the aruco at 50cm): rotation -90° Z then 90° Y then -50cm X
        # rotation pour etre dans le même systeme que base_footprint/base_link: mais faudra voir le "vrai" système du robot utilisé pour naviguer
        # C = camera_link_optical
        # D = delivery location
        CTD = create_transformation_matrix([0, 0, 0], [0, 0, math.sqrt(2)/2, -math.sqrt(2)/2]) @ create_transformation_matrix([0, 0, 0], [0, math.sqrt(2)/2, 0, math.sqrt(2)/2]) @ create_transformation_matrix([-0.5, 0, 0], [0, 0, 0, 1])
        #self.get_logger().info(f'CTD= {CTD}')
        self.get_logger().info(f'CTD: translation={CTD[0,3]:.3f}, {CTD[1,3]:.3f}, {CTD[2,3]:.3f} et rotation={quaternion_from_matrix(CTD)}')

        for marker_id, pose in zip(msg.marker_ids, msg.poses):
            self.get_logger().info(f'Computing location of {marker_id}')
            if marker_id < 0 or marker_id > 9:
                self.get_logger().error(f'Detected marker {marker_id} which is out of range')
                continue
            if self.identified_client[marker_id]:
                self.get_logger().info(f'Already computed location of {marker_id}')
                continue
            self.get_logger().info(f'Initially found: Position: x={pose.position.x:.3f}, y={pose.position.y:.3f}, z={pose.position.z:.3f} - Orientation: x={pose.orientation.x:.3f}, y={pose.orientation.y:.3f}, z={pose.orientation.z:.3f}, w={pose.orientation.w:.3f}')
            # Create transformation matrix for position of aruco_marker in camera_link_optical frame
            # C = camera_link_optical
            CP = create_transformation_matrix(
                    [pose.position.x, pose.position.y, pose.position.z],
                    [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
            #self.get_logger().info(f'CP= {CP}')

            # Compute the transformation matrix for position of delivery location (facing the aruco at 50cm) in map frame
            # A = map
            # B = camera_link
            # C = camera_link_optical
            # D = delivery location
            AP = ATB @ BTC @ CP

            # quoi broadcast: c'est censé etre static hors il y a plusieurs arucos => ca change
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'map'
            t.child_frame_id = f'aruco_poses_{marker_id}'
            t.transform.translation.x = AP[0, 3]
            t.transform.translation.y = AP[1, 3]
            t.transform.translation.z = AP[2, 3]
            quat = quaternion_from_matrix(AP)
            t.transform.rotation.x = quat[0]
            t.transform.rotation.y = quat[1]
            t.transform.rotation.z = quat[2]
            t.transform.rotation.w = quat[3]
            self.tf_static_broadcaster.sendTransform(t)

            """ # quoi broadcast: c'est censé etre static hors il y a plusieurs arucos => ca change
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'camera_optical_link'
            t.child_frame_id = 'aruco_poses'
            t.transform.translation.x = pose.position.x
            t.transform.translation.y = pose.position.y
            t.transform.translation.z = pose.position.z
            t.transform.rotation.x = pose.orientation.x
            t.transform.rotation.y = pose.orientation.y
            t.transform.rotation.z = pose.orientation.z
            t.transform.rotation.w = pose.orientation.w
            self.tf_static_broadcaster.sendTransform(t) """
            self.get_logger().info(f"static broadcast : {t.transform}")

            self.get_logger().info(f'Location of actual acuro found: translation={AP[0, 3]:.3f}, {AP[1, 3]:.3f}, {AP[2, 3]:.3f} et rotation={quaternion_from_matrix(AP)}')
            AP = AP @ CTD

            quat = quaternion_from_matrix(AP)

            location = Pose()
            location.position.x = AP[0, 3]
            location.position.y = AP[1, 3]
            location.position.z = AP[2, 3] #should probably be 0 or the height of the frame of the robot required
            location.orientation.x = quat[0]
            location.orientation.y = quat[1]
            location.orientation.z = quat[2]
            location.orientation.w = quat[3]
            self.get_logger().info(f'Location of aruco delivery found: Position: x={location.position.x:.3f}, y={location.position.y:.3f}, z={location.position.z:.3f} - Orientation: x={location.orientation.x:.3f}, y={location.orientation.y:.3f}, z={location.orientation.z:.3f}, w={location.orientation.w:.3f}')
            self.pizza_client_locations.poses[marker_id] = location
            self.identified_client[marker_id] = True

        plt.imshow(self.map)
        for i, pose in enumerate(self.pizza_client_locations.poses):
            if not self.identified_client[i]:
                continue
            loc = ((pose.position.x -self.x) // self.resolution, (pose.position.y -self.y) // self.resolution)
            plt.scatter(*loc, color='green')
            plt.text(loc[0]+1, loc[1]+1, f"{i} ({loc[0]}, {loc[1]})", color='white', fontsize=8)
        nb_arucos = np.sum(self.identified_client)
        plt.savefig(f"output/delivery_{nb_arucos}.jpeg")
        plt.close('all')

        if all(self.identified_client):
            self.get_logger().info(f'Publishing pizza client locations:')
            for i, identified in enumerate(self.identified_client):
                if identified:
                    pose = self.pizza_client_locations.poses[i]
                    self.get_logger().info(f'Client {i}: Position: x={pose.position.x:.3f}, y={pose.position.y:.3f}, z={pose.position.z:.3f} - Orientation: x={pose.orientation.x:.3f}, y={pose.orientation.y:.3f}, z={pose.orientation.z:.3f}, w={pose.orientation.w:.3f}')
            self.publisher.publish(self.pizza_client_locations)

    def update_map_callback(self, msg: OccupancyGrid):
        self.resolution = msg.info.resolution
        self.map = np.array(msg.data).reshape(msg.info.height, msg.info.width)
        self.x, self.y = msg.info.origin.position.x, msg.info.origin.position.y

def main():
    rclpy.init()
    node = PizzaClientLocationsPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()
