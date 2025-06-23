import math

from geometry_msgs.msg import PoseArray, Pose, Point, TransformStamped

import numpy as np

import rclpy
from rclpy.node import Node

from tf2_ros import TransformBroadcaster

from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from ros2_aruco_interfaces.msg import ArucoMarkers

from scipy.spatial.transform import Rotation as R

import matplotlib.pyplot as plt
from nav_msgs.msg import OccupancyGrid

NB_CLIENTS = 10
DEFAULT_X = 1000.0
MIN_ARUCO_NB = 3

def create_transformation_matrix(translation, rotation):
    tx, ty, tz = translation
    matrix = np.zeros((4, 4), dtype=np.float64)
    matrix[:3,:3] = R.from_quat(rotation).as_matrix()
    matrix[:4, 3] = [tx, ty, tz, 1]
    return matrix

def quaternion_from_matrix(matrix):
    return R.from_matrix(matrix[:3, :3]).as_quat()

def weighted_average_transforms_with_mean(T1, T2, w1=0.9, w2=0.1):
    # Weighted mean of translation
    t1 = T1[:3, 3]
    t2 = T2[:3, 3]
    t_avg = w1 * t1 + w2 * t2

    R1 = T1[:3, :3]
    R2 = T2[:3, :3]
    rotations = R.from_matrix([R1, R2])
    weights = [w1, w2]

    # Weighted mean of rotation
    R_avg = rotations.mean(weights=weights)

    T_avg = np.eye(4)
    T_avg[:3, :3] = R_avg.as_matrix()
    T_avg[:3, 3] = t_avg

    return T_avg

class PizzaClientLocationsPublisher(Node):

    def __init__(self):
        super().__init__('pizza_client_locations_publisher')

        self.tf_static_broadcaster = StaticTransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(ArucoMarkers, "aruco_markers", self.aruco_marker_callback, 10)
        self.publisher = self.create_publisher(PoseArray, "pizza_client_locations", 10)

        self.aruco_position = {}
        self.pizza_client_locations = PoseArray()
        self.pizza_client_locations.poses = [Pose(position=Point(x=DEFAULT_X, y=0.0, z=0.0)) for _ in range(NB_CLIENTS)]

    def aruco_marker_callback(self, msg):
        from_frame_rel = 'camera_link'
        to_frame_rel = 'map'

        try:
            transform = self.tf_buffer.lookup_transform(
                to_frame_rel,
                from_frame_rel,
                rclpy.time.Time.from_msg(msg.header.stamp))
            #self.get_logger().info(f'transform {from_frame_rel} -> map: translation = {transform.transform.translation} et rotation={transform.transform.rotation}')
        except TransformException as ex:
            #self.get_logger().info(f'Could not transform {to_frame_rel} to {from_frame_rel}: {ex}')
            return

        """ self.get_logger().info(f'Pizza client locations found:')
        for i, pose in enumerate(self.pizza_client_locations.poses):
            if pose.position.x == DEFAULT_X:
                continue
            self.get_logger().info(f'Client {i}: Position: x={pose.position.x:.1f}, y={pose.position.y:.1f}, z={pose.position.z:.1f} - Orientation: x={pose.orientation.x:.1f}, y={pose.orientation.y:.1f}, z={pose.orientation.z:.1f}, w={pose.orientation.w:.1f}') """

        # Create transformation matrix from camera_link to map
        # A = map
        # B = camera_link
        ATB = create_transformation_matrix(
                [transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z],
                [transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z, transform.transform.rotation.w])

        # Create transformation matrix from camera_link to camera_link_optical
        # B = camera_link
        # C = camera_link_optical
        BTC = create_transformation_matrix((0,0,0), (-0.5, 0.5, -0.5, 0.5))

        # Create transformation matrix from position of aruco_marker to delivery location (facing the aruco at 50cm): rotation -90° Z then 90° Y then -50cm X
        # rotation pour etre dans le même systeme que base_link:
        # C = camera_link_optical
        # D = delivery location
        CTD = create_transformation_matrix([0, 0, 0], [0, 0, math.sqrt(2)/2, -math.sqrt(2)/2]) @ create_transformation_matrix([0, 0, 0], [0, math.sqrt(2)/2, 0, math.sqrt(2)/2]) @ create_transformation_matrix([-0.5, 0, 0], [0, 0, 0, 1])

        for marker_id, pose in zip(msg.marker_ids, msg.poses):
            if marker_id < 0 or marker_id > 9:
                self.get_logger().error(f'Detected marker {marker_id} which is out of range')
                continue

            # Create transformation matrix for position of aruco_marker in camera_link_optical frame
            # C = camera_link_optical
            CP = create_transformation_matrix(
                    [pose.position.x, pose.position.y, pose.position.z],
                    [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])

            # Compute the transformation matrix for position of delivery location (facing the aruco at 50cm) in map frame
            # A = map
            # B = camera_link
            # C = camera_link_optical
            # D = delivery location
            AP = ATB @ BTC @ CP

            if marker_id not in self.aruco_position:
                self.aruco_position[marker_id] = {
                    "transform": AP,
                    "count": 1
                }
                T_new = AP
            else:
                data = self.aruco_position[marker_id]
                T_new = weighted_average_transforms_with_mean(data["transform"], AP, 0.95, 0.05)
                data["transform"] = T_new
                data["count"] += 1

            if self.aruco_position[marker_id]["count"] >= MIN_ARUCO_NB:
                # only first broadcast will display
                t = TransformStamped()
                t.header.stamp = self.get_clock().now().to_msg()
                t.header.frame_id = 'map'
                t.child_frame_id = f'aruco_poses_{marker_id}'
                t.transform.translation.x = T_new[0, 3]
                t.transform.translation.y = T_new[1, 3]
                t.transform.translation.z = T_new[2, 3]
                quat = quaternion_from_matrix(T_new)
                t.transform.rotation.x = quat[0]
                t.transform.rotation.y = quat[1]
                t.transform.rotation.z = quat[2]
                t.transform.rotation.w = quat[3]
                self.tf_static_broadcaster.sendTransform(t)

                T_new = T_new @ CTD
                location = Pose()
                location.position.x = T_new[0, 3]
                location.position.y = T_new[1, 3]
                location.position.z = T_new[2, 3] # will be ingnored in nav2
                quat = quaternion_from_matrix(T_new)
                location.orientation.x = quat[0]
                location.orientation.y = quat[1]
                location.orientation.z = quat[2]
                location.orientation.w = quat[3]
                self.pizza_client_locations.poses[marker_id] = location

        self.publisher.publish(self.pizza_client_locations)

def main():
    rclpy.init()
    node = PizzaClientLocationsPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()
