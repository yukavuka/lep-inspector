import json
import math
from pathlib import Path

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Int32MultiArray


class ArucoLocalization(Node):
    def __init__(self):
        super().__init__('aruco_localization')

        config_path = Path.home() / 'lep_project/config/aruco_map.json'
        with open(config_path, encoding='utf-8') as f:
            config = json.load(f)

        self.markers = {m['id']: m for m in config['markers']}
        self.marker_size = float(config['marker_size_m'])
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = cv2.aruco.DetectorParameters_create()
        self.camera_matrix = np.array([
            [539.9363327, 0.0, 640.0],
            [0.0, 539.9363708, 480.0],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        self.dist_coeffs = np.zeros((5, 1), dtype=np.float64)
        self.pose_pub = self.create_publisher(PoseStamped, '/aruco/pose', 10)
        self.ids_pub = self.create_publisher(Int32MultiArray, '/aruco/visible_ids', 10)

        # Camera-to-body transform used by the current project configuration.
        pitch = math.pi / 2
        R_base_link = np.array([
            [math.cos(pitch), 0.0, math.sin(pitch)],
            [0.0, 1.0, 0.0],
            [-math.sin(pitch), 0.0, math.cos(pitch)],
        ])
        R_link_optical = np.array([
            [0.0, 0.0, 1.0],
            [-1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
        ])
        self.T_base_camera = np.eye(4)
        self.T_base_camera[:3, :3] = R_base_link @ R_link_optical
        self.T_base_camera[:3, 3] = [0.0, 0.0, -0.122]

        self.subscription = self.create_subscription(
            Image,
            '/world/empty/model/x500_dual_cam_0/link/down_camera_link/sensor/imager/image',
            self.image_callback,
            10,
        )
        self.get_logger().info(
            f'ArUco localization запущена. Маркеров на карте: {len(self.markers)}'
        )

    @staticmethod
    def transform(R, t):
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = np.asarray(t).reshape(3)
        return T

    def image_callback(self, msg):
        try:
            image = np.frombuffer(msg.data, dtype=np.uint8)
            image = image.reshape(msg.height, msg.width, 3)
            gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.dictionary, parameters=self.parameters
            )
            if ids is None:
                self.get_logger().warning(
                    'ArUco-маркеры не обнаружены', throttle_duration_sec=5.0
                )
                return

            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                corners, self.marker_size, self.camera_matrix, self.dist_coeffs
            )
            estimates = []
            visible_ids = []
            for marker_id, rvec, tvec in zip(ids.flatten(), rvecs, tvecs):
                marker = self.markers.get(int(marker_id))
                if marker is None:
                    continue
                visible_ids.append(int(marker_id))
                R_camera_marker, _ = cv2.Rodrigues(rvec[0])
                T_camera_marker = self.transform(R_camera_marker, tvec[0])
                yaw = float(marker.get('yaw', 0.0))
                c, s = math.cos(yaw), math.sin(yaw)
                R_map_marker = np.array([
                    [c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]
                ])
                T_map_marker = self.transform(
                    R_map_marker,
                    [marker['x'], marker['y'], marker.get('z', 0.0)],
                )
                T_map_camera = T_map_marker @ np.linalg.inv(T_camera_marker)
                T_map_base = T_map_camera @ np.linalg.inv(self.T_base_camera)
                position = T_map_base[:3, 3]
                rotation = T_map_base[:3, :3]
                drone_yaw = math.atan2(rotation[1, 0], rotation[0, 0])
                estimates.append([position[0], position[1], position[2], drone_yaw])

            if not estimates:
                return
            estimates = np.asarray(estimates)
            x, y, z = np.median(estimates[:, :3], axis=0)
            yaw = math.atan2(
                np.mean(np.sin(estimates[:, 3])),
                np.mean(np.cos(estimates[:, 3])),
            )
            pose = PoseStamped()
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.header.frame_id = 'aruco_map'
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = float(z)
            pose.pose.orientation.x = 0.0
            pose.pose.orientation.y = 0.0
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            self.pose_pub.publish(pose)
            ids_msg = Int32MultiArray()
            ids_msg.data = sorted(set(visible_ids))
            self.ids_pub.publish(ids_msg)
            self.get_logger().info(
                f'Маркеры: {sorted(set(visible_ids))}; aruco_map: '
                f'x={x:.3f}, y={y:.3f}, z={z:.3f}, yaw={yaw:.3f}',
                throttle_duration_sec=1.0,
            )
        except Exception as error:
            self.get_logger().error(f'Ошибка обработки изображения: {error}')


def main(args=None):
    rclpy.init(args=args)
    node = ArucoLocalization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
