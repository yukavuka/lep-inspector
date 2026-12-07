#!/usr/bin/env python3
"""Detect the three blue tower plaques and publish inspection waypoints.

Inputs:
  /world/empty/model/x500_dual_cam_0/link/front_camera_link/sensor/IMX214/image
  /world/empty/model/x500_dual_cam_0/link/front_camera_link/sensor/IMX214/camera_info
  /aruco/pose                         PoseStamped in aruco_map
  /fmu/out/vehicle_local_position_v1  PX4 local NED
  /fmu/out/vehicle_attitude            PX4 quaternion [w, x, y, z]
  /mission/start                       stops route republishing

Output:
  /mission/tower_waypoints             PoseArray in px4_local_ned

The node only estimates and publishes a route. It does NOT arm, take off,
change flight mode, or send flight setpoints.
"""

import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from px4_msgs.msg import VehicleLocalPosition, VehicleAttitude
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Bool


FRONT_IMAGE_TOPIC = (
    '/world/empty/model/x500_dual_cam_0/link/front_camera_link/'
    'sensor/IMX214/image'
)
FRONT_INFO_TOPIC = (
    '/world/empty/model/x500_dual_cam_0/link/front_camera_link/'
    'sensor/IMX214/camera_info'
)

MAP_FRAME = 'aruco_map'
PX4_FRAME = 'px4_local_ned'
DATA_TIMEOUT_S = 1.0
TRACK_GATE_M = 0.50       # towers are at least 1 m apart
TRACK_MIN_HITS = 5
TOWER_COUNT = 3

# Assignment geometry:
# width(z=0.6) = 0.6 - (0.6 - 0.2) * 0.6 / 1.5 = 0.44 m;
# plaque is centered on the tower face, so center-to-face offset is 0.22 m.
PLAQUE_SIZE_M = 0.20
TOWER_FACE_OFFSET_M = 0.22
INSPECTION_STANDOFF_M = 1.60

# base_link is FLU. Sensor is offset from front_camera_link by
# (0.01233, -0.03, 0.01878) in the camera model SDF.
BASE_TO_FRONT_SENSOR_FLU = np.array([0.13233, 0.00000, 0.26078], dtype=float)

# FLU camera_link -> ROS/OpenCV optical frame (x right, y down, z forward).
R_LINK_OPTICAL = np.array([
    [0.0, 0.0, 1.0],
    [-1.0, 0.0, 0.0],
    [0.0, -1.0, 0.0],
], dtype=float)


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_ros_to_matrix(q):
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    values = (x, y, z, w)
    if not all(math.isfinite(v) for v in values):
        raise ValueError('ROS quaternion contains NaN/Inf')
    norm = math.sqrt(sum(v * v for v in values))
    if norm < 1e-8:
        raise ValueError('Zero ROS quaternion')
    x, y, z, w = (v / norm for v in values)
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ], dtype=float)


def yaw_from_ros_quaternion(q):
    R = quat_ros_to_matrix(q)
    return math.atan2(R[1, 0], R[0, 0])


def yaw_from_px4_quaternion(q):
    if q is None or len(q) != 4:
        raise ValueError('Invalid PX4 quaternion')
    w, x, y, z = (float(v) for v in q)
    if not all(math.isfinite(v) for v in (w, x, y, z)):
        raise ValueError('PX4 quaternion contains NaN/Inf')
    norm = math.sqrt(w*w + x*x + y*y + z*z)
    if norm < 1e-8:
        raise ValueError('Zero PX4 quaternion')
    w, x, y, z = (v / norm for v in (w, x, y, z))
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def ordered_corners(points):
    """Return four rectangle corners in clockwise image order."""
    pts = np.asarray(points, dtype=np.float32).reshape(4, 2)
    center = pts.mean(axis=0)
    angles = np.arctan2(pts[:, 1] - center[1], pts[:, 0] - center[0])
    pts = pts[np.argsort(angles)]  # clockwise in image coordinates
    # Rotate ordering so the first point is the upper-left-most corner.
    start = int(np.argmin(pts[:, 0] + pts[:, 1]))
    return np.roll(pts, -start, axis=0).astype(np.float32)


class TowerWaypointBuilder(Node):
    def __init__(self):
        super().__init__('tower_waypoint_builder')

        self.declare_parameter('plaque_size_m', PLAQUE_SIZE_M)
        self.declare_parameter('tower_face_offset_m', TOWER_FACE_OFFSET_M)
        self.declare_parameter('inspection_standoff_m', INSPECTION_STANDOFF_M)
        self.declare_parameter('hover_height_from_start_m', 0.0)

        self.plaque_size = float(self.get_parameter('plaque_size_m').value)
        self.face_offset = float(self.get_parameter('tower_face_offset_m').value)
        self.standoff = float(self.get_parameter('inspection_standoff_m').value)
        self.hover_height_delta = float(
            self.get_parameter('hover_height_from_start_m').value
        )

        if self.plaque_size <= 0 or self.standoff <= self.face_offset:
            raise ValueError('Invalid plaque size / inspection standoff')

        px4_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        self.map_pose = None
        self.map_pose_time = None
        self.local_position = None
        self.local_position_time = None
        self.attitude = None
        self.attitude_time = None
        self.camera_matrix = np.array([
            [1397.2236, 0.0, 960.0],
            [0.0, 1397.2236, 540.0],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        self.dist_coeffs = np.zeros((5, 1), dtype=np.float64)
        self.have_camera_info = False

        self.tracks = []
        self.start_map_xy = None
        self.route_ready = False
        self.route_z = None
        self.started = False
        self.last_track_log_count = 0
        self.last_route_log = 0.0

        self.map_pose_sub = self.create_subscription(
            PoseStamped, '/aruco/pose', self.map_pose_callback, 10
        )
        self.local_position_sub = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.local_position_callback,
            px4_qos,
        )
        self.attitude_sub = self.create_subscription(
            VehicleAttitude,
            '/fmu/out/vehicle_attitude',
            self.attitude_callback,
            px4_qos,
        )
        self.image_sub = self.create_subscription(
            Image, FRONT_IMAGE_TOPIC, self.image_callback, sensor_qos
        )
        self.camera_info_sub = self.create_subscription(
            CameraInfo, FRONT_INFO_TOPIC, self.camera_info_callback, sensor_qos
        )
        self.start_sub = self.create_subscription(
            Bool, '/mission/start', self.start_callback, 10
        )

        self.waypoint_pub = self.create_publisher(
            PoseArray, '/mission/tower_waypoints', 10
        )
        self.timer = self.create_timer(1.0, self.publish_route_if_ready)

        self.get_logger().info(
            'Поиск синих табличек запущен. Ждёт полёт на высоте и ArUco-позицию; '
            'посадку/взлёт/управление не выполняет.'
        )

    def map_pose_callback(self, msg):
        if msg.header.frame_id != MAP_FRAME:
            return
        self.map_pose = msg
        self.map_pose_time = time.monotonic()

    def local_position_callback(self, msg):
        self.local_position = msg
        self.local_position_time = time.monotonic()

    def attitude_callback(self, msg):
        self.attitude = msg
        self.attitude_time = time.monotonic()

    def camera_info_callback(self, msg):
        K = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        if K[0, 0] > 0 and K[1, 1] > 0:
            self.camera_matrix = K
            if len(msg.d) > 0:
                self.dist_coeffs = np.asarray(msg.d, dtype=np.float64).reshape(-1, 1)
            else:
                self.dist_coeffs = np.zeros((5, 1), dtype=np.float64)
            self.have_camera_info = True

    def start_callback(self, msg):
        if msg.data:
            self.started = True
            self.get_logger().info(
                'Получен /mission/start: прекращаю публикацию маршрута.'
            )

    def data_is_fresh(self):
        now = time.monotonic()
        if self.local_position is not None:
            p = self.local_position
            if not (p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid):
                return False
        return bool(
            self.map_pose is not None
            and self.map_pose_time is not None
            and now - self.map_pose_time <= DATA_TIMEOUT_S
            and self.local_position is not None
            and self.local_position_time is not None
            and now - self.local_position_time <= DATA_TIMEOUT_S
            and self.attitude is not None
            and self.attitude_time is not None
            and now - self.attitude_time <= DATA_TIMEOUT_S
        )

    def image_to_bgr(self, msg):
        channels = 4 if msg.encoding in ('rgba8', 'bgra8') else 3
        raw = np.frombuffer(msg.data, dtype=np.uint8)
        rows = raw.reshape(msg.height, msg.step)
        pixels = rows[:, :msg.width * channels].reshape(
            msg.height, msg.width, channels
        )
        if msg.encoding == 'rgb8':
            return cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
        if msg.encoding == 'rgba8':
            return cv2.cvtColor(pixels, cv2.COLOR_RGBA2BGR)
        if msg.encoding == 'bgra8':
            return cv2.cvtColor(pixels, cv2.COLOR_BGRA2BGR)
        if msg.encoding == 'bgr8':
            return pixels
        raise ValueError(f'Unsupported image encoding: {msg.encoding}')

    def estimate_plaque(self, corners):
        half = self.plaque_size / 2.0
        object_points = np.array([
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ], dtype=np.float32)

        ok, rvec, tvec = cv2.solvePnP(
            object_points,
            corners.astype(np.float32),
            self.camera_matrix,
            self.dist_coeffs,
            flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not ok:
            return None

        t = tvec.reshape(3).astype(float)
        distance = float(np.linalg.norm(t))
        if not (0.35 <= distance <= 12.0) or t[2] <= 0:
            return None

        projected, _ = cv2.projectPoints(
            object_points, rvec, tvec, self.camera_matrix, self.dist_coeffs
        )
        reprojection_error = float(np.mean(
            np.linalg.norm(projected.reshape(4, 2) - corners, axis=1)
        ))
        if reprojection_error > 12.0:
            return None

        R_camera_plaque, _ = cv2.Rodrigues(rvec)
        normal_camera = R_camera_plaque[:, 2]
        toward_camera = -t / distance
        if float(np.dot(normal_camera, toward_camera)) < 0:
            normal_camera = -normal_camera

        return t, normal_camera, reprojection_error

    def image_callback(self, msg):
        if self.started or self.route_ready or not self.data_is_fresh():
            return

        try:
            bgr = self.image_to_bgr(msg)
            hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
            # The generated blue plaque is cyan-blue in the Gazebo render.
            mask = cv2.inRange(
                hsv,
                np.array([85, 80, 40], dtype=np.uint8),
                np.array([115, 255, 255], dtype=np.uint8),
            )
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )
            candidates = []
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < 450 or area > 500000:
                    continue

                rect = cv2.minAreaRect(contour)
                rw, rh = rect[1]
                if rw < 20 or rh < 20:
                    continue
                ratio = min(rw, rh) / max(rw, rh)
                if ratio < 0.65:
                    continue
                fill = area / max(rw * rh, 1.0)
                if fill < 0.55:
                    continue

                box = cv2.boxPoints(rect)
                image_corners = ordered_corners(box)
                estimate = self.estimate_plaque(image_corners)
                if estimate is None:
                    continue

                t_camera, normal_camera, reprojection_error = estimate
                candidates.append((area, t_camera, normal_camera, reprojection_error))

            # Larger plaques are generally nearer; use them first for stable track order.
            candidates.sort(key=lambda item: item[0], reverse=True)

            if self.start_map_xy is None and candidates:
                self.start_map_xy = np.array([
                    self.map_pose.pose.position.x,
                    self.map_pose.pose.position.y,
                ], dtype=float)

            R_map_base = quat_ros_to_matrix(self.map_pose.pose.orientation)
            p_map_base = np.array([
                self.map_pose.pose.position.x,
                self.map_pose.pose.position.y,
                self.map_pose.pose.position.z,
            ], dtype=float)

            R_base_camera = R_LINK_OPTICAL
            p_base_camera = BASE_TO_FRONT_SENSOR_FLU
            R_map_camera = R_map_base @ R_base_camera
            p_map_camera = p_map_base + R_map_base @ p_base_camera

            for area, t_camera, normal_camera, reprojection_error in candidates:
                plaque_map = p_map_camera + R_map_camera @ t_camera
                normal_map = R_map_camera @ normal_camera
                normal_xy = normal_map[:2]
                normal_len = float(np.linalg.norm(normal_xy))
                if normal_len < 0.5:
                    continue
                normal_xy = normal_xy / normal_len

                base_xy = plaque_map[:2] - self.face_offset * normal_xy
                self.update_track(base_xy, normal_xy)

            if len(self.tracks) != self.last_track_log_count:
                self.last_track_log_count = len(self.tracks)
                self.get_logger().info(
                    f'Обнаружено отдельных опор: {len(self.tracks)}/{TOWER_COUNT}. '
                    f'Устойчивые наблюдения: {[t["hits"] for t in self.tracks]}'
                )

        except Exception as exc:
            self.get_logger().error(f'Ошибка обработки передней камеры: {exc}')

    def update_track(self, base_xy, normal_xy):
        best = None
        best_distance = TRACK_GATE_M
        for track in self.tracks:
            distance = float(np.linalg.norm(base_xy - track['xy']))
            if distance < best_distance:
                best = track
                best_distance = distance

        if best is None:
            if len(self.tracks) >= TOWER_COUNT:
                return
            self.tracks.append({
                'xy': base_xy.copy(),
                'normal': normal_xy.copy(),
                'hits': 1,
            })
            return

        hits = best['hits']
        alpha = 1.0 / min(hits + 1, 20)
        best['xy'] = (1.0 - alpha) * best['xy'] + alpha * base_xy
        if float(np.dot(best['normal'], normal_xy)) < 0:
            normal_xy = -normal_xy
        updated_normal = (1.0 - alpha) * best['normal'] + alpha * normal_xy
        norm = float(np.linalg.norm(updated_normal))
        if norm > 1e-6:
            best['normal'] = updated_normal / norm
        best['hits'] += 1

    def publish_route_if_ready(self):
        if self.started or len(self.tracks) != TOWER_COUNT or not self.data_is_fresh():
            return
        if any(track['hits'] < TRACK_MIN_HITS for track in self.tracks):
            return

        positions = [track['xy'] for track in self.tracks]
        for i in range(TOWER_COUNT):
            for j in range(i + 1, TOWER_COUNT):
                if float(np.linalg.norm(positions[i] - positions[j])) < 0.8:
                    self.get_logger().warning(
                        'Опоры слишком близко друг к другу в оценке; маршрут не публикую.',
                        throttle_duration_sec=5.0,
                    )
                    return

        try:
            map_yaw = yaw_from_ros_quaternion(self.map_pose.pose.orientation)
            px4_yaw = yaw_from_px4_quaternion(self.attitude.q)
        except ValueError as exc:
            self.get_logger().warning(f'Не удалось проверить yaw: {exc}')
            return

        expected_px4_yaw = math.pi / 2.0 - map_yaw
        yaw_mismatch = abs(wrap_angle(expected_px4_yaw - px4_yaw))
        if yaw_mismatch > math.radians(25.0):
            self.get_logger().warning(
                f'Системы координат пока не согласованы: ошибка yaw '
                f'{math.degrees(yaw_mismatch):.1f}°. Маршрут не публикую.',
                throttle_duration_sec=5.0,
            )
            return

        start_xy = self.start_map_xy
        first = min(
            self.tracks,
            key=lambda track: float(np.linalg.norm(track['xy'] - start_xy)),
        )
        ordered_tracks = sorted(
            self.tracks,
            key=lambda track: float(np.linalg.norm(track['xy'] - first['xy'])),
        )

        current_map = self.map_pose.pose.position
        current_local = self.local_position
        horizontal_speed = math.hypot(
            float(current_local.vx), float(current_local.vy)
        )
        vertical_speed = abs(float(current_local.vz))
        if float(current_local.z) > -0.25:
            self.get_logger().info(
                'Маршрут рассчитан, но публикация ждёт взлёта минимум на 0.25 м.',
                throttle_duration_sec=5.0,
            )
            return
        if horizontal_speed > 0.20 or vertical_speed > 0.15:
            self.get_logger().info(
                'Маршрут рассчитан, но публикация ждёт стабилизации дрона.',
                throttle_duration_sec=5.0,
            )
            return
        if self.route_z is None:
            self.route_z = float(current_local.z) + self.hover_height_delta
        route_z = self.route_z

        route = PoseArray()
        route.header.stamp = self.get_clock().now().to_msg()
        route.header.frame_id = PX4_FRAME

        for track in ordered_tracks:
            normal = track['normal']
            target_map_x = float(track['xy'][0] + self.standoff * normal[0])
            target_map_y = float(track['xy'][1] + self.standoff * normal[1])

            # aruco_map is ENU (x east, y north); PX4 local is NED (x north, y east).
            target_north = float(current_local.x) + (
                target_map_y - float(current_map.y)
            )
            target_east = float(current_local.y) + (
                target_map_x - float(current_map.x)
            )

            # Base +X should point from the inspection point toward the tower.
            yaw_map = math.atan2(-float(normal[1]), -float(normal[0]))
            yaw_ned = wrap_angle(math.pi / 2.0 - yaw_map)

            pose = Pose()
            pose.position.x = target_north
            pose.position.y = target_east
            pose.position.z = route_z
            pose.orientation.x = 0.0
            pose.orientation.y = 0.0
            pose.orientation.z = math.sin(yaw_ned / 2.0)
            pose.orientation.w = math.cos(yaw_ned / 2.0)
            route.poses.append(pose)

        self.waypoint_pub.publish(route)
        self.route_ready = True
        self.get_logger().info(
            'Определены 3 опоры. Опубликован /mission/tower_waypoints '
            'в px4_local_ned. Автоматический взлёт и старт миссии не выполняются.'
        )
        for i, pose in enumerate(route.poses, start=1):
            self.get_logger().info(
                f'Точка {i}: N={pose.position.x:.2f}, '
                f'E={pose.position.y:.2f}, D={pose.position.z:.2f}, '
                f'yaw={math.degrees(yaw_from_ros_quaternion(pose.orientation)):.1f}°'
            )


def main(args=None):
    rclpy.init(args=args)
    node = TowerWaypointBuilder()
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
