import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
    HistoryPolicy,
)

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleLocalPosition,
    VehicleStatus,
    VehicleAttitude,
)


CLIMB_HEIGHT_M = 0.5
TELEMETRY_TIMEOUT_S = 0.5
HOVER_POSITION_TOLERANCE_M = 0.05
HOVER_SPEED_TOLERANCE_M_S = 0.08
HOVER_CONFIRMATION_S = 1.0
TARGET_FRAME = 'px4_local_ned'


def yaw_from_px4_quaternion(q):
    """Convert PX4 vehicle_attitude.q [w, x, y, z] to yaw (rad)."""
    if q is None or len(q) != 4:
        raise ValueError('Некорректный кватернион vehicle_attitude.q')

    w, x, y, z = (float(v) for v in q)
    if not all(math.isfinite(v) for v in (w, x, y, z)):
        raise ValueError('Кватернион содержит NaN/Inf')

    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm < 1e-6:
        raise ValueError('Нулевой кватернион')

    w, x, y, z = (v / norm for v in (w, x, y, z))
    sin_yaw = 2.0 * (w * z + x * y)
    cos_yaw = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(sin_yaw, cos_yaw)


def yaw_from_ros_quaternion(q):
    """Convert geometry_msgs Quaternion (x, y, z, w) to yaw (rad)."""
    return yaw_from_px4_quaternion((q.w, q.x, q.y, q.z))


class OffboardHeartbeat(Node):
    def __init__(self):
        super().__init__('offboard_heartbeat')

        self.latest_position = None
        self.latest_attitude = None
        self.vehicle_status = None
        self.last_position_time = None
        self.last_attitude_time = None

        # Initial target is created on first Offboard entry: current position + 0.5 m up.
        self.target_position = None
        # External mission target: (north, east, down, yaw) in PX4 local NED.
        self.commanded_target = None

        self.last_nav_state = None
        self.sent_count = 0
        self.hover_since = None
        self.hover_reported = False

        input_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        output_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.position_sub = self.create_subscription(
            VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1',
            self.position_callback,
            input_qos,
        )
        self.attitude_sub = self.create_subscription(
            VehicleAttitude,
            '/fmu/out/vehicle_attitude',
            self.attitude_callback,
            input_qos,
        )
        self.status_sub = self.create_subscription(
            VehicleStatus,
            '/fmu/out/vehicle_status_v1',
            self.status_callback,
            input_qos,
        )
        self.mission_target_sub = self.create_subscription(
            PoseStamped,
            '/mission/target_pose',
            self.mission_target_callback,
            10,
        )

        self.offboard_pub = self.create_publisher(
            OffboardControlMode,
            '/fmu/in/offboard_control_mode',
            output_qos,
        )
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint,
            '/fmu/in/trajectory_setpoint',
            output_qos,
        )

        self.timer = self.create_timer(0.1, self.publish_control)
        self.get_logger().info(
            'Контроллер запущен: подъём 0.5 м и удержание позиции. '
            f'Внешние цели принимаются из /mission/target_pose '
            f'в системе {TARGET_FRAME}. '
            'Автоармирование и автоматическое переключение режима отключены.'
        )

    def position_callback(self, msg):
        self.latest_position = msg
        self.last_position_time = time.monotonic()

    def attitude_callback(self, msg):
        self.latest_attitude = msg
        self.last_attitude_time = time.monotonic()

    def mission_target_callback(self, msg):
        frame = (msg.header.frame_id or '').strip()
        if frame != TARGET_FRAME:
            self.get_logger().error(
                f'Цель отклонена: frame_id должен быть {TARGET_FRAME!r}, '
                f'получен {frame!r}. Координаты карты нельзя передавать напрямую.'
            )
            return

        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        z = float(msg.pose.position.z)
        if not all(math.isfinite(v) for v in (x, y, z)):
            self.get_logger().error('Цель отклонена: координаты содержат NaN/Inf.')
            return

        try:
            yaw = yaw_from_ros_quaternion(msg.pose.orientation)
        except (TypeError, ValueError) as exc:
            self.get_logger().error(f'Цель отклонена: некорректный yaw: {exc}')
            return

        self.commanded_target = (x, y, z, yaw)
        self.get_logger().info(
            'Получена новая цель PX4 NED: '
            f'N={x:.2f}, E={y:.2f}, D={z:.2f}, '
            f'yaw={math.degrees(yaw):.1f}°'
        )

    def status_callback(self, msg):
        self.vehicle_status = msg
        if self.last_nav_state != msg.nav_state:
            previous = self.last_nav_state
            self.last_nav_state = msg.nav_state

            if msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                self.get_logger().warning(
                    'PX4 вошёл в Offboard; фиксируем исходную точку и yaw.'
                )
            else:
                if previous == VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                    self.target_position = None
                    self.commanded_target = None
                    self.hover_since = None
                    self.hover_reported = False
                    self.get_logger().warning(
                        'PX4 вышел из Offboard: цели сброшены.'
                    )
                self.get_logger().info(
                    f'PX4 nav_state={msg.nav_state}; setpoint не отправляется.'
                )

    def telemetry_is_fresh(self):
        now = time.monotonic()
        position_fresh = (
            self.latest_position is not None
            and self.last_position_time is not None
            and now - self.last_position_time <= TELEMETRY_TIMEOUT_S
        )
        if not position_fresh:
            return False

        p = self.latest_position
        if not (p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid):
            return False

        return True

    def publish_offboard_mode(self, timestamp):
        mode = OffboardControlMode()
        mode.timestamp = timestamp
        mode.position = True
        mode.velocity = False
        mode.acceleration = False
        mode.attitude = False
        mode.body_rate = False
        mode.thrust_and_torque = False
        mode.direct_actuator = False
        self.offboard_pub.publish(mode)

    def publish_control(self):
        if self.vehicle_status is None:
            return

        # If telemetry becomes invalid, stop Offboard heartbeat so PX4 can
        # perform its configured failsafe action.
        if not self.telemetry_is_fresh():
            self.get_logger().warning(
                'Позиция устарела/недействительна: Offboard heartbeat остановлен; '
                'PX4 должен выполнить настроенный failsafe.',
                throttle_duration_sec=2.0,
            )
            return

        p = self.latest_position
        now = time.monotonic()
        attitude_fresh = (
            self.latest_attitude is not None
            and self.last_attitude_time is not None
            and now - self.last_attitude_time <= TELEMETRY_TIMEOUT_S
        )

        is_offboard = (
            self.vehicle_status.nav_state
            == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )

        # Before entering Offboard, advertise that position control is used.
        if not is_offboard:
            self.publish_offboard_mode(
                self.get_clock().now().nanoseconds // 1000
            )
            return

        # Create the safe initial hover target once, on first Offboard cycle.
        if self.target_position is None:
            if not attitude_fresh:
                self.get_logger().warning(
                    'Нет свежей vehicle_attitude: цель не фиксируется.',
                    throttle_duration_sec=2.0,
                )
                return

            try:
                yaw = yaw_from_px4_quaternion(self.latest_attitude.q)
            except (TypeError, ValueError) as exc:
                self.get_logger().error(
                    f'Не удалось вычислить yaw: {exc}. Heartbeat остановлен.'
                )
                return

            self.target_position = (
                float(p.x),
                float(p.y),
                float(p.z) - CLIMB_HEIGHT_M,
                yaw,
            )
            self.get_logger().info(
                'Начальная цель зафиксирована: '
                f'N={p.x:.3f}, E={p.y:.3f}, '
                f'D={self.target_position[2]:.3f}, '
                f'yaw={math.degrees(yaw):.1f}°. '
                f'Подъём на {CLIMB_HEIGHT_M:.2f} м.'
            )

        # A mission target replaces the current hold point. The mission node
        # must publish targets only after the initial takeoff/hover is complete.
        if self.commanded_target is not None:
            self.target_position = self.commanded_target

        x, y, z, yaw = self.target_position
        timestamp = self.get_clock().now().nanoseconds // 1000

        self.publish_offboard_mode(timestamp)

        setpoint = TrajectorySetpoint()
        setpoint.timestamp = timestamp
        setpoint.position = [x, y, z]
        setpoint.velocity = [math.nan, math.nan, math.nan]
        setpoint.acceleration = [math.nan, math.nan, math.nan]
        setpoint.jerk = [math.nan, math.nan, math.nan]
        setpoint.yaw = yaw
        setpoint.yawspeed = math.nan
        self.setpoint_pub.publish(setpoint)

        self.sent_count += 1
        horizontal_error = math.hypot(float(p.x) - x, float(p.y) - y)
        vertical_error = abs(float(p.z) - z)
        horizontal_speed = math.hypot(float(p.vx), float(p.vy))
        vertical_speed = abs(float(p.vz))
        settled = (
            horizontal_error <= HOVER_POSITION_TOLERANCE_M
            and vertical_error <= HOVER_POSITION_TOLERANCE_M
            and horizontal_speed <= HOVER_SPEED_TOLERANCE_M_S
            and vertical_speed <= HOVER_SPEED_TOLERANCE_M_S
        )

        if settled:
            if self.hover_since is None:
                self.hover_since = now
            elif (
                not self.hover_reported
                and now - self.hover_since >= HOVER_CONFIRMATION_S
            ):
                self.hover_reported = True
                self.get_logger().info(
                    'ПОЛОЖЕНИЕ УДЕРЖИВАЕТСЯ: XYZ и скорости в пределах допуска.'
                )
        else:
            self.hover_since = None
            self.hover_reported = False

        if self.sent_count % 20 == 0:
            self.get_logger().info(
                f'Setpoint #{self.sent_count}: '
                f'N={x:.2f}, E={y:.2f}, D={z:.2f}, '
                f'yaw={math.degrees(yaw):.1f}° | '
                f'ошибка XY={horizontal_error:.3f} м, '
                f'ошибка Z={vertical_error:.3f} м, '
                f'скорость XY={horizontal_speed:.3f} м/с, '
                f'скорость Z={vertical_speed:.3f} м/с'
            )


def main(args=None):
    rclpy.init(args=args)
    node = OffboardHeartbeat()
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
