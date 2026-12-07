#!/usr/bin/env python3
"""One straight 11 m inspection pass, return to launch point, and auto-land.

The already-running offboard_heartbeat node consumes /mission/target_pose in
PX4 local NED and continuously sends the setpoints to PX4.

Automatic sequence after PX4 is armed, in Offboard, and has fresh telemetry:
  1. climb from the initial ~0.5 m hover to ~1.5 m AGL;
  2. continue object recognition at ~1.5 m without blocking the route;
  3. immediately climb to ~2.0 m AGL after reaching ~1.5 m;
  4. immediately fly straight 11 m without waiting for four objects;
  5. return to launch XY at ~2.0 m AGL;
  6. switch PX4 to AUTO_LAND at the returned launch position;
  7. wait for PX4 landed detection and disarm confirmation.

This node does not arm or manually switch to Offboard. It switches PX4 to AUTO_LAND
only after the route has returned to the launch point.
"""

import math
import time
import json
from enum import Enum

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (
    VehicleLocalPosition, VehicleStatus, VehicleAttitude,
    VehicleCommand, VehicleCommandAck, VehicleLandDetected,
)
from std_msgs.msg import Bool, String

FRAME = 'px4_local_ned'
TELEMETRY_TIMEOUT_S = 1.5
# VehicleStatus is published slowly in this PX4 setup (~0.22 Hz, about every 4.5 s).
# Keep a separate timeout with margin so a normal quiet interval is not mistaken for Offboard loss.
STATUS_TIMEOUT_S = 10.0
# offboard_heartbeat first lifts the vehicle about 0.5 m above its start point.
# From that stable hover, these increments correspond to roughly 1.5 m and 2.0 m AGL.
SCAN_CLIMB_FROM_HOVER_M = 1.0
CRUISE_CLIMB_FROM_HOVER_M = 1.5
PASS_DISTANCE_M = 11.0
ARRIVAL_XY_M = 0.20
ARRIVAL_Z_M = 0.15
ARRIVAL_SPEED_M_S = 0.15
SETTLE_S = 1.0
PHASE_TIMEOUT_S = 60.0


class Phase(Enum):
    WAITING = 'Ожидание готовности PX4'
    CLIMB_SCAN = 'Набор до высоты осмотра около 1.5 м'
    CLIMB_CRUISE = 'Дополнительный подъём до высоты около 2 м'
    OUTBOUND = 'Прямой пролёт 11 м'
    RETURN = 'Возврат к точке старта'
    LANDING = 'Автоматическая посадка PX4'
    COMPLETED = 'Посадка подтверждена PX4'
    HOLD = 'Удержание текущей позиции; требуется ручное решение'
    FAULT = 'Миссия остановлена из-за потери безопасных условий'


def yaw_from_px4(q):
    if q is None or len(q) != 4:
        raise ValueError('Некорректный PX4 quaternion')
    w, x, y, z = (float(v) for v in q)
    if not all(math.isfinite(v) for v in (w, x, y, z)):
        raise ValueError('PX4 quaternion содержит NaN/Inf')
    norm = math.sqrt(w*w + x*x + y*y + z*z)
    if norm < 1e-8:
        raise ValueError('Нулевой PX4 quaternion')
    w, x, y, z = (v / norm for v in (w, x, y, z))
    return math.atan2(2.0 * (w*z + x*y), 1.0 - 2.0 * (y*y + z*z))


def yaw_quaternion(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class StraightPassMission(Node):
    def __init__(self):
        super().__init__('mission_controller')
        self.position = None
        self.attitude = None
        self.status = None
        self.position_time = None
        self.attitude_time = None
        self.status_time = None

        self.phase = Phase.WAITING
        self.active = False
        self.home = None  # (north, east, down, yaw)
        self.scan_z = None
        self.cruise_z = None
        self.outbound = None  # (north, east)
        self.phase_started = None
        self.settled_since = None
        self.start_consumed = False
        self.landed = False
        self.landing_started = None
        self.land_command_sent = False
        self.land_command_acknowledged = False
        self.land_command_rejected = False
        self.land_mode_confirmed = False
        self.landing_warning_sent = False
        # Автоматически начинаем последовательность, когда PX4 готов.
        # На ~1.5 м фронтальная камера продолжает распознавание параллельно;
        # маршрут не ждёт ни первого, ни четырёх обнаружений.
        self.pending_start = False  # Запуск только по кнопке веб-приложения (/mission/start).
        self.detected_objects = set()
        self.last_wait_log = 0.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(VehicleLocalPosition,
            '/fmu/out/vehicle_local_position_v1', self.position_cb, qos)
        self.create_subscription(VehicleAttitude,
            '/fmu/out/vehicle_attitude', self.attitude_cb, qos)
        self.create_subscription(VehicleStatus,
            '/fmu/out/vehicle_status_v1', self.status_cb, qos)
        self.create_subscription(VehicleLandDetected,
            '/fmu/out/vehicle_land_detected', self.land_detected_cb, qos)
        self.create_subscription(VehicleCommandAck,
            '/fmu/out/vehicle_command_ack', self.vehicle_command_ack_cb, qos)
        self.create_subscription(String, '/insulators', self.insulators_cb, 10)
        self.create_subscription(Bool, '/mission/start', self.start_cb, 10)
        self.create_subscription(Bool, '/mission/abort', self.abort_cb, 10)

        self.target_pub = self.create_publisher(PoseStamped, '/mission/target_pose', 10)
        self.status_pub = self.create_publisher(String, '/mission/status', 10)
        self.vehicle_command_pub = self.create_publisher(
            VehicleCommand, '/fmu/in/vehicle_command', qos
        )
        self.timer = self.create_timer(0.1, self.control_loop)
        self.publish_status()
        self.get_logger().info(
            'Контроллер 11 м запущен. Ожидаю /mission/start. После готовности PX4: подъём до ~1.5 м → '
            'распознавание объектов без блокировки → подъём до ~2 м → автоматический пролёт 11 м '
            '→ возврат → автоматическая посадка PX4. Ожидания объектов нет.'
        )

    def insulators_cb(self, msg):
        try:
            payload = json.loads(msg.data)
            tower_id = str(payload.get('tower_id', '')).strip()
            items = payload.get('insulators', [])
            if not tower_id or not isinstance(items, list):
                return
            previous_count = len(self.detected_objects)
            for item in items:
                if not isinstance(item, dict) or item.get('number') is None:
                    continue
                self.detected_objects.add((tower_id, str(item['number'])))
            current_count = len(self.detected_objects)
            if current_count > previous_count:
                self.get_logger().info(
                    f'Обнаружено уникальных объектов: {current_count}.'
                )
        except (json.JSONDecodeError, TypeError, ValueError) as exc:
            self.get_logger().warning(f'Не удалось разобрать /insulators: {exc}')

    def position_cb(self, msg):
        self.position = msg
        self.position_time = time.monotonic()

    def attitude_cb(self, msg):
        self.attitude = msg
        self.attitude_time = time.monotonic()

    def status_cb(self, msg):
        # VehicleStatus is a state message. A quiet interval in this topic
        # does not by itself prove that Offboard was lost. React to an explicit
        # state transition reported by PX4.
        previous_nav_state = (
            self.status.nav_state if self.status is not None else None
        )
        self.status = msg
        self.status_time = time.monotonic()

        if (self.phase == Phase.LANDING
                and msg.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND
                and not self.land_mode_confirmed):
            self.land_mode_confirmed = True
            self.get_logger().info('PX4 подтвердил активный режим AUTO_LAND.')

        if self.active and msg.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            self.stop_with_fault(
                f'PX4 сообщил о выходе из Offboard (nav_state={msg.nav_state})'
            )
            return

        if self.active and msg.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self.stop_with_fault(
                f'PX4 сообщил о снятии ARM (arming_state={msg.arming_state})'
            )
            return

        if previous_nav_state != msg.nav_state:
            self.get_logger().info(
                f'Состояние PX4 обновлено: nav_state={msg.nav_state}, '
                f'arming_state={msg.arming_state}'
            )

    def land_detected_cb(self, msg):
        previous = self.landed
        self.landed = bool(msg.landed)
        if self.phase == Phase.LANDING and self.landed and not previous:
            self.get_logger().info('PX4 подтвердил касание земли (VehicleLandDetected.landed=true).')

    def vehicle_command_ack_cb(self, msg):
        # The web dashboard also requests OFFBOARD via DO_SET_MODE. Only treat
        # the matching ACK as a landing acknowledgement once LAND was sent.
        if self.phase != Phase.LANDING or not self.land_command_sent:
            return
        if msg.command != VehicleCommand.VEHICLE_CMD_DO_SET_MODE:
            return
        if msg.result in (
            VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED,
            VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS,
        ):
            if not self.land_command_acknowledged:
                self.get_logger().info(
                    'PX4 подтвердил запрос режима AUTO_LAND; ожидаю landed=true и DISARMED.'
                )
            self.land_command_acknowledged = True
        else:
            self.land_command_rejected = True
            self.get_logger().error(
                f'PX4 отклонил запрос AUTO_LAND (DO_SET_MODE): result={msg.result}, '
                f'result_param1={msg.result_param1}, result_param2={msg.result_param2}'
            )

    def start_auto_landing(self, reason: str = "Маршрут завершён"):
        # Called after route completion at home or after an operator STOP at
        # the current position. PX4 takes over and performs the landing.
        command = VehicleCommand()
        command.timestamp = self.get_clock().now().nanoseconds // 1000
        # PX4 Commander implements `commander mode auto:land` as
        # MAV_CMD_DO_SET_MODE with custom mode enabled, AUTO main mode (4),
        # and AUTO_LAND submode (6). Unlike NAV_LAND, this explicitly lands
        # at the vehicle's current position when the mode is engaged; no
        # global latitude/longitude coordinates are supplied.
        command.command = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
        command.param1 = 1.0  # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        command.param2 = 4.0  # PX4_CUSTOM_MAIN_MODE_AUTO
        command.param3 = 6.0  # PX4_CUSTOM_SUB_MODE_AUTO_LAND
        command.param4 = 0.0
        command.param5 = 0.0
        command.param6 = 0.0
        command.param7 = 0.0
        command.target_system = 1
        command.target_component = 1
        command.source_system = 1
        command.source_component = 1
        command.confirmation = 0
        command.from_external = True

        # Сначала отключаем сопровождение Offboard-миссии, чтобы callback
        # состояния PX4 не счёл штатный переход в Land ошибкой маршрута.
        self.active = False
        self.pending_start = False
        self.phase = Phase.LANDING
        self.landing_started = time.monotonic()
        self.publish_status()
        self.land_command_sent = True
        self.vehicle_command_pub.publish(command)
        self.get_logger().info(
            f'{reason}: запрошен режим PX4 AUTO_LAND через DO_SET_MODE '
            '(AUTO=4, LAND=6) в текущей точке старта. Жду landed=true и Disarmed.'
        )

    def monitor_landing(self):
        if self.phase != Phase.LANDING:
            return
        if self.landed and self.status is not None and (
            self.status.arming_state == VehicleStatus.ARMING_STATE_DISARMED
        ):
            self.phase = Phase.COMPLETED
            self.publish_status()
            self.get_logger().info(
                'ПОЛНАЯ АВТОМАТИЧЕСКАЯ ПОСАДКА ЗАВЕРШЕНА: '
                'PX4 подтвердил landed=true и Disarmed.'
            )
            return
        if (self.landing_started is not None
                and time.monotonic() - self.landing_started > 90.0
                and not self.landing_warning_sent):
            self.landing_warning_sent = True
            self.get_logger().error(
                'PX4 не подтвердил полную посадку за 90 с. '
                'Не останавливай PX4/Offboard heartbeat; проверь состояние в Gazebo и PX4.'
            )

    def telemetry_fresh(self):
        now = time.monotonic()
        p = self.position
        return bool(
            p is not None and self.position_time is not None
            and now - self.position_time <= TELEMETRY_TIMEOUT_S
            and p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid
            and self.attitude is not None and self.attitude_time is not None
            and now - self.attitude_time <= TELEMETRY_TIMEOUT_S
        )

    def offboard(self):
        # Do not expire a confirmed navigation state just because PX4 did not
        # publish another identical VehicleStatus message during the timeout.
        return bool(
            self.status is not None
            and self.status_time is not None
            and time.monotonic() - self.status_time <= STATUS_TIMEOUT_S
            and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        )

    def armed(self):
        # ARM/Disarm transitions are checked from each new VehicleStatus sample.
        return bool(
            self.status is not None
            and self.status_time is not None
            and time.monotonic() - self.status_time <= STATUS_TIMEOUT_S
            and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        )

    def start_cb(self, msg):
        # The web dashboard requests start only after Offboard and ARM are confirmed.
        if msg.data and not self.start_consumed:
            self.pending_start = True
            self.get_logger().info('Получена команда старта; ожидаю готовности PX4 и стабилизации зависания.')
        elif not msg.data and not self.active and not self.start_consumed:
            self.pending_start = False
            self.get_logger().warning('Ожидающий запуск отменён веб-панелью.')

    def try_start_when_ready(self):
        if not self.pending_start or self.start_consumed or self.active:
            return
        if self.phase in (Phase.COMPLETED, Phase.FAULT, Phase.HOLD, Phase.LANDING):
            return
        now = time.monotonic()
        reasons = []
        if not self.telemetry_fresh(): reasons.append('нет свежей валидной позиции/ориентации')
        if not self.armed(): reasons.append('PX4 не подтвердил ARM')
        if not self.offboard(): reasons.append('PX4 не подтвердил Offboard')
        if not reasons:
            p = self.position
            speed_xy = math.hypot(float(p.vx), float(p.vy))
            speed_z = abs(float(p.vz))
            if float(p.z) > -0.25: reasons.append('высота менее 0.25 м над точкой отсчёта')
            if speed_xy > 0.20 or speed_z > 0.15: reasons.append('дрон ещё не стабилизировал зависание')
        if reasons:
            if now - self.last_wait_log >= 2.0:
                self.get_logger().info('Жду готовности: ' + '; '.join(reasons))
                self.last_wait_log = now
            return
        p = self.position
        try:
            yaw = yaw_from_px4(self.attitude.q)
        except ValueError as exc:
            self.get_logger().warning(f'Жду корректную ориентацию PX4: {exc}')
            return

        home_n = float(p.x)
        home_e = float(p.y)
        home_d = float(p.z)
        self.home = (home_n, home_e, home_d, yaw)
        # При старте offboard_heartbeat уже удерживает дрон примерно на 0.5 м.
        # Поэтому +1.0 м от этой точки даёт около 1.5 м AGL для первичного
        # распознавания, а +1.5 м — около 2.0 м AGL для пролёта.
        self.scan_z = home_d - SCAN_CLIMB_FROM_HOVER_M
        self.cruise_z = home_d - CRUISE_CLIMB_FROM_HOVER_M
        # PX4 local NED: yaw=0 points north (+N); yaw=+pi/2 points east (+E).
        self.outbound = (
            home_n + PASS_DISTANCE_M * math.cos(yaw),
            home_e + PASS_DISTANCE_M * math.sin(yaw),
        )
        self.start_consumed = True
        self.pending_start = False
        self.active = True
        self.enter_phase(Phase.CLIMB_SCAN)
        self.get_logger().info(
            f'Миссия начата. Старт N={home_n:.2f}, E={home_e:.2f}; '
            f'курс={math.degrees(yaw):.1f}°; первичная высота около 1.5 м AGL, '
            f'высота пролёта около 2.0 м AGL; '
            f'конец пролёта N={self.outbound[0]:.2f}, E={self.outbound[1]:.2f} '
            f'(ровно {PASS_DISTANCE_M:.1f} м по горизонтали).'
        )

    def abort_cb(self, msg):
        if not msg.data or self.phase in (Phase.LANDING, Phase.COMPLETED):
            return
        # Use the last PX4 state sample here rather than the stricter start
        # freshness helper: VehicleStatus in this SITL is published about every
        # 4.5 s, and STOP must not silently turn into HOLD during a quiet interval.
        is_armed = bool(
            self.status is not None
            and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
        )
        if not is_armed:
            self.pending_start = False
            self.active = False
            self.get_logger().warning('Запрос STOP получен до ARM: запуск отменён, посадка не требуется.')
            self.publish_status()
            return
        # STOP is a normal mission action: stop publishing route targets and
        # ask PX4 to land at the current position. It is not a force-disarm.
        self.get_logger().warning('Получен STOP из веб-панели: запрашиваю штатный AUTO_LAND.')
        self.start_auto_landing(reason='Остановка запрошена оператором из веб-приложения')

    def enter_phase(self, phase):
        self.phase = phase
        self.phase_started = time.monotonic()
        self.settled_since = None
        self.publish_status()
        self.get_logger().info(phase.value)

    def publish_status(self):
        msg = String()
        msg.data = self.phase.value
        self.status_pub.publish(msg)

    def publish_target(self, target):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = FRAME
        msg.pose.position.x = float(target[0])
        msg.pose.position.y = float(target[1])
        msg.pose.position.z = float(target[2])
        qx, qy, qz, qw = yaw_quaternion(float(target[3]))
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        msg.pose.orientation.w = qw
        self.target_pub.publish(msg)

    def reached(self, target):
        if not self.telemetry_fresh():
            return False
        p = self.position
        e_xy = math.hypot(float(p.x) - target[0], float(p.y) - target[1])
        e_z = abs(float(p.z) - target[2])
        v_xy = math.hypot(float(p.vx), float(p.vy))
        v_z = abs(float(p.vz))
        return e_xy <= ARRIVAL_XY_M and e_z <= ARRIVAL_Z_M and v_xy <= ARRIVAL_SPEED_M_S and v_z <= ARRIVAL_SPEED_M_S

    def phase_complete(self, target, now):
        if self.reached(target):
            if self.settled_since is None:
                self.settled_since = now
            return now - self.settled_since >= SETTLE_S
        self.settled_since = None
        return False

    def hold_current(self, reason):
        if self.telemetry_fresh():
            try:
                yaw = yaw_from_px4(self.attitude.q)
                p = self.position
                self.publish_target((float(p.x), float(p.y), float(p.z), yaw))
            except ValueError:
                pass
        self.active = False
        self.phase = Phase.HOLD
        self.get_logger().error(reason + '; отправлена цель удержания, посадка не выполняется.')
        self.publish_status()

    def stop_with_fault(self, reason):
        self.active = False
        self.phase = Phase.FAULT
        self.get_logger().error('МИССИЯ ОСТАНОВЛЕНА: ' + reason)
        self.publish_status()

    def control_loop(self):
        if self.phase == Phase.LANDING:
            self.monitor_landing()
            return
        if not self.active:
            self.try_start_when_ready()
            if not self.active:
                return
        if not self.offboard():
            self.stop_with_fault('Последнее состояние PX4 не подтверждает Offboard')
            return
        if not self.telemetry_fresh():
            self.stop_with_fault('Телеметрия PX4 устарела или невалидна')
            return
        now = time.monotonic()
        # На высоте осмотра распознавание работает параллельно и не блокирует маршрут.
        if (self.phase_started is not None
                and now - self.phase_started > PHASE_TIMEOUT_S):
            self.hold_current(f'Превышено время этапа {self.phase.value}')
            return

        hn, he, hd, yaw = self.home
        if self.phase == Phase.CLIMB_SCAN:
            target = (hn, he, self.scan_z, yaw)
            self.publish_target(target)
            if self.phase_complete(target, now):
                self.get_logger().info(
                    f'Достигнута высота около 1.5 м. Распознано объектов: '
                    f'{len(self.detected_objects)}. Распознавание продолжится '
                    'параллельно; без ожидания сразу поднимаюсь до 2 м.'
                )
                self.enter_phase(Phase.CLIMB_CRUISE)
        elif self.phase == Phase.CLIMB_CRUISE:
            target = (hn, he, self.cruise_z, yaw)
            self.publish_target(target)
            if self.phase_complete(target, now):
                self.get_logger().info(
                    'Достигнута высота около 2 м. Начинаю прямой пролёт на 11 м.'
                )
                self.enter_phase(Phase.OUTBOUND)
        elif self.phase == Phase.OUTBOUND:
            target = (self.outbound[0], self.outbound[1], self.cruise_z, yaw)
            self.publish_target(target)
            if self.phase_complete(target, now):
                self.enter_phase(Phase.RETURN)
        elif self.phase == Phase.RETURN:
            target = (hn, he, self.cruise_z, yaw)
            self.publish_target(target)
            if self.phase_complete(target, now):
                self.start_auto_landing()


def main(args=None):
    rclpy.init(args=args)
    node = StraightPassMission()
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
