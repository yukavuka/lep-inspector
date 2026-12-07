import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class InsulatorDetector(Node):
    def __init__(self):
        super().__init__('insulator_detector')

        self.subscription = self.create_subscription(
            Image,
            '/world/empty/model/x500_dual_cam_0/link/front_camera_link/sensor/IMX214/image',
            self.image_callback,
            10
        )

        self.publisher = self.create_publisher(
            String,
            '/insulators',
            10
        )

        self.tower_number = 0
        self.last_plaque_time = 0.0
        self.current_tower_id = None

        # Накопленные результаты по каждой опоре.
        # До обнаружения всех четырёх номеров запись может дополняться.
        # После появления номеров 1, 2, 3 и 4 запись блокируется.
        self.tower_records = {}
        self.publish_index = 0
        # Требуем несколько последовательных кадров с одним номером и цветом,
        # чтобы одиночная цветовая помеха не попадала в итоговую запись.
        self.observation_streaks = {}
        self.results_path = Path.home() / 'ros2_ws' / 'insulator_results.json'

        self.colors = {
            'black': 'healthy',
            'brown': 'wear',
            'red': 'defect'
        }

        # Повторно публикуем накопленные записи, чтобы поздний подписчик
        # тоже мог получить данные каждой обнаруженной опоры.
        self.publish_timer = self.create_timer(0.5, self.publish_stored_results)

        self.get_logger().info(
            'Распознавание изоляторов запущено. '
            'Камера: front_camera. Топик: /insulators. '
            'Номера подтверждаются по 3 кадрам; полная запись фиксируется после обнаружения 1–4.'
        )

    def make_masks(self, hsv):
        # Красный цвет.
        red1 = cv2.inRange(
            hsv, np.array([0, 100, 40]), np.array([10, 255, 255])
        )
        red2 = cv2.inRange(
            hsv, np.array([170, 100, 40]), np.array([179, 255, 255])
        )
        red = cv2.bitwise_or(red1, red2)

        # Коричневый цвет: оттенок и насыщенность важнее яркости.
        brown = cv2.inRange(
            hsv, np.array([8, 70, 30]), np.array([35, 255, 190])
        )
        brown = cv2.bitwise_and(
            brown, cv2.bitwise_not(red)
        )

        # Чёрный: низкая яркость и низкая насыщенность.
        black = cv2.inRange(
            hsv, np.array([0, 0, 0]), np.array([179, 185, 105])
        )
        black = cv2.bitwise_and(
            black,
            cv2.bitwise_not(cv2.bitwise_or(red, brown))
        )

        # Синяя табличка.
        blue = cv2.inRange(
            hsv, np.array([90, 65, 40]), np.array([140, 255, 255])
        )

        return blue, {
            'black': black,
            'brown': brown,
            'red': red
        }

    def get_candidates(self, masks, image_shape):
        candidates = []
        image_height, image_width = image_shape[:2]
        kernel = np.ones((3, 3), np.uint8)

        for color, mask in masks.items():
            # У чёрных изоляторов маска часто соединяется с тёмными
            # проводами/элементами каркаса. Открытие 5x5 отделяет их
            # от тонких перемычек; для остальных цветов оставляем 3x3.
            open_kernel = (
                np.ones((5, 5), np.uint8)
                if color == 'black'
                else kernel
            )
            mask = cv2.morphologyEx(
                mask, cv2.MORPH_OPEN, open_kernel
            )
            mask = cv2.morphologyEx(
                mask, cv2.MORPH_CLOSE, kernel
            )

            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )

            for contour in contours:
                area = cv2.contourArea(contour)

                if area < 12 or area > 10000:
                    continue

                x, y, w, h = cv2.boundingRect(contour)

                if min(w, h) < 3:
                    continue

                if max(w / h, h / w) > 10:
                    continue

                # Не принимаем цветовые области, обрезанные краем кадра:
                # это часто фрагменты дальних объектов/проводов, а не изолятор.
                edge_margin = max(3, int(0.02 * min(image_width, image_height)))
                if (
                    x <= edge_margin or y <= edge_margin
                    or x + w >= image_width - edge_margin
                    or y + h >= image_height - edge_margin
                ):
                    continue

                candidates.append({
                    'color': color,
                    'center': (x + w / 2, y + h / 2),
                    'bbox': [int(x), int(y), int(w), int(h)],
                    'area': float(area)
                })

        return candidates

    def detect_insulators(self, plaque, candidates):
        x, y, w, h = plaque

        cx = x + w / 2
        cy = y + h / 2

        # Позиции оценены по перспективе фронтальной камеры.
        # Номера сохраняют заданную нумерацию вида спереди.
        # На текущем ракурсе передней камеры верхний ряд находится
        # примерно на 0.45 высоты таблички выше её центра; нижний —
        # ближе к центру таблички. Старое смещение -2.0*h для №1/2
        # уводило ожидаемые точки за верхнюю границу кадра.
        expected = {
            1: (cx + 2.65 * w, cy - 0.45 * h),  # верхний правый
            2: (cx - 2.65 * w, cy - 0.45 * h),  # верхний левый
            3: (cx - 2.65 * w, cy - 0.20 * h),  # нижний левый
            4: (cx + 2.65 * w, cy - 0.20 * h)   # нижний правый
        }

        results = []
        used = set()

        for number, (ex, ey) in expected.items():
            best = None
            best_score = float('inf')

            for i, candidate in enumerate(candidates):
                if i in used:
                    continue

                # Размерный фильтр: отсекаем дальние опоры.
                bw_px, bh_px = candidate['bbox'][2:4]
                area = candidate['area']

                # Размерные ограничения относительно синей таблички.
                # Для чёрных изоляторов делаем фильтр немного мягче:
                # при освещении Gazebo их видимая маска часто меньше и светлее.
                candidate_color = candidate['color']
                min_width_ratio = 0.25 if candidate_color == 'black' else 0.30
                min_area_ratio = 0.025 if candidate_color == 'black' else 0.035

                if bw_px < min_width_ratio * w:
                    continue
                if area < min_area_ratio * w * h:
                    continue

                # Не допускаем чрезмерно большие области каркаса,
                # но не отбрасываем низкие чёрные объекты только по высоте:
                # их контур может частично сливаться с подвесом.
                if bw_px > 1.25 * w or bh_px > 0.85 * h:
                    continue

                px, py = candidate['center']
                dx = (px - ex) / max(w, 1)
                dy = (py - ey) / max(h, 1)

                # Возвращаем исходное окно положения: более узкое окно
                # ошибочно отбрасывало реальные чёрные изоляторы на перспективе.
                if abs(dx) > 0.80 or abs(dy) > 0.70:
                    continue

                score = dx * dx + dy * dy

                if score < best_score:
                    best_score = score
                    best = (i, candidate)

            if best is None:
                continue

            index, candidate = best
            used.add(index)

            results.append({
                'number': number,
                'color': candidate['color'],
                'state': self.colors[candidate['color']],
                'center_px': [
                    round(candidate['center'][0], 1),
                    round(candidate['center'][1], 1)
                ],
                'confidence': round(
                    max(0.0, 1.0 - best_score / 2.0), 2
                )
            })

        return results


    def save_locked_results(self):
        """Сохраняет зафиксированные полные записи на диск."""
        locked = []
        for tower_id, record in self.tower_records.items():
            if not record['locked']:
                continue
            locked.append({
                'tower_id': tower_id,
                'base_center': record['base_center'],
                'front_visible': record['front_visible'],
                'insulators': [
                    record['insulators'][number]
                    for number in sorted(record['insulators'])
                ]
            })

        self.results_path.parent.mkdir(parents=True, exist_ok=True)
        temporary_path = self.results_path.with_suffix('.json.tmp')
        temporary_path.write_text(
            json.dumps({'towers': locked}, ensure_ascii=False, indent=2),
            encoding='utf-8'
        )
        temporary_path.replace(self.results_path)

    def publish_stored_results(self):
        """Публикует накопленные результаты по очереди, по одной опоре."""
        tower_ids = [
            tower_id for tower_id, record in self.tower_records.items()
            if record['insulators']
        ]
        if not tower_ids:
            return

        tower_id = tower_ids[self.publish_index % len(tower_ids)]
        self.publish_index += 1

        record = self.tower_records[tower_id]
        insulators = [
            record['insulators'][number]
            for number in sorted(record['insulators'])
        ]

        result = {
            'tower_id': tower_id,
            'base_center': record['base_center'],
            'front_visible': record['front_visible'],
            'insulators': insulators
        }

        message = String()
        message.data = json.dumps(result, ensure_ascii=False)
        self.publisher.publish(message)

    def image_callback(self, msg):
        try:
            if msg.encoding not in ('rgb8', 'bgr8'):
                self.get_logger().warning(
                    f'Неподдерживаемый формат: {msg.encoding}',
                    throttle_duration_sec=5.0
                )
                return

            image = np.frombuffer(
                msg.data, dtype=np.uint8
            ).reshape(msg.height, msg.step)

            image = image[:, :msg.width * 3].reshape(
                msg.height, msg.width, 3
            )

            if msg.encoding == 'rgb8':
                image = cv2.cvtColor(
                    image, cv2.COLOR_RGB2BGR
                )

            hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
            blue_mask, color_masks = self.make_masks(hsv)

            blue_mask = cv2.morphologyEx(
                blue_mask,
                cv2.MORPH_OPEN,
                np.ones((3, 3), np.uint8)
            )

            contours, _ = cv2.findContours(
                blue_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )

            plaques = []

            for contour in contours:
                area = cv2.contourArea(contour)

                if area < 25:
                    continue

                x, y, w, h = cv2.boundingRect(contour)

                if w < 5 or h < 5:
                    continue

                plaques.append((area, (x, y, w, h)))

            now = time.monotonic()

            if not plaques:
                return

            _, plaque = max(plaques, key=lambda item: item[0])

            if (
                self.current_tower_id is None
                or now - self.last_plaque_time > 8.0
            ):
                self.tower_number += 1
                self.current_tower_id = f'tower_{self.tower_number}'
                self.tower_records.setdefault(
                    self.current_tower_id,
                    {
                        'base_center': {'x': None, 'y': None},
                        'front_visible': True,
                        'insulators': {},
                        'locked': False
                    }
                )
                self.get_logger().info(
                    f'Начато накопление результатов для {self.current_tower_id}'
                )

            self.last_plaque_time = now
            record = self.tower_records[self.current_tower_id]

            # После фиксации четырёх номеров эту опору больше не меняем.
            if record['locked']:
                return

            record['front_visible'] = True
            candidates = self.get_candidates(color_masks, image.shape)
            detected = self.detect_insulators(plaque, candidates)

            # Принимаем объект только после трёх последовательных кадров,
            # где один и тот же номер имеет один и тот же цвет.
            detected_by_number = {int(item['number']): item for item in detected}
            for number in range(1, 5):
                key = (self.current_tower_id, number)
                item = detected_by_number.get(number)
                if item is None:
                    self.observation_streaks.pop(key, None)
                    continue

                previous_streak = self.observation_streaks.get(key)
                if previous_streak and previous_streak['color'] == item['color']:
                    count = previous_streak['count'] + 1
                    best_item = previous_streak['best_item']
                    if item['confidence'] > best_item['confidence']:
                        best_item = item
                else:
                    count = 1
                    best_item = item

                self.observation_streaks[key] = {
                    'color': item['color'],
                    'count': count,
                    'best_item': best_item
                }

                if count >= 3:
                    previous = record['insulators'].get(number)
                    if (
                        previous is None
                        or best_item['confidence'] > previous['confidence']
                    ):
                        record['insulators'][number] = best_item

            if set(record['insulators'].keys()) == {1, 2, 3, 4}:
                record['locked'] = True
                self.save_locked_results()
                self.get_logger().info(
                    f'{self.current_tower_id}: найдены все 4 изолятора; '
                    'результат записан в файл и зафиксирован'
                )

            if detected:
                found = ', '.join(
                    f"{item['number']}:{item['color']}"
                    for item in detected
                )
                self.get_logger().info(
                    f"{self.current_tower_id}: обнаружены {found}; "
                    f"накоплено {len(record['insulators'])}/4"
                )

        except Exception as error:
            self.get_logger().error(
                f'Ошибка распознавания: {error}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = InsulatorDetector()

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
