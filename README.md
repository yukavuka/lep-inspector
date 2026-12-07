# LEP Inspector — ROS 2 / PX4 SITL / Gazebo

Проект виртуального квадрокоптера для обследования макета ЛЭП: генерация мира с тремя опорами, ArUco-карта, две камеры, распознавание цветов изоляторов, управление через веб-панель и публикация результатов в ROS 2.

**Текущий зафиксированный профиль полёта:** начальное зависание около 0,5 м → набор до примерно 1,5 м → набор до примерно 2 м → прямой пролёт 11 м → возврат в точку старта → AUTO_LAND. Это проверенный промежуточный маршрут, а не окончательная навигация от первой до третьей опоры.

## Содержимое репозитория

```text
lep-inspector/
├── lep_project/
│   ├── config/                 # генерируемая aruco_map.json
│   ├── models/lr-models/       # модели башни и трёх цветов изоляторов
│   ├── scripts/                # ArUco grid, random world, dual-camera setup
│   └── worlds/                 # base world и generated world
├── ros2_ws/src/
│   ├── camera_reader/          # ArUco localization + insulator detector
│   └── offboard_control/       # heartbeat, mission controller, web app
├── scripts/install_to_home.sh
└── docs/                       # архитектура и текущие ограничения
```

Камеры `front-camera`, `down-camera` и wrapper `x500_dual_cam` создаются скриптом из ресурсов PX4; сами исходные модели камеры не дублируются в репозитории. Полный PX4-Autopilot также не включён: он устанавливается отдельно.

## Требования

- Ubuntu 24.04 / WSL2 с WSLg;
- ROS 2 Jazzy и `colcon`;
- PX4-Autopilot с собранным `px4_sitl_default`;
- Gazebo Sim 8 и `ros_gz_bridge`;
- Micro XRCE-DDS Agent;
- Python-пакеты OpenCV с `cv2.aruco`, NumPy и Flask;
- пакет `px4_msgs`, собранный в `~/ros2_ws`.

Пример установки системных Python-зависимостей:

```bash
sudo apt update
sudo apt install -y python3-opencv python3-numpy python3-flask python3-colcon-common-extensions
```

ROS 2, PX4 и Gazebo устанавливаются по их официальным инструкциям; они не скачиваются этим репозиторием.

## 1. Клонирование

```bash
git clone https://github.com/<YOUR_GITHUB_USERNAME>/lep-inspector.git ~/lep-inspector
cd ~/lep-inspector
```

После публикации замените `<YOUR_GITHUB_USERNAME>` на имя владельца репозитория.

## 2. Установка в ожидаемые рабочие каталоги

Текущая конфигурация веб-панели ожидает контроллер по пути `~/ros2_ws/src/offboard_control/offboard_control/mission_controller.py`, а проект симулятора — в `~/lep_project`. Поэтому установщик раскладывает файлы в эти каталоги и сохраняет резервные копии совпадающих папок/файлов.

```bash
bash scripts/install_to_home.sh
```

Затем соберите ROS workspace:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

## 3. Сгенерировать ArUco-карту, модели камер и случайный мир

Скрипт ArUco создаёт 49 маркеров `DICT_4X4_50` сеткой 7×7, с шагом 2 м, сторона маркера 0,5 м и границами карты ±7 м. Он записывает `config/aruco_map.json`, модели `aruco_00`…`aruco_48` и базовый мир с этими маркерами.

```bash
source /opt/ros/jazzy/setup.bash
python3 ~/lep_project/scripts/generate_aruco_map.py
python3 ~/lep_project/scripts/create_x500_dual_camera.py
python3 ~/lep_project/scripts/generate_world.py
```

`create_x500_dual_camera.py` использует модели `OakD-Lite` и `mono_cam` из `~/PX4-Autopilot/Tools/simulation/gz/models`; оригиналы PX4 не изменяются.

`generate_world.py` добавляет к базовому миру три опоры, 12 изоляторов, восемь участков проводов и сохраняет эталон `worlds/lep-reference.json`. В каждом новом мире присутствуют все три цвета; остальные девять цветов выбираются случайно.

## 4. Запуск симуляции

Открой отдельные терминалы. Не запускай миссию, пока PX4 не показывает `Ready To Fly`, `Disarmed`, а дрон находится на земле.

### Терминал 1 — Gazebo

```bash
source /opt/ros/jazzy/setup.bash
export GZ_TRANSPORT_LOCALHOST_ONLY=1
export IGN_TRANSPORT_DISABLE_MULTICAST=1
export IGN_IP=127.0.0.1
export GZ_IP=127.0.0.1
export GZ_SIM_RESOURCE_PATH="$HOME/lep_project/models/lr-models:$HOME/PX4-Autopilot/Tools/simulation/gz/models:/opt/ros/jazzy/share"
gz sim -r ~/lep_project/worlds/generated-lep-world.sdf
```

### Терминал 2 — MicroXRCEAgent

```bash
source /opt/ros/jazzy/setup.bash
MicroXRCEAgent udp4 -p 8888
```

### Терминал 3 — PX4 SITL

```bash
cd ~/PX4-Autopilot
source /opt/ros/jazzy/setup.bash
export GZ_TRANSPORT_LOCALHOST_ONLY=1
export IGN_TRANSPORT_DISABLE_MULTICAST=1
export IGN_IP=127.0.0.1
export GZ_IP=127.0.0.1
PX4_GZ_MODEL_POSE="2.88434,5.25540,0,0,0,-2.07231" PX4_GZ_WORLD=empty PX4_GZ_STANDALONE=1 PX4_SYS_AUTOSTART=4001 PX4_SIM_MODEL=x500_dual_cam ./build/px4_sitl_default/bin/px4
```

### Терминал 4 — ROS–Gazebo bridge

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
export GZ_TRANSPORT_LOCALHOST_ONLY=1
export IGN_TRANSPORT_DISABLE_MULTICAST=1
export IGN_IP=127.0.0.1
export GZ_IP=127.0.0.1
ros2 run ros_gz_bridge parameter_bridge \
'/world/empty/model/x500_dual_cam_0/link/down_camera_link/sensor/imager/image@sensor_msgs/msg/Image[gz.msgs.Image' \
'/world/empty/model/x500_dual_cam_0/link/down_camera_link/sensor/imager/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo' \
'/world/empty/model/x500_dual_cam_0/link/front_camera_link/sensor/IMX214/image@sensor_msgs/msg/Image[gz.msgs.Image' \
'/world/empty/model/x500_dual_cam_0/link/front_camera_link/sensor/IMX214/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'
```

### Терминалы 5–6 — TF камер

Передняя камера:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run tf2_ros static_transform_publisher --x 0.12 --y 0.03 --z 0.242 --roll 0 --pitch 0 --yaw 0 --frame-id base_link --child-frame-id front_camera_link
```

Нижняя камера:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z -0.10 --roll 0 --pitch 1.5707 --yaw 0 --frame-id base_link --child-frame-id down_camera_link
```

### Терминал 7 — ArUco localization

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
PYTHONNOUSERSITE=1 python3 ~/ros2_ws/src/camera_reader/camera_reader/aruco_localization_node.py
```

### Терминал 8 — распознавание изоляторов

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
PYTHONNOUSERSITE=1 python3 ~/ros2_ws/src/camera_reader/camera_reader/insulator_detector.py
```

### Терминал 9 — Offboard heartbeat

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run offboard_control offboard_heartbeat
```

### Терминал 10 — веб-панель

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
python3 ~/ros2_ws/src/offboard_control/offboard_control/web/lep_web_app.py
```

Открой `http://localhost:8000`. Веб-панель сама запускает `mission_controller.py` при нажатии Start; отдельный терминал для контроллера не нужен.

## 5. Результаты и топики

- `/aruco/pose` — оценка позы дрона в `aruco_map`;
- `/aruco/visible_ids` — видимые ID маркеров;
- `/insulators` — результаты детектора;
- `/mission/start`, `/mission/abort`, `/mission/status`, `/mission/target_pose` — управление миссией;
- `/fmu/out/vehicle_local_position_v1`, `/fmu/out/vehicle_status_v1` — телеметрия PX4.

Пример просмотра результатов:

```bash
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 topic echo /insulators
```

## Важные ограничения текущей версии

- Полётный контроллер в этом репозитории — восстановленный прямой 11-метровый маршрут с возвратом и AUTO_LAND. Он **не** выполняет ещё требуемый маршрут по трём рассчитанным точкам осмотра опор.
- Точность координат оснований опор ≤0,2 м пока не подтверждена независимым сравнением с эталонными координатами.
- Детектор изоляторов может давать лишние обнаружения. Он восстановлен как ранее использовавшаяся версия, но его точность на всех 12 изоляторах не подтверждена.
- `experimental_tower_waypoint_builder.py` сохранён как экспериментальный узел расчёта точек; он не подключён к текущему 11-метровому контроллеру.
- Веб-панель отображает координаты опор только при наличии `base_center.x/y` в сообщениях `/insulators`; эталонный JSON не подставляется вместо измерений.
- Проект собран из сохранённых исходников и архивов проекта. Перед сдачей обязательны чистая проверка на целевой Ubuntu/WSL, тестовая миссия, проверка всех 12 результатов и запись требуемого видео.

## Формат сдачи

Для задания опубликуйте этот репозиторий на GitHub/GitLab (публично либо с доступом проверяющему `@bart02`), добавьте контакт для связи и приложите видео, где одновременно видны Gazebo, терминал с запущенным файлом, вывод `/insulators` и веб-панель.
