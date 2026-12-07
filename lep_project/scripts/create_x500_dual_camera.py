from __future__ import annotations

import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

HOME = Path.home()
PROJECT = HOME / "lep_project"
PX4_MODELS = HOME / "PX4-Autopilot" / "Tools" / "simulation" / "gz" / "models"
DEST_ROOT = PROJECT / "models" / "lr-models"

CAMERAS = [
    {
        "source": PX4_MODELS / "OakD-Lite",
        "dest_name": "front-camera",
        "model_name": "front_camera_model",
        "link_name": "front_camera_link",
        "sensor_names": {"IMX214"},
        "remove_sensor": "StereoOV7251",
        "pose": ".12 .03 .242 0 0 0",
        "joint_name": "FrontCameraJoint",
    },
    {
        "source": PX4_MODELS / "mono_cam",
        "dest_name": "down-camera",
        "model_name": "down_camera_model",
        "link_name": "down_camera_link",
        "sensor_names": {"imager"},
        "remove_sensor": None,
        "pose": "0 0 .10 0 1.5707 0",
        "joint_name": "DownCameraJoint",
    },
]


def require(condition: bool, message: str) -> None:
    if not condition:
        raise RuntimeError(message)


def rewrite_camera_model(spec: dict) -> Path:
    source = spec["source"]
    destination = DEST_ROOT / spec["dest_name"]
    require(source.is_dir(), f"Не найдена исходная модель: {source}")
    require((source / "model.sdf").is_file(), f"Нет model.sdf: {source}")
    require(not destination.exists(), f"Папка уже существует, не перезаписываю: {destination}")

    shutil.copytree(source, destination)
    sdf_path = destination / "model.sdf"
    config_path = destination / "model.config"

    tree = ET.parse(sdf_path)
    root = tree.getroot()
    model = root.find("model")
    require(model is not None, f"В {sdf_path} нет элемента <model>")
    model.set("name", spec["model_name"])

    links = model.findall("link")
    require(len(links) == 1, f"Ожидалась одна ссылка <link> в {sdf_path}, найдено: {len(links)}")
    link = links[0]
    old_link_name = link.get("name")
    require(old_link_name == "camera_link", f"Неожиданное имя link в {sdf_path}: {old_link_name}")
    link.set("name", spec["link_name"])

    removed = 0
    for sensor in list(link.findall("sensor")):
        if sensor.get("name") == spec["remove_sensor"]:
            link.remove(sensor)
            removed += 1
    if spec["remove_sensor"]:
        require(removed == 1, f"Не найден ожидаемый лишний сенсор {spec['remove_sensor']} в {sdf_path}")

    found_sensor_names = {sensor.get("name") for sensor in link.findall("sensor")}
    require(spec["sensor_names"].issubset(found_sensor_names),
            f"Не найдены ожидаемые сенсоры в {sdf_path}: {spec['sensor_names']}; найдено: {found_sensor_names}")

    for frame in link.findall(".//gz_frame_id"):
        frame.text = spec["link_name"]

    old_folder = "OakD-Lite" if spec["dest_name"] == "front-camera" else "mono_cam"
    for uri in link.findall(".//uri"):
        if uri.text:
            uri.text = uri.text.replace(f"model://{old_folder}/", f"model://{spec['dest_name']}/")

    ET.indent(tree, space="  ")
    tree.write(sdf_path, encoding="UTF-8", xml_declaration=True)

    if config_path.exists():
        config_tree = ET.parse(config_path)
        config_root = config_tree.getroot()
    else:
        config_root = ET.Element("model")
        config_tree = ET.ElementTree(config_root)
        ET.SubElement(config_root, "version").text = "1.0"
        ET.SubElement(config_root, "sdf", {"version": "1.9"}).text = "model.sdf"

    name_element = config_root.find("name")
    if name_element is None:
        name_element = ET.SubElement(config_root, "name")
    name_element.text = spec["dest_name"]
    description = config_root.find("description")
    if description is None:
        description = ET.SubElement(config_root, "description")
    description.text = f"Project copy of PX4 {old_folder}, with unique link/frame names"
    ET.indent(config_tree, space="  ")
    config_tree.write(config_path, encoding="UTF-8", xml_declaration=True)

    ET.parse(sdf_path)
    ET.parse(config_path)
    return destination


def make_wrapper() -> Path:
    destination = DEST_ROOT / "x500_dual_cam"
    require(not destination.exists(), f"Папка уже существует, не перезаписываю: {destination}")
    destination.mkdir(parents=True)

    root = ET.Element("sdf", {"version": "1.9"})
    model = ET.SubElement(root, "model", {"name": "x500_dual_cam"})
    ET.SubElement(model, "self_collide").text = "false"

    include_base = ET.SubElement(model, "include", {"merge": "true"})
    ET.SubElement(include_base, "uri").text = "x500"

    for spec in CAMERAS:
        include = ET.SubElement(model, "include", {"merge": "true"})
        ET.SubElement(include, "uri").text = f"model://{spec['dest_name']}"
        ET.SubElement(include, "pose").text = spec["pose"]

        joint = ET.SubElement(model, "joint", {
            "name": spec["joint_name"],
            "type": "fixed",
        })
        ET.SubElement(joint, "parent").text = "base_link"
        ET.SubElement(joint, "child").text = spec["link_name"]
        ET.SubElement(joint, "pose", {"relative_to": "base_link"}).text = spec["pose"]

    tree = ET.ElementTree(root)
    ET.indent(tree, space="  ")
    sdf_path = destination / "model.sdf"
    tree.write(sdf_path, encoding="UTF-8", xml_declaration=True)

    config = ET.Element("model")
    ET.SubElement(config, "name").text = "x500_dual_cam"
    ET.SubElement(config, "version").text = "1.0"
    ET.SubElement(config, "sdf", {"version": "1.9"}).text = "model.sdf"
    ET.SubElement(config, "description").text = "PX4 X500 with a forward Oak-D RGB camera and a downward mono camera"
    config_tree = ET.ElementTree(config)
    ET.indent(config_tree, space="  ")
    config_tree.write(destination / "model.config", encoding="UTF-8", xml_declaration=True)

    ET.parse(sdf_path)
    ET.parse(destination / "model.config")
    return destination


def main() -> int:
    require(PROJECT.is_dir(), f"Не найдена папка проекта: {PROJECT}")
    require((DEST_ROOT / "lep-tower").is_dir(), f"Не найдена папка моделей проекта: {DEST_ROOT}")
    require(PX4_MODELS.is_dir(), f"Не найдена папка моделей PX4: {PX4_MODELS}")

    output_paths = [DEST_ROOT / spec["dest_name"] for spec in CAMERAS]
    output_paths.append(DEST_ROOT / "x500_dual_cam")
    for path in output_paths:
        require(not path.exists(), f"Папка уже существует, не перезаписываю: {path}")

    created = []
    try:
        for spec in CAMERAS:
            path = DEST_ROOT / spec["dest_name"]
            created.append(path)
            rewrite_camera_model(spec)
        wrapper_path = DEST_ROOT / "x500_dual_cam"
        created.append(wrapper_path)
        make_wrapper()
    except Exception:
        for path in reversed(created):
            if path.exists():
                shutil.rmtree(path)
        raise

    print("Модель X500 с двумя камерами подготовлена.")
    for path in created:
        print(f"Создано: {path}")
    print("Передняя камера: IMX214 RGB, 1920x1080, 30 Hz.")
    print("Нижняя камера: imager, 1280x960, 30 Hz.")
    print("Неиспользуемый сенсор StereoOV7251 удалён из проектной копии передней камеры.")
    print("Оригинальные файлы PX4 не изменялись.")
    print("Следующим шагом будет добавить папку моделей проекта в GZ_SIM_RESOURCE_PATH и запустить проверку в Gazebo.")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as exc:
        print(f"Ошибка: {exc}", file=sys.stderr)
        raise SystemExit(1)
