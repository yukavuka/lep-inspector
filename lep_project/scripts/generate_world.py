import json
import math
import random
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent.parent
WORLD_IN = ROOT / "worlds" / "lep-world.sdf"
WORLD_OUT = ROOT / "worlds" / "generated-lep-world.sdf"
REFERENCE_OUT = ROOT / "worlds" / "lep-reference.json"
MODEL_DIR = ROOT / "models" / "lr-models"

# Временные границы карты. При создании ArUco-карты их нужно будет согласовать.
MAP_HALF_SIZE = 7.0
INSULATOR_LENGTH = 0.15
WIRE_RADIUS = 0.006

# Координаты четырёх изоляторов относительно центра опоры.
# Сохранены по существующей расстановке в lep-world.sdf.
INSULATOR_LAYOUT = {
    1: (0.6, 0.0, 1.145),
    2: (-0.6, 0.0, 1.145),
    3: (-0.6, 0.0, 0.840),
    4: (0.6, 0.0, 0.840),
}

MODELS = {
    "black": "isolator-black",
    "brown": "isolator-brown",
    "red": "isolator-red",
}

STATES = {
    "black": "healthy",
    "brown": "wear",
    "red": "defect",
}


def pose_text(*values):
    return " ".join(f"{value:.6f}" for value in values)


def rotate_xy(cx, cy, dx, dy, yaw):
    x = cx + dx * math.cos(yaw) - dy * math.sin(yaw)
    y = cy + dx * math.sin(yaw) + dy * math.cos(yaw)
    return x, y


def add_include(model_path, name, pose):
    element = ET.Element("include")
    ET.SubElement(element, "uri").text = f"model://{model_path.name}"
    ET.SubElement(element, "name").text = name
    ET.SubElement(element, "pose").text = pose_text(*pose)
    return element


def add_wire(name, start, end):
    x1, y1, z1 = start
    x2, y2, z2 = end
    dx, dy, dz = x2 - x1, y2 - y1, z2 - z1
    length = math.sqrt(dx * dx + dy * dy + dz * dz)
    if length <= 0:
        raise ValueError(f"Нулевая длина провода: {name}")

    # В SDF цилиндр направлен вдоль локальной оси Z.
    yaw = math.atan2(dy, dx)
    pitch = math.atan2(math.hypot(dx, dy), dz)

    model = ET.Element("model", {"name": name})
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = pose_text(
        (x1 + x2) / 2,
        (y1 + y2) / 2,
        (z1 + z2) / 2,
        0,
        pitch,
        yaw,
    )
    link = ET.SubElement(model, "link", {"name": "link"})
    visual = ET.SubElement(link, "visual", {"name": "visual"})
    geometry = ET.SubElement(visual, "geometry")
    cylinder = ET.SubElement(geometry, "cylinder")
    ET.SubElement(cylinder, "radius").text = str(WIRE_RADIUS)
    ET.SubElement(cylinder, "length").text = f"{length:.6f}"
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = "0.15 0.15 0.15 1"
    ET.SubElement(material, "diffuse").text = "0.15 0.15 0.15 1"
    return model


def main():
    if not WORLD_IN.is_file():
        raise FileNotFoundError(f"Не найден исходный мир: {WORLD_IN}")

    for model_name in ["lep-tower", *MODELS.values()]:
        model_sdf = MODEL_DIR / model_name / "model.sdf"
        if not model_sdf.is_file():
            raise FileNotFoundError(f"Не найдена модель: {model_sdf}")

    tree = ET.parse(WORLD_IN)
    root = tree.getroot()
    world = root.find("world")
    if world is None:
        raise ValueError("В SDF не найден элемент <world>")

    # Удаляем только тестовую опору и изоляторы; остальные include сохраняем.
    for element in list(world):
        if element.tag != "include":
            continue
        uri = element.findtext("uri", default="")
        if "lep-tower" in uri or "isolator-" in uri:
            world.remove(element)

    insert_index = next(
        (i for i, element in enumerate(world) if element.tag == "light"),
        len(world),
    )

    def insert(element):
        nonlocal insert_index
        world.insert(insert_index, element)
        insert_index += 1

    rng = random.Random()
    total_distance = rng.uniform(5.0, 10.0)
    first_span = rng.uniform(1.0, total_distance - 1.0)
    span_distances = (first_span, total_distance - first_span)
    line_angle = rng.uniform(0.0, 2.0 * math.pi)
    tower_yaw = line_angle + math.pi / 2

    center_x = rng.uniform(-1.0, 1.0)
    center_y = rng.uniform(-1.0, 1.0)
    start_x = center_x - total_distance / 2 * math.cos(line_angle)
    start_y = center_y - total_distance / 2 * math.sin(line_angle)

    tower_positions = []
    along_line = 0.0
    for index in range(3):
        x = start_x + along_line * math.cos(line_angle)
        y = start_y + along_line * math.sin(line_angle)
        tower_positions.append((x, y))
        if index < 2:
            along_line += span_distances[index]

    colors = ["black", "brown", "red"]
    colors.extend(rng.choice(tuple(MODELS)) for _ in range(9))
    rng.shuffle(colors)

    reference = {
        "map_bounds_m": {
            "x": [-MAP_HALF_SIZE, MAP_HALF_SIZE],
            "y": [-MAP_HALF_SIZE, MAP_HALF_SIZE],
        },
        "total_distance_m": round(total_distance, 3),
        "towers": [],
        "wires": [],
    }

    tower_model_path = MODEL_DIR / "lep-tower"
    insulators_by_tower = []

    for tower_index, (tower_x, tower_y) in enumerate(tower_positions, start=1):
        tower_id = f"tower_{tower_index}"
        insert(add_include(
            tower_model_path,
            tower_id,
            (tower_x, tower_y, 0.0, 0.0, 0.0, tower_yaw),
        ))

        tower_record = {
            "tower_id": tower_id,
            "base_center": {"x": round(tower_x, 4), "y": round(tower_y, 4)},
            "front_direction_yaw_rad": round(tower_yaw, 6),
            "insulators": [],
        }
        current_insulators = {}

        for number in range(1, 5):
            dx, dy, z = INSULATOR_LAYOUT[number]
            x, y = rotate_xy(tower_x, tower_y, dx, dy, tower_yaw)
            color = colors[(tower_index - 1) * 4 + number - 1]
            model_path = MODEL_DIR / MODELS[color]
            insulator_name = f"{tower_id}_insulator_{number}"

            insert(add_include(
                model_path,
                insulator_name,
                (x, y, z, 0.0, 0.0, tower_yaw),
            ))

            # Провода крепятся к нижним точкам изоляторов.
            current_insulators[number] = (x, y, z - INSULATOR_LENGTH / 2)
            tower_record["insulators"].append({
                "number": number,
                "color": color,
                "state": STATES[color],
            })

        insulators_by_tower.append(current_insulators)
        reference["towers"].append(tower_record)

    # Два пролёта, по четыре провода в каждом.
    for span_index in range(2):
        for number in range(1, 5):
            start = insulators_by_tower[span_index][number]
            end = insulators_by_tower[span_index + 1][number]
            wire_name = f"wire_span_{span_index + 1}_insulator_{number}"
            insert(add_wire(wire_name, start, end))
            reference["wires"].append({
                "name": wire_name,
                "from": f"tower_{span_index + 1}_insulator_{number}",
                "to": f"tower_{span_index + 2}_insulator_{number}",
            })

    ET.indent(tree, space="  ")
    tree.write(WORLD_OUT, encoding="utf-8", xml_declaration=True)
    REFERENCE_OUT.write_text(
        json.dumps(reference, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )

    print(f"Мир создан: {WORLD_OUT}")
    print(f"Эталонные данные: {REFERENCE_OUT}")
    print("Опор: 3 | Изоляторов: 12 | Проводов: 8")
    print("В каждом мире гарантированы black, brown и red.")


if __name__ == "__main__":
    main()
