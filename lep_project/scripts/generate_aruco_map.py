#!/usr/bin/env python3
"""Generate the 7x7 ArUco floor grid and its Gazebo model assets.

Grid: IDs 0..48, DICT_4X4_50, marker side 0.5 m, centres from -6..+6 m
with 2 m spacing in both axes. This matches the map used by the project.
"""

from __future__ import annotations

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
MODEL_DIR = ROOT / "models" / "lr-models"
CONFIG_PATH = ROOT / "config" / "aruco_map.json"
WORLD_PATH = ROOT / "worlds" / "lep-world.sdf"
MARKER_SIZE_M = 0.5
GRID_COORDS = tuple(range(-6, 7, 2))
IMAGE_SIZE = 512
BORDER = 64


def marker_image(dictionary, marker_id: int) -> np.ndarray:
    """Return a black/white marker with a white quiet zone."""
    if hasattr(cv2.aruco, "generateImageMarker"):
        core = cv2.aruco.generateImageMarker(dictionary, marker_id, IMAGE_SIZE - 2 * BORDER)
    else:  # OpenCV API used by older ROS installations
        core = cv2.aruco.drawMarker(dictionary, marker_id, IMAGE_SIZE - 2 * BORDER)
    canvas = np.full((IMAGE_SIZE, IMAGE_SIZE), 255, dtype=np.uint8)
    canvas[BORDER:IMAGE_SIZE-BORDER, BORDER:IMAGE_SIZE-BORDER] = core
    return canvas


def write_marker_model(marker: dict, dictionary) -> None:
    model_name = marker["model"]
    model_path = MODEL_DIR / model_name
    texture_dir = model_path / "materials" / "textures"
    model_path.mkdir(parents=True, exist_ok=True)
    texture_dir.mkdir(parents=True, exist_ok=True)

    image_path = texture_dir / f"{model_name}.png"
    if not cv2.imwrite(str(image_path), marker_image(dictionary, marker["id"])):
        raise RuntimeError(f"Не удалось записать текстуру {image_path}")

    sdf = ET.Element("sdf", {"version": "1.9"})
    model = ET.SubElement(sdf, "model", {"name": model_name})
    ET.SubElement(model, "static").text = "true"
    link = ET.SubElement(model, "link", {"name": "link"})
    visual = ET.SubElement(link, "visual", {"name": "marker_visual"})
    ET.SubElement(visual, "pose").text = "0 0 0.003 0 0 0"
    geometry = ET.SubElement(visual, "geometry")
    plane = ET.SubElement(geometry, "plane")
    ET.SubElement(plane, "normal").text = "0 0 1"
    ET.SubElement(plane, "size").text = f"{MARKER_SIZE_M} {MARKER_SIZE_M}"
    material = ET.SubElement(visual, "material")
    pbr = ET.SubElement(material, "pbr")
    metal = ET.SubElement(pbr, "metal")
    ET.SubElement(metal, "albedo_map").text = f"model://{model_name}/materials/textures/{model_name}.png"
    ET.SubElement(metal, "roughness").text = "1.0"
    ET.SubElement(material, "ambient").text = "1 1 1 1"
    ET.SubElement(material, "diffuse").text = "1 1 1 1"

    ET.indent(sdf, space="  ")
    ET.ElementTree(sdf).write(model_path / "model.sdf", encoding="utf-8", xml_declaration=True)

    config = ET.Element("model")
    ET.SubElement(config, "name").text = model_name
    ET.SubElement(config, "version").text = "1.0"
    ET.SubElement(config, "sdf", {"version": "1.9"}).text = "model.sdf"
    ET.SubElement(config, "description").text = f"ArUco DICT_4X4_50 marker {marker['id']}"
    ET.indent(config, space="  ")
    ET.ElementTree(config).write(model_path / "model.config", encoding="utf-8", xml_declaration=True)


def main() -> None:
    MODEL_DIR.mkdir(parents=True, exist_ok=True)
    CONFIG_PATH.parent.mkdir(parents=True, exist_ok=True)
    WORLD_PATH.parent.mkdir(parents=True, exist_ok=True)

    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    markers = []
    for row, y in enumerate(GRID_COORDS):
        for col, x in enumerate(GRID_COORDS):
            marker_id = row * len(GRID_COORDS) + col
            marker = {
                "id": marker_id,
                "model": f"aruco_{marker_id:02d}",
                "x": float(x),
                "y": float(y),
                "z": 0.0,
                "yaw": 0.0,
            }
            markers.append(marker)
            write_marker_model(marker, dictionary)

    config = {
        "frame_id": "aruco_map",
        "dictionary": "DICT_4X4_50",
        "marker_size_m": MARKER_SIZE_M,
        "map_bounds_m": {"x": [-7.0, 7.0], "y": [-7.0, 7.0]},
        "markers": markers,
    }
    CONFIG_PATH.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8")

    # Base world holds the fixed ArUco grid. generate_world.py adds the random
    # towers, 12 insulators and 8 wire segments to this template.
    sdf = ET.Element("sdf", {"version": "1.9"})
    world = ET.SubElement(sdf, "world", {"name": "empty"})
    physics = ET.SubElement(world, "physics", {"name": "1ms", "type": "ode"})
    ET.SubElement(physics, "max_step_size").text = "0.001"
    ET.SubElement(physics, "real_time_factor").text = "1.0"
    scene = ET.SubElement(world, "scene")
    ET.SubElement(scene, "ambient").text = "0.4 0.4 0.4 1"
    ET.SubElement(scene, "background").text = "0.7 0.7 0.7 1"
    ET.SubElement(scene, "shadows").text = "true"
    light = ET.SubElement(world, "light", {"name": "sun", "type": "directional"})
    ET.SubElement(light, "pose").text = "0 0 10 0 0 0"
    ET.SubElement(light, "cast_shadows").text = "true"
    ET.SubElement(light, "direction").text = "-0.5 0.1 -0.9"
    ET.SubElement(light, "diffuse").text = "0.8 0.8 0.8 1"
    ET.SubElement(light, "specular").text = "0.2 0.2 0.2 1"

    for marker in markers:
        include = ET.SubElement(world, "include")
        ET.SubElement(include, "uri").text = f"model://{marker['model']}"
        ET.SubElement(include, "name").text = marker["model"]
        ET.SubElement(include, "pose").text = (
            f"{marker['x']:.3f} {marker['y']:.3f} 0 0 0 {marker['yaw']:.3f}"
        )

    ET.indent(sdf, space="  ")
    ET.ElementTree(sdf).write(WORLD_PATH, encoding="utf-8", xml_declaration=True)
    print(f"Карта ArUco: {CONFIG_PATH}")
    print(f"Базовый мир с маркерами: {WORLD_PATH}")
    print("Маркеров: 49; сетка 7x7; шаг 2 м; размер 0,5 м; границы ±7 м.")


if __name__ == "__main__":
    main()
