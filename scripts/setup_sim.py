#!/usr/bin/env python3
import shutil
import subprocess
from pathlib import Path
import cv2
import numpy as np

HOME = Path.home()
DEV_SRC = HOME / "clover2-dev" / "src"
MAP_DIR = DEV_SRC / "clover2" / "clover2_loc" / "clover2_map" / "map"
SIM_YAML = MAP_DIR / "simulation.yaml"
EX1_YAML = MAP_DIR / "example-1.yaml"
WORLD_SDF = DEV_SRC / "clover2-sim" / "clover2_gz_sim" / "worlds" / "clover2_aruco.sdf"
GZ_LAUNCH = DEV_SRC / "clover2-sim" / "clover2_sim" / "launch" / "gz_simple.launch.py"
MODELS_DIR = DEV_SRC / "clover2-sim" / "clover2_gz_sim" / "models"

GRID_MIN = -1
GRID_MAX = 10
MARKER_SIZE = 0.36
YAW = 1.5707963267948963


def generate_aruco_floor_and_map():
    print("[1/3] Generating extended 12x12m ArUco map (144 markers)...")
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_1000)

    floor_dir = MODELS_DIR / "aruco_floor_large"
    tex_dir = floor_dir / "materials" / "textures"
    tex_dir.mkdir(parents=True, exist_ok=True)

    px_per_m = 200
    span = GRID_MAX - GRID_MIN + 1
    img_size = span * px_per_m
    canvas = np.full((img_size, img_size), 240, dtype=np.uint8)

    yaml_lines = [
        "name: simulation",
        "frame_id: map",
        "dict: 4X4_1000",
        f"default_size: {MARKER_SIZE}",
        "markers:",
    ]

    marker_id = 0
    marker_px = int(round(MARKER_SIZE * px_per_m))

    for ix, x in enumerate(range(GRID_MIN, GRID_MAX + 1)):
        for iy, y in enumerate(range(GRID_MIN, GRID_MAX + 1)):
            yaml_lines.extend([
                f"  - id: {marker_id}",
                "    pose:",
                f"      x: {x}",
                f"      y: {y}",
                "      rot:",
                f"        yaw: {YAW}",
                f"    frame_id: map_aruco_{marker_id}",
            ])

            m_img = cv2.aruco.drawMarker(aruco_dict, marker_id, marker_px)
            m_img = cv2.rotate(m_img, cv2.ROTATE_90_COUNTERCLOCKWISE)

            cx = int((ix + 0.5) * px_per_m)
            cy = int((span - 1 - iy + 0.5) * px_per_m)
            x0 = cx - marker_px // 2
            y0 = cy - marker_px // 2
            canvas[y0 : y0 + marker_px, x0 : x0 + marker_px] = m_img

            marker_id += 1

    tex_path = tex_dir / "aruco_floor_large.png"
    cv2.imwrite(str(tex_path), canvas)

    (floor_dir / "model.config").write_text(
        """<?xml version="1.0"?>
<model>
  <name>aruco_floor_large</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Extended 12x12m ArUco map for LEP inspection</description>
</model>
""",
        encoding="utf-8",
    )

    center_xy = (GRID_MIN + GRID_MAX) / 2.0
    (floor_dir / "model.sdf").write_text(
        f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="aruco_floor_large">
    <static>true</static>
    <link name="link">
      <visual name="visual">
        <pose>{center_xy} {center_xy} 0.001 0 0 0</pose>
        <geometry>
          <plane>
            <normal>0 0 1</normal>
            <size>{span} {span}</size>
          </plane>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0.1 0.1 0.1 1</specular>
          <pbr>
            <metal>
              <albedo_map>materials/textures/aruco_floor_large.png</albedo_map>
              <roughness>0.9</roughness>
              <metalness>0.0</metalness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""",
        encoding="utf-8",
    )

    yaml_text = "\n".join(yaml_lines) + "\n"
    for target in (SIM_YAML, EX1_YAML):
        if target.exists() and not target.with_suffix(".yaml.bak").exists():
            shutil.copy2(target, target.with_suffix(".yaml.bak"))
        target.write_text(yaml_text, encoding="utf-8")


def patch_world_and_front_camera():
    print("[2/3] Updating Gazebo world and enabling front_camera...")
    if not WORLD_SDF.with_suffix(".sdf.bak").exists():
        shutil.copy2(WORLD_SDF, WORLD_SDF.with_suffix(".sdf.bak"))

    world_txt = WORLD_SDF.read_text(encoding="utf-8")
    old_block = """    <include>
      <uri>model://aruco_plane</uri>
      <name>aruco_plane</name>
      <pose>-1.7 -1.7 -0.02 0 0 0</pose>
    </include>"""
    new_block = """    <include>
      <uri>model://aruco_floor_large</uri>
      <name>aruco_floor_large</name>
      <pose>0 0 0 0 0 0</pose>
    </include>"""
    if old_block in world_txt:
        world_txt = world_txt.replace(old_block, new_block)
    elif "aruco_floor_large" not in world_txt:
        world_txt = world_txt.replace("</world>", f"{new_block}\n  </world>")
    WORLD_SDF.write_text(world_txt, encoding="utf-8")

    if not GZ_LAUNCH.with_suffix(".py.bak").exists():
        shutil.copy2(GZ_LAUNCH, GZ_LAUNCH.with_suffix(".py.bak"))

    launch_txt = GZ_LAUNCH.read_text(encoding="utf-8")
    launch_txt = launch_txt.replace(
        '"enable_front_camera",\n            default_value="false",',
        '"enable_front_camera",\n            default_value="true",',
    )
    GZ_LAUNCH.write_text(launch_txt, encoding="utf-8")


def rebuild_packages():
    print("[3/3] Rebuilding clover2_map, clover2_sim, clover2_gz_sim...")
    cmd = (
        "cd ~/clover2-dev && "
        "colcon build --symlink-install --packages-select clover2_map clover2_sim clover2_gz_sim"
    )
    subprocess.run(["bash", "-c", cmd], check=True)
    print("DONE_SETUP_SIM")


if __name__ == "__main__":
    generate_aruco_floor_and_map()
    patch_world_and_front_camera()
    rebuild_packages()
