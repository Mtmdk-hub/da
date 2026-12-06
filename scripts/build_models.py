#!/usr/bin/env python3
import math, shutil
from pathlib import Path
HOME = Path.home()
REPO_MODELS = HOME / "nto_lep_inspection" / "models"
GZ_MODELS = HOME / "clover2-dev" / "src" / "clover2-sim" / "clover2_gz_sim" / "models"

def box_between(name, p1, p2, thickness, material_xml, with_collision=True):
    dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
    length = math.sqrt(dx**2 + dy**2 + dz**2)
    mx, my, mz = (p1[0] + p2[0]) / 2.0, (p1[1] + p2[1]) / 2.0, (p1[2] + p2[2]) / 2.0
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.hypot(dx, dy))
    col = f"      <collision name='{name}_col'><pose>{mx:.5f} {my:.5f} {mz:.5f} 0 {pitch:.5f} {yaw:.5f}</pose><geometry><box><size>{length:.5f} {thickness:.5f} {thickness:.5f}</size></box></geometry></collision>\n" if with_collision else ""
    vis = f"      <visual name='{name}_vis'><pose>{mx:.5f} {my:.5f} {mz:.5f} 0 {pitch:.5f} {yaw:5f}</pose><geometry><box><size>{length:.5f} {thickness:.5f} {thickness:.5f}</size></box></geometry>{material_xml}</visual>\n"
    return col + vis

    for z_tr in (0.90, 1.20):
        wt_tr = half_w0(z_tr)
        z_brace = z_tr - 0.16
        wb_tr = half_w0(z_brace)
        parts.append(box_between(f"tr_{idx}", (0.0, -0.60, z_tr), (0.0, 0.60, z_tr), 0.022, steel)); idx += 1
        for sy in (-1, 1):
            parts.append(box_between(f"br_{idx}", (0.0, sy * wb_tr, z_brace), (0.0, sy * 0.56, z_tr), 0.015, steel, False)); idx += 1
            for zn, wn in ((z_tr, wt_tr), (z_brace, wb_tr)):
                parts.append(f"      <visual name='gs_{idx}'><pose>0.0 {sy * wn:.4f} {zn:.4f} 0 0 0</pose><geometry><box><size>0.065 0.045 0.055</size></box></geometry>{plate}</visual>\n"); idx += 1
    x_face = half_w0(0.60) + 0.015
    parts.append(f"      <collision name='s_col'><pose>{x_face:.4f} 0.0 0.60 0 0 0</pose><geometry><box><size>0.016 0.20 0.20</size></box></geometry></collision><visual name='s_back'><pose>{x_face:.4f} 0.0 0.60 0 0 0</pose><geometry><box><size>0.014 0.20 0.20</size></box></geometry>{plate}</visual><visual name='s_front'><pose>{x_face + 0.0075:.4f} 0.0 0.60 0 0 0</pose><geometry><box><size>0.002 0.198 0.198</size></box></geometry>{blue}</visual>\n")
    (tower_dir / "model.config").write_text("<?xml version='1.0'?><model><name>lep_tower</name><version>1.0</version><sdf version='1.9'>model.sdf</sdf></model>")
    (tower_dir / "model.sdf").write_text(f"<?xml version='1.0'?><sdf version='1.9'><model name='lep_tower'><static>true</static><link name='link'>{''.join(parts)}</link></model></sdf>")
def create_insulator_models():
    variants = {
        "insulator_black": ("0.08 0.08 0.09 1", "0.12 0.12 0.14 1"),
        "insulator_brown": ("0.42 0.22 0.06 1", "0.58 0.30 0.08 1"),
        "insulator_red": ("0.78 0.05 0.05 1", "0.95 0.08 0.08 1"),
    }
    for name, (amb, diff) in variants.items():
        idir = REPO_MODELS / name
        idir.mkdir(parents=True, exist_ok=True)
        mat = f"<material><ambient>{amb}</ambient><diffuse>{diff}</diffuse></material>"
        (idir / "model.config").write_text(f"<?xml version='1.0'?><model><name>{name}</name><version>1.0</version><sdf version='1.9'>model.sdf</sdf></model>")
        (idir / "model.sdf").write_text(f"<?xml version='1.0'?><sdf version='1.9'><model name='{name}'><static>true</static><link name='link'><collision name='col'><pose>0 0 -0.075 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>0.15</length></cylinder></geometry></collision><visual name='core'><pose>0 0 -0.075 0 0 0</pose><geometry><cylinder><radius>0.022</radius><length>0.15</length></cylinder></geometry>{mat}</visual><visual name='s1'><pose>0 0 -0.030 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>0.022</length></cylinder></geometry>{mat}</visual><visual name='s2'><pose>0 0 -0.075 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>0.022</length></cylinder></geometry>{mat}</visual><visual name='s3'><pose>0 0 -0.120 0 0 0</pose><geometry><cylinder><radius>0.05</radius><length>0.022</length></cylinder></geometry>{mat}</visual></link></model></sdf>")

def sync_to_gazebo():
    for f in ("lep_tower", "insulator_black", "insulator_brown", "insulator_red"):
        dst = GZ_MODELS / f
        if dst.exists(): shutil.rmtree(dst)
        shutil.copytree(REPO_MODELS / f, dst)
    print("DONE_BUILD_MODELS")

if __name__ == "__main__":
    create_tower_model()
    create_insulator_models()
    sync_to_gazebo()
