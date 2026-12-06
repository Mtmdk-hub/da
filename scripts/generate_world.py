#!/usr/bin/env python3
import json, math, random
from pathlib import Path

HOME = Path.home()
WORLD_SDF = HOME / "clover2-dev" / "src" / "clover2-sim" / "clover2_gz_sim" / "worlds" / "clover2_aruco.sdf"
TRUTH_JSON = HOME / "nto_lep_inspection" / "world_truth.json"

COLORS = [
    ("black", "Исправен", "insulator_black"),
    ("brown", "Износ", "insulator_brown"),
    ("red", "Дефект", "insulator_red"),
]
OFFSETS = {1: (0.0, -0.60, 1.20), 2: (0.0, 0.60, 1.20), 3: (0.0, 0.60, 0.90), 4: (0.0, -0.60, 0.90)}

def to_world(tx, ty, yaw, lx, ly, lz):
    return tx + lx * math.cos(yaw) - ly * math.sin(yaw), ty + lx * math.sin(yaw) + ly * math.cos(yaw), lz

def gen_layout():
    while True:
        x0, y0 = random.uniform(1.6, 3.0), random.uniform(1.2, 3.0)
        L = random.uniform(5.2, 8.6)
        ang = random.uniform(-0.2, 1.3)
        x2, y2 = x0 + L * math.cos(ang), y0 + L * math.sin(ang)
        if not (0.8 <= x2 <= 9.0 and 0.8 <= y2 <= 9.0): continue
        tm = random.uniform(0.32, 0.68)
        if tm * L < 1.2 or (1.0 - tm) * L < 1.2: continue
        x1, y1 = x0 + tm * L * math.cos(ang), y0 + tm * L * math.sin(ang)
        fyaw = ang + random.choice([-1.0, 1.0]) * (math.pi / 2.0)
        tws = [{"id": f"tower_{i+1}", "x": round(x, 3), "y": round(y, 3), "yaw": round(fyaw, 5)}
               for i, (x, y) in enumerate([(x0, y0), (x1, y1), (x2, y2)])]
        if all(0.0 <= to_world(t["x"], t["y"], t["yaw"], *OFFSETS[n])[0] <= 9.8 and
               0.0 <= to_world(t["x"], t["y"], t["yaw"], *OFFSETS[n])[1] <= 9.8
               for t in tws for n in (1, 2, 3, 4)):
            return tws, ang

def main():
    tws, line_yaw = gen_layout()
    chosen = [COLORS[0], COLORS[1], COLORS[2]] + [random.choice(COLORS) for _ in range(9)]
    random.shuffle(chosen)
    xml, truth_tw, pts, ci = [], [], {}, 0

    for ti, tw in enumerate(tws):
        xml.append(f"<include><uri>model://lep_tower</uri><name>{tw['id']}</name><pose>{tw['x']} {tw['y']} 0 0 0 {tw['yaw']}</pose></include>")
        ins_list = []
        for n in (1, 2, 3, 4):
            ce, sr, mn = chosen[ci]; ci += 1
            wx, wy, wz = to_world(tw["x"], tw["y"], tw["yaw"], *OFFSETS[n])
            xml.append(f"<include><uri>model://{mn}</uri><name>{tw['id']}_ins_{n}</name><pose>{wx:.4f} {wy:.4f} {wz:.4f} 0 0 {tw['yaw']}</pose></include>")
            pts[(ti, n)] = (wx, wy, wz - 0.15)
            ins_list.append({"number": n, "color": ce, "status": sr})
        truth_tw.append({"tower_id": tw["id"], "x": tw["x"], "y": tw["y"], "front_yaw": tw["yaw"], "insulators": ins_list})

    wires_truth = []
    for sp in (0, 1):
        for n in (1, 2, 3, 4):
            p1, p2 = pts[(sp, n)], pts[(sp + 1, n)]
            dx, dy, dz = p2[0]-p1[0], p2[1]-p1[1], p2[2]-p1[2]
            L = math.sqrt(dx*dx + dy*dy + dz*dz)
            mx, my, mz = (p1[0]+p2[0])/2, (p1[1]+p2[1])/2, (p1[2]+p2[2])/2
            yaw, pitch = math.atan2(dy, dx), -math.atan2(dz, math.hypot(dx, dy))
            xml.append(f"<model name='wire_{sp+1}_{n}'><static>true</static><pose>{mx:.4f} {my:.4f} {mz:.4f} 0 {pitch:.5f} {yaw:.5f}</pose><link name='l'><visual name='v'><geometry><box><size>{L:.4f} 0.012 0.012</size></box></geometry><material><ambient>0.12 0.12 0.14 1</ambient><diffuse>0.18 0.18 0.20 1</diffuse></material></visual></link></model>")
            wires_truth.append({"from_tower": tws[sp]["id"], "to_tower": tws[sp+1]["id"], "insulator_number": n, "start": [round(v, 3) for v in p1], "end": [round(v, 3) for v in p2]})

    txt = WORLD_SDF.read_text(encoding="utf-8")
    b_tag, e_tag = "<!-- BEGIN_LEP -->", "<!-- END_LEP -->"
    block = f"{b_tag}\n" + "\n".join(xml) + f"\n{e_tag}"
    if b_tag in txt and e_tag in txt:
        txt = txt.split(b_tag)[0] + block + txt.split(e_tag)[1]
    else:
        txt = txt.replace("</world>", f"  {block}\n</world>")
    WORLD_SDF.write_text(txt, encoding="utf-8")
    TRUTH_JSON.write_text(json.dumps({"frame_id": "map", "line_yaw": round(line_yaw, 5), "towers": truth_tw, "wires": wires_truth}, ensure_ascii=False, indent=2), encoding="utf-8")
    print("WORLD_GENERATED_OK!")
    for t in truth_tw:
        print(t["tower_id"], (t["x"], t["y"]), [(i["number"], i["color"]) for i in t["insulators"]])

if __name__ == "__main__":
    main()
