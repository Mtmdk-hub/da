#!/usr/bin/env python3
import json, math, time, threading
import cv2, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import String
from cv_bridge import CvBridge
from clover2_fcu_bridge.fcu_client import FCUClient
from clover2_fcu_bridge.offboard_client import OffboardClient

STATUS_MAP = {"black": "Исправен", "brown": "Износ", "red": "Дефект"}

class PowerlineInspector(Node):
    def __init__(self):
        super().__init__("lep_inspector")
        self.bridge = CvBridge()
        self.fcu = FCUClient(self)
        self.offboard = OffboardClient(self)
        self.latest_bgr = None
        self.cam_fx, self.cam_fy, self.cam_cx, self.cam_cy = 440.0, 440.0, 320.0, 240.0
        self.lock = threading.Lock()
        self.abort_flag = False
        self.pub_ins = self.create_publisher(String, "/insulators", 10)
        self.pub_pose = self.create_publisher(String, "/drone_telemetry", 10)
        self.create_subscription(Image, "/front_camera/image_raw", self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/front_camera/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(String, "/mission_cmd", self.on_cmd, 10)
        self.towers, self.records = [], {}
        self.create_timer(0.25, self.publish_periodic)

    def on_info(self, msg):
        if msg.k[0] > 1.0:
            self.cam_fx, self.cam_cx, self.cam_fy, self.cam_cy = float(msg.k[0]), float(msg.k[2]), float(msg.k[4]), float(msg.k[5])

    def on_image(self, msg):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            with self.lock: self.latest_bgr = bgr
        except Exception: pass

    def on_cmd(self, msg):
        cmd = msg.data.strip().lower()
        if cmd == "stop":
            self.abort_flag = True; self.offboard.land()
        elif cmd == "kill":
            self.abort_flag = True; self.fcu.disarm()

    def get_frame(self):
        with self.lock: return None if self.latest_bgr is None else self.latest_bgr.copy()

    def publish_periodic(self):
        try:
            p = self.fcu.get_position("map")
            if not math.isnan(p.x):
                self.pub_pose.publish(String(data=json.dumps({"x": round(p.x, 3), "y": round(p.y, 3), "z": round(p.z, 3), "yaw": round(p.yaw, 3)})))
        except Exception: pass
        for rec in self.records.values():
            self.pub_ins.publish(String(data=json.dumps(rec, ensure_ascii=False)))

    def detect_blue_signs(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([100, 120, 70]), np.array([135, 255, 255]))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        res = []
        for c in cnts:
            if cv2.contourArea(c) < 90: continue
            x, y, w, h = cv2.boundingRect(c)
            if 0.55 <= w / float(max(h, 1)) <= 1.75:
                dist = (0.20 * self.cam_fx) / max(w, h, 1)
                ang = math.atan2((x + w / 2.0) - self.cam_cx, self.cam_fx)
                res.append((dist, ang))
        return res

    def add_tower(self, wx, wy, fyaw=None):
        for tw in self.towers:
            if math.hypot(tw["x"] - wx, tw["y"] - wy) < 0.85:
                tw["x"], tw["y"] = round(0.5 * (tw["x"] + wx), 3), round(0.5 * (tw["y"] + wy), 3)
                if fyaw is not None: tw["yaw_front"] = fyaw
                return tw
        tw = {"id": f"tower_{len(self.towers)+1}", "x": round(wx, 3), "y": round(wy, 3), "yaw_front": fyaw}
        self.towers.append(tw)
        return tw

    def classify_patch(self, patch):
        if patch.size == 0: return "black"
        hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
        h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        fg = (v < 165) | (s > 55)
        if np.count_nonzero(fg) < 12: return "black"
        hf, sf, vf = h[fg], s[fg], v[fg]
        scores = {
            "red": np.count_nonzero(((hf <= 9) | (hf >= 170)) & (sf > 90) & (vf > 50)),
            "brown": np.count_nonzero((hf >= 10) & (hf <= 26) & (sf > 60) & (vf > 35)),
            "black": np.count_nonzero((vf < 65) & (sf < 95)),
        }
        return max(scores, key=scores.get)

    def detect_blue_signs(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([100, 120, 70]), np.array([135, 255, 255]))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        res = []
        for c in cnts:
            if cv2.contourArea(c) < 90: continue
            x, y, w, h = cv2.boundingRect(c)
            if 0.55 <= w / float(max(h, 1)) <= 1.75:
                dist = (0.20 * self.cam_fx) / max(w, h, 1)
                ang = math.atan2((x + w / 2.0) - self.cam_cx, self.cam_fx)
                res.append((dist, ang))
        return res

    def add_tower(self, wx, wy, fyaw=None):
        for tw in self.towers:
            if math.hypot(tw["x"] - wx, tw["y"] - wy) < 0.85:
                tw["x"], tw["y"] = round(0.5 * (tw["x"] + wx), 3), round(0.5 * (tw["y"] + wy), 3)
                if fyaw is not None: tw["yaw_front"] = fyaw
                return tw
        tw = {"id": f"tower_{len(self.towers)+1}", "x": round(wx, 3), "y": round(wy, 3), "yaw_front": fyaw}
        self.towers.append(tw)
        return tw

    def classify_patch(self, patch):
        if patch.size == 0: return "black"
        hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
        h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
        fg = (v < 165) | (s > 55)
        if np.count_nonzero(fg) < 12: return "black"
        hf, sf, vf = h[fg], s[fg], v[fg]
        scores = {
            "red": np.count_nonzero(((hf <= 9) | (hf >= 170)) & (sf > 90) & (vf > 50)),
            "brown": np.count_nonzero((hf >= 10) & (hf <= 26) & (sf > 60) & (vf > 35)),
            "black": np.count_nonzero((vf < 65) & (sf < 95)),
        }
        return max(scores, key=scores.get)

    def inspect_tower(self, tw):
        tx, ty = tw["x"], tw["y"]
        vyaw = tw["yaw_front"] if tw["yaw_front"] is not None else 0.0
        vx, vy = max(0.3, min(9.5, tx + 1.75 * math.cos(vyaw))), max(0.3, min(9.5, ty + 1.75 * math.sin(vyaw)))
        self.offboard.navigate_wait(frame_id="map", x=vx, y=vy, z=1.02, yaw=math.atan2(ty - vy, tx - vx), speed=0.6)
        time.sleep(0.7)
        bgr = self.get_frame()
        if bgr is None: return
        signs = self.detect_blue_signs(bgr)
        is_front = len(signs) > 0
        if is_front:
            signs.sort(key=lambda s: abs(s[1]))
            dist, ang = signs[0]
            pos = self.fcu.get_position("map")
            ray = pos.yaw - ang
            tw["x"], tw["y"] = round(pos.x + (dist + 0.24) * math.cos(ray), 3), round(pos.y + (dist + 0.24) * math.sin(ray), 3)
        else:
            dist = math.hypot(tx - vx, ty - vy)
        cz, d = 1.0115, max(0.8, dist)
        pts = {1: (-0.6, -(1.125-cz), d), 2: (0.6, -(1.125-cz), d), 3: (0.6, -(0.825-cz), d), 4: (-0.6, -(0.825-cz), d)} if is_front else \
              {1: (0.6, -(1.125-cz), d), 2: (-0.6, -(1.125-cz), d), 3: (-0.6, -(0.825-cz), d), 4: (0.6, -(0.825-cz), d)}
        H, W = bgr.shape[:2]
        for num, (xr, yd, zf) in pts.items():
            u, v = int(round(self.cam_cx + self.cam_fx * (xr / zf))), int(round(self.cam_cy + self.cam_fy * (yd / zf)))
            r = max(16, int(round(0.085 * self.cam_fx / zf)))
            col = self.classify_patch(bgr[max(0, v-r):min(H, v+r), max(0, u-r):min(W, u+r)])
            rec = {"tower_id": tw["id"], "tower_x": tw["x"], "tower_y": tw["y"], "insulator_number": num, "color": col, "status": STATUS_MAP[col]}
            self.records[(tw["id"], num)] = rec
            self.pub_ins.publish(String(data=json.dumps(rec, ensure_ascii=False)))

    def run_mission(self):
        time.sleep(1.5)
        if not self.fcu.arm(): return
        self.offboard.navigate_wait(frame_id="map", x=0.0, y=0.0, z=1.05, yaw=0.78, speed=0.6)
        for wx, wy in [(1.2, 1.2), (3.0, 3.0), (5.0, 5.0), (7.0, 7.0), (2.5, 6.5), (6.5, 2.5)]:
            if self.abort_flag or len(self.towers) >= 3: break
            self.offboard.navigate_wait(frame_id="map", x=wx, y=wy, z=1.05, yaw=0.78, speed=0.8)
            for ys in [k * (math.pi / 3.0) for k in range(6)]:
                if self.abort_flag or len(self.towers) >= 3: break
                self.offboard.navigate_wait(frame_id="map", x=wx, y=wy, z=1.05, yaw=ys, speed=0.8)
                time.sleep(0.25)
                f = self.get_frame()
                if f is not None:
                    p = self.fcu.get_position("map")
                    for dist, ang in self.detect_blue_signs(f):
                        if 0.6 <= dist <= 7.5:
                            ray = p.yaw - ang
                            tx, ty = p.x + (dist + 0.24) * math.cos(ray), p.y + (dist + 0.24) * math.sin(ray)
                            if 0.2 <= tx <= 9.6 and 0.2 <= ty <= 9.6: self.add_tower(tx, ty, ray + math.pi)
        if len(self.towers) == 2 and not self.abort_flag:
            self.add_tower(0.5*(self.towers[0]["x"]+self.towers[1]["x"]), 0.5*(self.towers[0]["y"]+self.towers[1]["y"]), self.towers[0]["yaw_front"])
        self.towers.sort(key=lambda t: t["x"] + t["y"])
        for i, tw in enumerate(self.towers):
            tw["id"] = f"tower_{i+1}"
            if not self.abort_flag: self.inspect_tower(tw)
        if not self.abort_flag:
            self.offboard.navigate_wait(frame_id="map", x=0.0, y=0.0, z=1.05, yaw=0.0, speed=0.8)
            self.offboard.land()

def main():
    rclpy.init()
    node = PowerlineInspector()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        node.run_mission(); time.sleep(2.0)
    finally:
        node.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    main()
