#!/usr/bin/env python3
import json, subprocess, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from clover2_fcu_bridge.fcu_client import FCUClient
from clover2_fcu_bridge.offboard_client import OffboardClient

BASE_DIR = Path.home() / "nto_lep_inspection"
HTML_FILE = BASE_DIR / "web" / "index.html"
TRUTH_FILE = BASE_DIR / "world_truth.json"
INSPECT_SCRIPT = BASE_DIR / "scripts" / "inspect_node.py"

class WebBridgeNode(Node):
    def __init__(self):
        super().__init__("lep_web_bridge")
        self.fcu = FCUClient(self)
        self.offboard = OffboardClient(self)
        self.pub_cmd = self.create_publisher(String, "/mission_cmd", 10)
        self.create_subscription(String, "/insulators", self.on_insulator, 10)
        self.create_subscription(String, "/drone_telemetry", self.on_pose, 10)
        self.insulators = {}
        self.drone_pose = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}
        self.mission_proc = None
        self.lock = threading.Lock()

    def on_insulator(self, msg):
        try:
            d = json.loads(msg.data)
            key = f"{d['tower_id']}_{d['insulator_number']}"
            with self.lock:
                self.insulators[key] = d
                tid = d["tower_id"]
                for k, v in self.insulators.items():
                    if v["tower_id"] == tid:
                        v["tower_x"], v["tower_y"] = d["tower_x"], d["tower_y"]
        except Exception: pass

    def on_pose(self, msg):
        try:
            with self.lock: self.drone_pose = json.loads(msg.data)
        except Exception: pass

    def is_running(self):
        return self.mission_proc is not None and self.mission_proc.poll() is None

    def start_mission(self):
        if self.is_running(): return False
        with self.lock: self.insulators.clear()
        self.mission_proc = subprocess.Popen(["python3", str(INSPECT_SCRIPT)])
        return True

    def stop_mission(self):
        self.pub_cmd.publish(String(data="stop"))
        threading.Thread(target=self.offboard.land, daemon=True).start()

    def kill_switch(self):
        self.pub_cmd.publish(String(data="kill"))
        threading.Thread(target=self.fcu.disarm, daemon=True).start()
        if self.is_running(): self.mission_proc.terminate()

NODE = None

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args): pass
    def _json(self, obj, code=200):
        data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/" or self.path.startswith("/index"):
            data = HTML_FILE.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        elif self.path == "/api/state":
            wires = []
            if TRUTH_FILE.exists():
                try: wires = json.loads(TRUTH_FILE.read_text(encoding="utf-8")).get("wires", [])
                except Exception: pass
            with NODE.lock:
                items = sorted(NODE.insulators.values(), key=lambda x: (x["tower_id"], x["insulator_number"]))
                pose = dict(NODE.drone_pose)
            self._json({"running": NODE.is_running(), "pose": pose, "insulators": items, "wires": wires})
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path == "/api/start":
            self._json({"ok": NODE.start_mission()})
        elif self.path == "/api/stop":
            NODE.stop_mission(); self._json({"ok": True})
        elif self.path == "/api/kill":
            NODE.kill_switch(); self._json({"ok": True})
        else:
            self.send_error(404)

def main():
    global NODE
    rclpy.init()
    NODE = WebBridgeNode()
    threading.Thread(target=rclpy.spin, args=(NODE,), daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", 8085), Handler)
    print("WEB_SERVER_READY: http://127.0.0.1:8085")
    srv.serve_forever()

if __name__ == "__main__":
    main()
