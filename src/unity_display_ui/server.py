#!/usr/bin/env python3

import ipaddress
import json
import math
import os
import sqlite3
import subprocess
import threading
import time
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from limo_msgs.msg import LimoStatus
from nav_msgs.msg import OccupancyGrid, Odometry
from unity_utils.control_client import ControlClient
from unity_utils.web_auth import Auth
from unity_utils.runtime_paths import runtime_root
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool

try:
    from vision_msgs.msg import Detection2DArray
except ImportError:
    Detection2DArray = None


class RearLogDatabase:
    def __init__(self, path):
        self.path = Path(path)
        self.enabled = False
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            connection = self.connect()
            try:
                connection.execute("PRAGMA journal_mode=WAL")
                connection.executescript(
                    """
                    CREATE TABLE IF NOT EXISTS rear_logs (
                        id INTEGER PRIMARY KEY AUTOINCREMENT,
                        created_at TEXT NOT NULL,
                        level TEXT NOT NULL,
                        message TEXT NOT NULL
                    );
                    CREATE INDEX IF NOT EXISTS idx_rear_logs_created_at
                        ON rear_logs(created_at);
                    CREATE INDEX IF NOT EXISTS idx_rear_logs_level
                        ON rear_logs(level);
                    """
                )
                connection.commit()
            finally:
                connection.close()
            self.path.chmod(0o600)
            self.enabled = True
        except (OSError, sqlite3.Error) as error:
            print(f"Rear display SQLite disabled: {error}", flush=True)

    def connect(self):
        connection = sqlite3.connect(self.path, timeout=5)
        connection.execute("PRAGMA busy_timeout=5000")
        return connection

    def append(self, level, message):
        entry = {
            "time": time.strftime("%Y-%m-%d %H:%M:%S"),
            "level": level,
            "message": message,
        }
        if not self.enabled:
            return entry
        try:
            connection = self.connect()
            try:
                connection.execute(
                    "INSERT INTO rear_logs(created_at, level, message) VALUES (?, ?, ?)",
                    (entry["time"], level, message),
                )
                connection.commit()
            finally:
                connection.close()
        except sqlite3.Error as error:
            print(f"Rear display SQLite write failed: {error}", flush=True)
        return entry

    def recent(self, limit=100):
        if not self.enabled:
            return []
        try:
            connection = self.connect()
            try:
                rows = connection.execute(
                    """SELECT created_at, level, message
                       FROM rear_logs ORDER BY id DESC LIMIT ?""",
                    (limit,),
                ).fetchall()
            finally:
                connection.close()
            return [
                {"time": created_at, "level": level, "message": message}
                for created_at, level, message in reversed(rows)
            ]
        except sqlite3.Error as error:
            print(f"Rear display SQLite read failed: {error}", flush=True)
            return []


class RearTelemetry(ControlClient):
    def __init__(self):
        super().__init__("limo_rear_display")
        self.lock = threading.Lock()
        self.speed_mps = None
        self.odom_time = 0.0
        self.battery_voltage = None
        self.battery_time = 0.0
        self.scan_time = 0.0
        self.front_distance = None
        self.camera_time = 0.0
        self.detection_time = 0.0
        self.object_detection_time = 0.0
        self.liquid_detection_time = 0.0
        self.detected_objects = set()
        self.map_time = 0.0
        self.paused = False
        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Odometry, "/odom", self.receive_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.receive_scan, qos_profile_sensor_data)
        self.create_subscription(
            LimoStatus, "/limo_status", self.receive_battery, qos_profile_sensor_data
        )
        self.create_subscription(
            CompressedImage,
            "/camera/color/image_raw/compressed",
            self.receive_camera,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image, "/unity/detection_image", self.receive_detection, qos_profile_sensor_data
        )
        self.create_subscription(String, "/yolo/detections", self.receive_object_detections, 10)
        if Detection2DArray is not None:
            self.create_subscription(
                Detection2DArray,
                "/unity/liquid_detections",
                self.receive_liquid_detections,
                qos_profile_sensor_data,
            )
        self.create_subscription(OccupancyGrid, "/map", self.receive_map, map_qos)
        self.camera_client = self.create_client(SetBool, "/camera/toggle_color")
        self.lidar_lifecycle_client = self.create_client(
            ChangeState, "/ydlidar_ros2_driver_node/change_state"
        )
        self.lidar_state_client = self.create_client(
            GetState, "/ydlidar_ros2_driver_node/get_state"
        )

    def receive_odom(self, msg):
        velocity = msg.twist.twist.linear
        if not all(math.isfinite(value) for value in (velocity.x, velocity.y)):
            return
        with self.lock:
            self.speed_mps = math.hypot(velocity.x, velocity.y)
            self.odom_time = time.monotonic()

    def receive_battery(self, msg):
        if not math.isfinite(msg.battery_voltage) or msg.battery_voltage <= 0:
            return
        with self.lock:
            self.battery_voltage = msg.battery_voltage
            self.battery_time = time.monotonic()

    def receive_scan(self, msg):
        front = []
        for index, distance in enumerate(msg.ranges):
            angle = msg.angle_min + index * msg.angle_increment
            if (
                abs(angle) <= math.radians(25)
                and math.isfinite(distance)
                and msg.range_min < distance < msg.range_max
            ):
                front.append(distance)
        with self.lock:
            self.scan_time = time.monotonic()
            self.front_distance = min(front) if front else None

    def receive_camera(self, _msg):
        with self.lock:
            self.camera_time = time.monotonic()

    def receive_detection(self, _msg):
        with self.lock:
            self.detection_time = time.monotonic()

    @staticmethod
    def normalize_object_name(value):
        name = str(value).strip().lower().replace("-", "_").replace(" ", "_")
        aliases = {
            "liquid": "liquid",
            "spill": "liquid",
            "liquid_spill": "liquid",
            "box": "box",
            "carton": "box",
            "pallet": "pallet",
            "palette": "pallet",
            "nut": "nut",
            "bolt": "bolt",
        }
        return aliases.get(name)

    def receive_object_detections(self, msg):
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                return
            detections = payload.get("detections", [])
            if not isinstance(detections, list):
                return
            detected = {
                normalized
                for item in detections
                if isinstance(item, dict)
                for normalized in [
                    self.normalize_object_name(item.get("class_name", item.get("class_id", "")))
                ]
                if normalized
            }
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        with self.lock:
            self.object_detection_time = time.monotonic()
            self.detected_objects = detected

    def receive_liquid_detections(self, msg):
        detected = any(
            result.hypothesis.class_id.lower() == "liquid"
            for detection in msg.detections
            for result in detection.results
        )
        with self.lock:
            self.liquid_detection_time = time.monotonic()
            if detected:
                self.detected_objects.add("liquid")
            else:
                self.detected_objects.discard("liquid")

    def receive_map(self, _msg):
        with self.lock:
            self.map_time = time.monotonic()

    def request_mission(self, command):
        if command not in ("START", "RETURN"):
            raise ValueError("지원하지 않는 임무 요청입니다.")
        if ControlClient.status(self)["blocked"]:
            raise RuntimeError("안전 상태가 출발을 허용하지 않습니다.")
        trajectory = (
            os.environ.get("REAR_DEFAULT_TRAJECTORY", "").strip() if command == "START" else ""
        )
        if command == "START" and not trajectory:
            raise RuntimeError("후면 화면의 기본 경로가 설정되지 않았습니다.")
        result = self.mission(command, trajectory_id=trajectory)
        return {"ok": True, "state": result.current_state, "result_code": result.result_code}

    def set_paused(self, paused):
        """속도를 직접 발행하지 않고 임무 상태를 변경한다."""
        state = ControlClient.status(self)
        if not paused and state["blocked"]:
            return False
        if not (paused and state["mission_state"] in ("READY", "SELF_CHECK", "PAUSED")):
            self.mission("PAUSE" if paused else "RESUME")
        self.paused = paused
        return True

    def set_camera(self, enabled):
        # 정지 해제 점검에 필요한 센서는 비상 정지 중에도 켤 수 있다.
        if not self.camera_client.wait_for_service(timeout_sec=1.0):
            return False
        future = self.camera_client.call_async(SetBool.Request(data=enabled))
        deadline = time.monotonic() + 3
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        return bool(future.done() and future.result() and future.result().success)

    def set_lidar(self, enabled):
        if self.lidar_state_client.wait_for_service(timeout_sec=0.5):
            state_future = self.lidar_state_client.call_async(GetState.Request())
            deadline = time.monotonic() + 2
            while not state_future.done() and time.monotonic() < deadline:
                time.sleep(0.02)
            if state_future.done() and state_future.result():
                state_id = state_future.result().current_state.id
                expected = State.PRIMARY_STATE_ACTIVE if enabled else State.PRIMARY_STATE_INACTIVE
                if state_id == expected:
                    return True
        if not self.lidar_lifecycle_client.wait_for_service(timeout_sec=1.0):
            return False
        transition = Transition.TRANSITION_ACTIVATE if enabled else Transition.TRANSITION_DEACTIVATE
        request = ChangeState.Request()
        request.transition.id = transition
        future = self.lidar_lifecycle_client.call_async(request)
        deadline = time.monotonic() + 3
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        return bool(future.done() and future.result() and future.result().success)

    def emergency_stop(self):
        result = self.emergency(True)
        return {"stop_requested": result["accepted"], "state": result["state"]}

    def is_emergency_active(self):
        return ControlClient.status(self)["latched"]

    def wait_for_sensor_streams(self, timeout_sec=3.0):
        deadline = time.monotonic() + timeout_sec
        camera_connected = False
        lidar_connected = False
        while time.monotonic() < deadline:
            now = time.monotonic()
            with self.lock:
                camera_connected = now - self.camera_time < 1.5
                lidar_connected = now - self.scan_time < 1.5
            if camera_connected and lidar_connected:
                break
            time.sleep(0.05)
        return camera_connected, lidar_connected

    def release_emergency(self):
        result = self.emergency(False, acknowledgement=True)
        return {"ok": result["accepted"], "released": True, "state": result["state"]}

    def restart_sensors(self):
        self.set_paused(True)
        with self.lock:
            self.camera_time = 0.0
            self.scan_time = 0.0
        camera_command_ok = self.set_camera(True)
        lidar_command_ok = self.set_lidar(True)
        camera_started, lidar_started = self.wait_for_sensor_streams()
        success = camera_started and lidar_started
        return {
            "ok": success,
            "camera_started": camera_started,
            "lidar_started": lidar_started,
            "camera_command_ok": camera_command_ok,
            "lidar_command_ok": lidar_command_ok,
            "paused": True,
        }

    def status(self):
        safety = ControlClient.status(self)
        now = time.monotonic()
        with self.lock:
            odom_ok = now - self.odom_time < 3
            scan_ok = now - self.scan_time < 3
            battery_ok = now - self.battery_time < 3
            distance = self.front_distance if scan_ok else None
            object_detection_ok = now - self.object_detection_time < 3
            liquid_detection_ok = now - self.liquid_detection_time < 3
            detected_objects = set(self.detected_objects)
            return {
                "speed_mps": self.speed_mps if odom_ok else None,
                "odom_connected": odom_ok,
                "battery_voltage": self.battery_voltage if battery_ok else None,
                "lidar_connected": scan_ok,
                "front_distance_m": distance,
                "front_obstacle": distance is not None and distance < 0.7,
                "camera_connected": now - self.camera_time < 3,
                "detection_connected": now - self.detection_time < 3,
                "object_detections": {
                    "connected": object_detection_ok or liquid_detection_ok,
                    "liquid_connected": liquid_detection_ok or object_detection_ok,
                    "liquid": "liquid" in detected_objects,
                    "box": "box" in detected_objects,
                    "pallet": "pallet" in detected_objects,
                    "nut": "nut" in detected_objects,
                    "bolt": "bolt" in detected_objects,
                },
                "map_connected": now - self.map_time < 30,
                "default_trajectory_id": os.environ.get("REAR_DEFAULT_TRAJECTORY", "").strip(),
                "paused": safety["mission_state"] == "PAUSED",
                "emergency_active": safety["fresh"] and safety["latched"],
                "safety": safety,
            }


class NetworkMonitor:
    def __init__(self, host):
        self.host = str(ipaddress.ip_address(host))
        self.lock = threading.Lock()
        self.reachable = False
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        while not self.stop.is_set():
            try:
                result = subprocess.run(
                    ["ping", "-n", "-c", "1", "-W", "1", self.host],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                    timeout=2,
                )
                reachable = result.returncode == 0
            except (OSError, subprocess.TimeoutExpired):
                reachable = False
            with self.lock:
                self.reachable = reachable
            self.stop.wait(2)

    def status(self):
        with self.lock:
            return {"host": self.host, "reachable": self.reachable}

    def close(self):
        self.stop.set()
        self.thread.join(timeout=3)


class Handler(SimpleHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def respond(self, code, payload):
        response = json.dumps(payload).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(response)))
        self.end_headers()
        self.wfile.write(response)

    def do_GET(self):
        path = urlsplit(self.path).path
        if path != "/login.html" and not auth.valid(self.headers):
            if path.startswith("/api/"):
                self.respond(401, {"error": "login required"})
            else:
                self.send_response(302)
                self.send_header("Location", "/login.html")
                self.end_headers()
            return
        if path == "/api/status":
            payload = telemetry.status()
            payload["network"] = network.status()
            self.respond(200, payload)
            return
        if path == "/api/logs":
            self.respond(200, {"entries": log_database.recent()})
            return
        super().do_GET()

    def do_POST(self):
        path = urlsplit(self.path).path
        origin = self.headers.get("Origin")
        if self.headers.get("Sec-Fetch-Site") == "cross-site" or (
            origin and urlsplit(origin).netloc != self.headers.get("Host")
        ):
            self.respond(403, {"error": "same-origin request required"})
            return
        if path == "/api/login":
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 4096 or self.headers.get("Content-Type") != "application/json":
                    raise ValueError()
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict) or not all(
                    isinstance(data.get(k), str) for k in ("username", "password")
                ):
                    raise ValueError()
                token, status = auth.login(
                    data["username"], data["password"], self.client_address[0]
                )
                if token is None:
                    self.respond(status, {"error": "login failed"})
                    return
                self.send_response(200)
                self.send_header(
                    "Set-Cookie",
                    f"limo_rear_session={token}; HttpOnly; SameSite=Strict; Path=/; Max-Age=28800",
                )
                self.send_header("Content-Length", "0")
                self.end_headers()
            except (ValueError, TypeError, KeyError):
                self.respond(400, {"error": "invalid login"})
            return
        if not auth.can_control(self.headers):
            self.respond(403, {"error": "administrator login required"})
            return
        if path not in (
            "/api/pause",
            "/api/mission",
            "/api/camera",
            "/api/logs",
            "/api/emergency",
            "/api/sensors/restart",
        ):
            self.send_error(404)
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            maximum = 2048 if path == "/api/logs" else 256
            if not 0 < size <= maximum or self.headers.get("Content-Type") != "application/json":
                raise ValueError()
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError()
            if path == "/api/logs":
                message = data.get("message")
                level = data.get("level", "INFO")
                if (
                    not isinstance(message, str)
                    or not message.strip()
                    or len(message) > 500
                    or level not in {"INFO", "WARN", "ERROR", "SUCCESS"}
                ):
                    raise ValueError()
                payload = log_database.append(level, message.strip())
                code = 201
            elif path == "/api/emergency":
                if type(data.get("activate")) is not bool:
                    raise ValueError("activate가 필요합니다.")
                if not data["activate"]:
                    if data.get("acknowledgement") is not True:
                        raise ValueError("해제 확인이 필요합니다.")
                    result = telemetry.release_emergency()
                    entry = log_database.append("SUCCESS", "안전 감독기의 비상 정지 해제 승인")
                    payload = {**result, "log": entry}
                    code = 200
                else:
                    result = telemetry.emergency_stop()
                    entry = log_database.append("ERROR", "안전 감독기에 비상 정지 요청 승인")
                    payload = {"ok": True, "released": False, **result, "log": entry}
                    code = 200
            elif path == "/api/sensors/restart":
                result = telemetry.restart_sensors()
                level = "SUCCESS" if result["ok"] else "WARN"
                message = (
                    "센서 재시작 완료 · 주행은 일시 정지 유지"
                    if result["ok"]
                    else "센서 재시작 일부 실패"
                )
                entry = log_database.append(level, message)
                payload = {**result, "log": entry}
                code = 200 if result["ok"] else 503
            elif path == "/api/mission":
                payload = telemetry.request_mission(data.get("command"))
                code = 200
            elif path == "/api/pause":
                if not isinstance(data.get("paused"), bool):
                    raise ValueError()
                success = telemetry.set_paused(data["paused"])
                payload = {"ok": success, "paused": data["paused"]}
                code = 200 if success else 409
            else:
                if not isinstance(data.get("enabled"), bool):
                    raise ValueError()
                success = telemetry.set_camera(data["enabled"])
                payload = {"ok": success, "enabled": data["enabled"]}
                code = 200 if success else 503
        except (OSError, RuntimeError) as error:
            payload, code = {"error": str(error)}, 409
        except (ValueError, TypeError, json.JSONDecodeError):
            payload, code = {"error": "invalid request"}, 400
        self.respond(code, payload)


if __name__ == "__main__":
    root = Path(__file__).parent
    auth = Auth(cookie_name="limo_rear_session")
    web_root = root / "web"
    log_database = RearLogDatabase(runtime_root() / "rear_display" / "rear_display.db")
    bind_host = os.environ.get("REAR_DISPLAY_BIND_HOST", "127.0.0.1")
    server = ThreadingHTTPServer((bind_host, 8090), partial(Handler, directory=str(web_root)))
    rclpy.init()
    telemetry = RearTelemetry()
    ros_thread = threading.Thread(target=rclpy.spin, args=(telemetry,), daemon=True)
    ros_thread.start()
    network = NetworkMonitor(os.environ.get("LIMO_ROBOT_IP", "192.168.210.200"))
    print(f"Rear display listening on {bind_host}:8090", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        network.close()
        if rclpy.ok():
            rclpy.shutdown()
        ros_thread.join(timeout=2)
