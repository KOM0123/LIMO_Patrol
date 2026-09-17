#!/usr/bin/env python3

import json
import math
import os
import ipaddress
import re
import sqlite3
import struct
import subprocess
import threading
import time
import zlib
from datetime import datetime
from functools import partial
from collections import deque
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit
from auth import Auth
from unity_utils.control_client import ControlClient
from unity_utils.runtime_paths import runtime_root

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from keepout_manager import KeepoutManager
from limo_msgs.msg import LimoStatus
from patrol_limo import MissionConfigError, PatrolLimo
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from tf2_ros import Buffer, TransformException, TransformListener


PROJECT_ROOT = Path(__file__).resolve().parent
WEB_ROOT = PROJECT_ROOT / "web"
RUNTIME_ROOT = runtime_root() / "ui"


def grayscale_png(width, height, pixels):
    def chunk(kind, data):
        return (
            struct.pack(">I", len(data))
            + kind
            + data
            + struct.pack(">I", zlib.crc32(kind + data) & 0xFFFFFFFF)
        )

    rows = b"".join(b"\x00" + pixels[row * width : (row + 1) * width] for row in range(height))
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
        + chunk(b"IDAT", zlib.compress(rows, 6))
        + chunk(b"IEND", b"")
    )


class DashboardDatabase:
    def __init__(self, path):
        self.path = Path(path)
        self.enabled = False
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            with self.connect() as connection:
                connection.execute("PRAGMA journal_mode=WAL")
                connection.executescript(
                    """
                    CREATE TABLE IF NOT EXISTS system_logs (
                        id INTEGER PRIMARY KEY AUTOINCREMENT,
                        created_at TEXT NOT NULL,
                        level TEXT NOT NULL,
                        message TEXT NOT NULL
                    );
                    CREATE INDEX IF NOT EXISTS idx_system_logs_created_at
                        ON system_logs(created_at);
                    CREATE INDEX IF NOT EXISTS idx_system_logs_level
                        ON system_logs(level);

                    CREATE TABLE IF NOT EXISTS snapshots (
                        id INTEGER PRIMARY KEY AUTOINCREMENT,
                        created_at TEXT NOT NULL,
                        filename TEXT NOT NULL UNIQUE,
                        file_size INTEGER NOT NULL CHECK(file_size >= 0)
                    );
                    CREATE INDEX IF NOT EXISTS idx_snapshots_created_at
                        ON snapshots(created_at);

                    CREATE TABLE IF NOT EXISTS obstacle_events (
                        id INTEGER PRIMARY KEY AUTOINCREMENT,
                        created_at TEXT NOT NULL,
                        detected INTEGER NOT NULL CHECK(detected IN (0, 1)),
                        nearest_distance_m REAL
                    );
                    CREATE INDEX IF NOT EXISTS idx_obstacle_events_created_at
                        ON obstacle_events(created_at);

                    CREATE TABLE IF NOT EXISTS detections (
                        id INTEGER PRIMARY KEY AUTOINCREMENT,
                        created_at TEXT NOT NULL,
                        object_type TEXT NOT NULL,
                        confidence REAL CHECK(confidence IS NULL OR (confidence >= 0 AND confidence <= 1)),
                        snapshot_id INTEGER,
                        FOREIGN KEY(snapshot_id) REFERENCES snapshots(id) ON DELETE SET NULL
                    );
                    CREATE INDEX IF NOT EXISTS idx_detections_created_at
                        ON detections(created_at);
                    CREATE INDEX IF NOT EXISTS idx_detections_object_type
                        ON detections(object_type);
                    """
                )
            self.path.chmod(0o600)
            self.enabled = True
        except (OSError, sqlite3.Error) as error:
            print(f"SQLite disabled: {error}", flush=True)

    def connect(self):
        connection = sqlite3.connect(self.path, timeout=5)
        connection.execute("PRAGMA foreign_keys=ON")
        connection.execute("PRAGMA busy_timeout=5000")
        return connection

    def execute(self, statement, parameters=()):
        if not self.enabled:
            return False
        try:
            with self.connect() as connection:
                connection.execute(statement, parameters)
            return True
        except sqlite3.Error as error:
            print(f"SQLite write failed: {error}", flush=True)
            return False

    def add_system_log(self, entry):
        return self.execute(
            "INSERT INTO system_logs(created_at, level, message) VALUES (?, ?, ?)",
            (entry["time"], entry["level"], entry["message"]),
        )

    def add_snapshot(self, filename, created_at, file_size):
        return self.execute(
            """INSERT INTO snapshots(created_at, filename, file_size)
               VALUES (?, ?, ?)
               ON CONFLICT(filename) DO UPDATE SET
                   created_at=excluded.created_at,
                   file_size=excluded.file_size""",
            (created_at, filename, file_size),
        )

    def delete_snapshots(self, filenames):
        if not self.enabled:
            return False
        try:
            with self.connect() as connection:
                connection.executemany(
                    "DELETE FROM snapshots WHERE filename = ?",
                    ((filename,) for filename in filenames),
                )
            return True
        except sqlite3.Error as error:
            print(f"SQLite snapshot delete failed: {error}", flush=True)
            return False

    def add_obstacle_event(self, detected, nearest_distance_m):
        return self.execute(
            """INSERT INTO obstacle_events(created_at, detected, nearest_distance_m)
               VALUES (?, ?, ?)""",
            (time.strftime("%Y-%m-%d %H:%M:%S"), int(detected), nearest_distance_m),
        )

    def sync_snapshots(self, directory):
        if not self.enabled:
            return
        for item in directory.glob("*.jpg"):
            try:
                stat = item.stat()
                self.add_snapshot(
                    item.name,
                    datetime.fromtimestamp(stat.st_mtime).isoformat(timespec="seconds"),
                    stat.st_size,
                )
            except OSError:
                pass


class Telemetry:
    def __init__(self, database):
        self.lock = threading.Lock()
        self.database = database
        self.distance = 0.0
        self.previous = None
        self.odom_received = None
        self.speed_mps = None
        self.position_x = None
        self.position_y = None
        self.heading_rad = None
        self.localization_received = None
        self.map_position_x = None
        self.map_position_y = None
        self.map_heading_rad = None
        self.map_from_odom_theta = None
        self.map_from_odom_offset_x = None
        self.map_from_odom_offset_y = None
        self.scans = deque(maxlen=60)
        self.scan_frame = None
        self.scan_stamp = None
        self.scan_points = []
        self.nearest_obstacle_m = None
        self.last_obstacle_state = None

    def receive_odom(self, msg):
        p = msg.pose.pose.position
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if not all(math.isfinite(v) for v in (p.x, p.y, stamp)):
            return
        now = time.monotonic()
        with self.lock:
            velocity = msg.twist.twist.linear
            self.speed_mps = (
                math.hypot(velocity.x, velocity.y)
                if all(math.isfinite(v) for v in (velocity.x, velocity.y))
                else None
            )
            orientation = msg.pose.pose.orientation
            quaternion = (orientation.x, orientation.y, orientation.z, orientation.w)
            if all(math.isfinite(value) for value in quaternion):
                sin_yaw = 2.0 * (orientation.w * orientation.z + orientation.x * orientation.y)
                cos_yaw = 1.0 - 2.0 * (orientation.y**2 + orientation.z**2)
                self.heading_rad = math.atan2(sin_yaw, cos_yaw)
            self.position_x = p.x
            self.position_y = p.y
            if self.previous is not None:
                x, y, last_stamp, frame = self.previous
                dt = stamp - last_stamp
                step = math.hypot(p.x - x, p.y - y)

                if (
                    0 < dt <= 1
                    and now - self.odom_received < 3
                    and frame == msg.header.frame_id
                    and step <= 3 * dt + 0.05
                ):
                    self.distance += step
            self.previous = (p.x, p.y, stamp, msg.header.frame_id)
            self.odom_received = now

    def receive_scan(self, msg):
        if not msg.ranges:
            return
        valid_ranges = [
            distance
            for distance in msg.ranges
            if math.isfinite(distance)
            and distance > 0.0
            and msg.range_min <= distance <= msg.range_max
        ]
        nearest = min(valid_ranges) if valid_ranges else None
        step = max(1, math.ceil(len(msg.ranges) / 360))
        scan_points = []
        for index in range(0, len(msg.ranges), step):
            distance = msg.ranges[index]
            if (
                math.isfinite(distance)
                and distance > 0.0
                and msg.range_min <= distance <= msg.range_max
            ):
                angle = msg.angle_min + index * msg.angle_increment
                scan_points.append((distance * math.cos(angle), distance * math.sin(angle)))
        obstacle_state = nearest <= 0.3 if nearest is not None else None
        record_event = False
        now = time.monotonic()
        with self.lock:
            if self.scans and now - self.scans[-1] > 3:
                self.scans.clear()
            self.scans.append(now)
            self.nearest_obstacle_m = nearest
            self.scan_frame = msg.header.frame_id
            self.scan_stamp = msg.header.stamp
            self.scan_points = scan_points
            if obstacle_state is not None and obstacle_state != self.last_obstacle_state:
                self.last_obstacle_state = obstacle_state
                record_event = True
        if record_event:
            self.database.add_obstacle_event(obstacle_state, nearest)

    def scan_snapshot(self):
        with self.lock:
            return self.scan_frame, self.scan_stamp, tuple(self.scan_points)

    def receive_localization(self, msg):
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        values = (
            position.x,
            position.y,
            orientation.x,
            orientation.y,
            orientation.z,
            orientation.w,
        )
        if not all(math.isfinite(value) for value in values):
            return
        sin_yaw = 2.0 * (orientation.w * orientation.z + orientation.x * orientation.y)
        cos_yaw = 1.0 - 2.0 * (orientation.y**2 + orientation.z**2)
        with self.lock:
            self.map_position_x = position.x
            self.map_position_y = position.y
            self.map_heading_rad = math.atan2(sin_yaw, cos_yaw)
            if all(
                value is not None for value in (self.position_x, self.position_y, self.heading_rad)
            ):
                theta = self.map_heading_rad - self.heading_rad
                c, s = math.cos(theta), math.sin(theta)
                self.map_from_odom_theta = theta
                self.map_from_odom_offset_x = position.x - (
                    c * self.position_x - s * self.position_y
                )
                self.map_from_odom_offset_y = position.y - (
                    s * self.position_x + c * self.position_y
                )
            self.localization_received = time.monotonic()

    def status(self):
        now = time.monotonic()
        with self.lock:
            odom_ok = self.odom_received is not None and now - self.odom_received < 3
            localization_fresh = (
                self.localization_received is not None and now - self.localization_received < 3
            )
            map_x, map_y, map_yaw = (self.map_position_x, self.map_position_y, self.map_heading_rad)
            if odom_ok and self.map_from_odom_theta is not None:
                c, s = (math.cos(self.map_from_odom_theta), math.sin(self.map_from_odom_theta))
                map_x = c * self.position_x - s * self.position_y + self.map_from_odom_offset_x
                map_y = s * self.position_x + c * self.position_y + self.map_from_odom_offset_y
                map_yaw = self.heading_rad + self.map_from_odom_theta

            localization_ok = localization_fresh
            scan_ok = bool(self.scans) and now - self.scans[-1] < 3
            samples = [t for t in self.scans if now - t < 3]
            hz = (
                (len(samples) - 1) / (samples[-1] - samples[0])
                if len(samples) > 1 and samples[-1] > samples[0]
                else None
            )
            return {
                "distance_m": self.distance if self.previous is not None else None,
                "odom_connected": odom_ok,
                "speed_mps": self.speed_mps if odom_ok else None,
                "position_x": self.position_x if odom_ok else None,
                "position_y": self.position_y if odom_ok else None,
                "heading_rad": self.heading_rad if odom_ok else None,
                "localization_connected": localization_ok,
                "map_position_x": map_x if localization_ok else None,
                "map_position_y": map_y if localization_ok else None,
                "map_heading_rad": map_yaw if localization_ok else None,
                "lidar_connected": scan_ok,
                "lidar_hz": hz if scan_ok else None,
                "obstacle_near": (
                    self.nearest_obstacle_m <= 0.3
                    if scan_ok and self.nearest_obstacle_m is not None
                    else None
                ),
                "nearest_obstacle_m": self.nearest_obstacle_m if scan_ok else None,
            }


class Drive(Node):
    def __init__(self, database):
        super().__init__("unity_ui_bridge")
        self.publisher = self.create_publisher(TwistStamped, "/unity/cmd_vel_manual", 10)
        self.initial_pose_publisher = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.lock = threading.Lock()
        self.command = (0.0, 0.0)
        self.manual_enabled = False
        self.deadline = 0.0
        self.active = False
        self.create_timer(0.05, self.tick)
        self.telemetry = Telemetry(database)
        self.odom_subscription = self.create_subscription(
            Odometry, "/odom", self.telemetry.receive_odom, qos_profile_sensor_data
        )
        self.localization_subscription = self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self.telemetry.receive_localization, 10
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        configured_frames = os.environ.get("LIMO_BASE_FRAMES", "base_link,base_footprint")
        self.base_frames = tuple(
            frame.strip() for frame in configured_frames.split(",") if frame.strip()
        )
        self.map_lock = threading.Lock()
        self.map_png = None
        self.map_cells = None
        self.map_metadata = None
        self.map_version = 0
        self.dynamic_obstacle_history = deque(maxlen=3)
        map_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.map_subscription = self.create_subscription(
            OccupancyGrid, "/map", self.receive_map, map_qos
        )
        self.scan_subscription = self.create_subscription(
            LaserScan, "/scan", self.telemetry.receive_scan, qos_profile_sensor_data
        )
        self.status_lock = threading.Lock()
        self.battery_voltage = None
        self.status_received = None
        self.status_subscription = self.create_subscription(
            LimoStatus, "/limo_status", self.receive_status, qos_profile_sensor_data
        )
        self.camera_lock = threading.Lock()
        self.camera_frame = None
        self.camera_received = 0.0
        self.camera_subscription = self.create_subscription(
            CompressedImage,
            "/camera/color/image_raw/compressed",
            self.receive_camera,
            qos_profile_sensor_data,
        )

    def receive_status(self, msg):
        if not math.isfinite(msg.battery_voltage) or msg.battery_voltage <= 0:
            return
        with self.status_lock:
            self.battery_voltage = msg.battery_voltage
            self.status_received = time.monotonic()

    def battery_status(self):
        with self.status_lock:
            age = None if self.status_received is None else time.monotonic() - self.status_received
            fresh = age is not None and age < 3.0
            return {
                "voltage": self.battery_voltage if fresh else None,
                "connected": fresh,
                "age_seconds": age,
            }

    def receive_map(self, msg):
        width, height = msg.info.width, msg.info.height
        if not width or not height or len(msg.data) != width * height:
            return
        pixels = bytearray(width * height)
        for output_row, source_row in enumerate(range(height - 1, -1, -1)):
            source_offset = source_row * width
            output_offset = output_row * width
            for column in range(width):
                value = msg.data[source_offset + column]
                pixels[output_offset + column] = 205 if value < 0 else 0 if value >= 50 else 254
        image = grayscale_png(width, height, bytes(pixels))
        origin = msg.info.origin.position
        with self.map_lock:
            self.map_version += 1
            self.map_png = image
            self.map_cells = tuple(msg.data)
            self.map_metadata = {
                "available": True,
                "version": self.map_version,
                "width": width,
                "height": height,
                "resolution": msg.info.resolution,
                "origin_x": origin.x,
                "origin_y": origin.y,
                "frame": msg.header.frame_id or "map",
                "url": f"/api/map.png?v={self.map_version}",
            }

    def map_status(self):
        with self.map_lock:
            return dict(self.map_metadata) if self.map_metadata else {"available": False}

    def get_map_png(self):
        with self.map_lock:
            return self.map_png

    def telemetry_status(self):
        status = self.telemetry.status()
        status["pose_source"] = "amcl_odom" if status["localization_connected"] else None
        status["pose_frame"] = None
        status["tf_age_seconds"] = None
        for base_frame in self.base_frames:
            try:
                transform = self.tf_buffer.lookup_transform("map", base_frame, Time())
            except TransformException:
                continue
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            values = (translation.x, translation.y, rotation.x, rotation.y, rotation.z, rotation.w)
            if not all(math.isfinite(value) for value in values):
                continue
            stamp = transform.header.stamp
            stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
            age = None
            if stamp_ns:
                age = max(0.0, (self.get_clock().now().nanoseconds - stamp_ns) / 1e9)
                if age > 3.0:
                    continue
            sin_yaw = 2.0 * (rotation.w * rotation.z + rotation.x * rotation.y)
            cos_yaw = 1.0 - 2.0 * (rotation.y**2 + rotation.z**2)
            status.update(
                {
                    "localization_connected": True,
                    "map_position_x": translation.x,
                    "map_position_y": translation.y,
                    "map_heading_rad": math.atan2(sin_yaw, cos_yaw),
                    "pose_source": "tf",
                    "pose_frame": base_frame,
                    "tf_age_seconds": age,
                }
            )
            break
        scan_points = self.scan_points_in_map()
        alignment, dynamic_points = self.scan_map_comparison(scan_points)
        status["scan_points"] = scan_points
        status["dynamic_obstacle_points"] = dynamic_points
        status["scan_map_alignment"] = alignment
        if status["pose_source"] == "tf":
            if not status["lidar_connected"]:
                status["localization_quality"] = "degraded_no_scan"
            elif alignment is None:
                status["localization_quality"] = "checking"
            elif alignment < 0.18:
                status["localization_quality"] = "poor_alignment"
            elif alignment < 0.35:
                status["localization_quality"] = "fair_alignment"
            else:
                status["localization_quality"] = "good"
        elif status["pose_source"] == "amcl_odom":
            status["localization_quality"] = "fallback"
        else:
            status["localization_quality"] = "unavailable"
        return status

    def scan_points_in_map(self):
        frame, stamp, points = self.telemetry.scan_snapshot()
        if not frame or stamp is None or not points:
            return []
        try:
            transform = self.tf_buffer.lookup_transform("map", frame, Time.from_msg(stamp))
        except TransformException:
            try:
                transform = self.tf_buffer.lookup_transform("map", frame, Time())
            except TransformException:
                return []
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        sin_yaw = 2.0 * (rotation.w * rotation.z + rotation.x * rotation.y)
        cos_yaw = 1.0 - 2.0 * (rotation.y**2 + rotation.z**2)
        yaw = math.atan2(sin_yaw, cos_yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        return [
            [round(translation.x + c * x - s * y, 3), round(translation.y + s * x + c * y, 3)]
            for x, y in points
        ]

    def scan_map_comparison(self, points):
        if not points:
            self.dynamic_obstacle_history.clear()
            return None, []
        with self.map_lock:
            metadata = dict(self.map_metadata) if self.map_metadata else None
            cells = self.map_cells
        if not metadata or cells is None:
            return None, []
        width, height = metadata["width"], metadata["height"]
        resolution = metadata["resolution"]
        origin_x, origin_y = metadata["origin_x"], metadata["origin_y"]
        known = matches = 0
        dynamic = []

        radius = max(1, math.ceil(0.25 / resolution))
        for point in points:
            mx = math.floor((point[0] - origin_x) / resolution)
            my = math.floor((point[1] - origin_y) / resolution)
            if not (0 <= mx < width and 0 <= my < height):
                continue
            value = cells[my * width + mx]
            if value < 0:
                continue
            known += 1
            occupied = False
            for row in range(max(0, my - radius), min(height, my + radius + 1)):
                start = row * width
                if any(
                    cells[start + column] >= 50
                    for column in range(max(0, mx - radius), min(width, mx + radius + 1))
                ):
                    occupied = True
                    break
            if occupied:
                matches += 1
            elif value < 50:
                dynamic.append(point)
        alignment = matches / known if known >= 20 else None

        bin_size = 0.2
        current_bins = {
            (math.floor(point[0] / bin_size), math.floor(point[1] / bin_size)) for point in dynamic
        }
        self.dynamic_obstacle_history.append(current_bins)
        occurrences = {}
        for sample in self.dynamic_obstacle_history:
            for cell in sample:
                occurrences[cell] = occurrences.get(cell, 0) + 1
        persistent = {cell for cell, count in occurrences.items() if count >= 2}
        filtered = [
            point
            for point in dynamic
            if (math.floor(point[0] / bin_size), math.floor(point[1] / bin_size)) in persistent
        ]
        return alignment, filtered[:240]

    def receive_camera(self, msg):
        frame = bytes(msg.data)
        if not frame.startswith(b"\xff\xd8"):
            return
        with self.camera_lock:
            self.camera_frame = frame
            self.camera_received = time.monotonic()

    def get_camera_frame(self):
        with self.camera_lock:
            if time.monotonic() - self.camera_received > 2.0:
                return None
            return self.camera_frame

    def set_command(self, linear, angular):
        with self.lock:
            self.command = (linear, angular)
            self.deadline = time.monotonic() + 0.4
            self.active = True

    def set_manual_enabled(self, enabled):
        with self.lock:
            self.manual_enabled = bool(enabled)
            if not self.manual_enabled:
                self.command = (0.0, 0.0)
                self.active = True
                self.deadline = time.monotonic() + 0.4

    def is_manual_enabled(self):
        with self.lock:
            return self.manual_enabled

    def set_initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.06853891945200942
        self.initial_pose_publisher.publish(msg)

    def tick(self):
        with self.lock:
            if not self.active:
                return
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            if time.monotonic() < self.deadline:
                msg.twist.linear.x, msg.twist.angular.z = self.command
            else:
                self.active = False
            self.publisher.publish(msg)


class NetworkMonitor:
    def __init__(self, host):
        self.host = str(ipaddress.ip_address(host))
        self.lock = threading.Lock()
        self.result = None
        self.checked = None
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        while not self.stop_event.is_set():
            rtt = None
            try:
                result = subprocess.run(
                    ["ping", "-n", "-c", "1", "-W", "1", self.host],
                    capture_output=True,
                    text=True,
                    timeout=2,
                    env={**os.environ, "LC_ALL": "C"},
                )
                match = re.search(r"time[=<]([0-9.]+) ms", result.stdout)
                if result.returncode == 0 and match:
                    rtt = float(match.group(1))
            except (OSError, subprocess.TimeoutExpired):
                pass
            with self.lock:
                self.result = rtt
                self.checked = time.monotonic()
            self.stop_event.wait(2)

    def status(self):
        with self.lock:
            fresh = self.checked is not None and time.monotonic() - self.checked < 5
            rtt = self.result if fresh else None
            return {"host": self.host, "rtt_ms": rtt, "reachable": rtt is not None}

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=3)


class SystemLog:
    def __init__(self, database):
        self.database = database
        self.path = RUNTIME_ROOT / "logs" / "system.log"
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.touch(mode=0o600, exist_ok=True)
        self.path.chmod(0o600)
        self.lock = threading.Lock()

    def append(self, level, message):
        entry = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "level": level, "message": message}
        line = json.dumps(entry, ensure_ascii=False) + "\n"
        with self.lock:
            with self.path.open("a", encoding="utf-8") as stream:
                stream.write(line)
        self.database.add_system_log(entry)
        return entry

    def recent(self, limit=500):
        with self.lock:
            with self.path.open(encoding="utf-8") as stream:
                lines = deque(stream, maxlen=limit)
        entries = []
        for line in lines:
            try:
                entry = json.loads(line)
                if all(isinstance(entry.get(key), str) for key in ("time", "level", "message")):
                    entries.append(entry)
            except (json.JSONDecodeError, TypeError):
                pass
        return entries


class Handler(SimpleHTTPRequestHandler):
    PUBLIC_LOGIN_FILES = frozenset(
        {
            "/login.html",
            "/assets/css/login.css",
            "/assets/js/login.js",
            "/assets/login-background.mp4",
            "/assets/smart-factory.png",
        }
    )

    def redirect(self, location):
        self.send_response(302)
        self.send_header("Location", location)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", "0")
        self.end_headers()

    def send_head(self):
        path = urlsplit(self.path).path
        if path not in self.PUBLIC_LOGIN_FILES and not auth.valid(self.headers):
            self.redirect("/login.html")
            return None
        allowed = {
            "/",
            "/index.html",
            "/login.html",
            "/blackbox.html",
            "/assets/css/styles.css",
            "/assets/css/camera.css",
            "/assets/css/log-overlay.css",
            "/assets/css/login.css",
            "/assets/css/blackbox.css",
            "/assets/js/app.js",
            "/assets/js/bridge.js",
            "/assets/js/login.js",
            "/assets/js/blackbox.js",
            "/assets/js/map3d.js",
        }
        assets = {f"/assets/{p.name}" for p in (WEB_ROOT / "assets").iterdir() if p.is_file()}
        if path not in allowed | assets:
            self.send_error(404)
            return None
        return super().send_head()

    def log_message(self, *_):
        pass

    def respond(self, code, payload):
        data = json.dumps(payload).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = urlsplit(self.path).path
        if path not in self.PUBLIC_LOGIN_FILES and not auth.valid(self.headers):
            if path.startswith("/api/"):
                self.respond(401, {"error": "login required"})
            else:
                self.redirect("/login.html")
            return
        if path == "/login.html" and auth.valid(self.headers):
            self.redirect("/")
            return
        if self.path.split("?", 1)[0] == "/api/camera.jpg":
            frame = drive.get_camera_frame()
            if frame is None:
                self.respond(503, {"error": "camera frame unavailable"})
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(frame)))
            self.end_headers()
            try:
                self.wfile.write(frame)
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif path == "/api/map.png":
            image = drive.get_map_png()
            if image is None:
                self.respond(503, {"error": "map unavailable"})
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/png")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(image)))
            self.end_headers()
            self.wfile.write(image)
        elif self.path == "/api/status":
            self.respond(
                200,
                {
                    "subscribers": drive.publisher.get_subscription_count(),
                    "topic": "/unity/cmd_vel_manual",
                    "battery": drive.battery_status(),
                    "manual_enabled": drive.is_manual_enabled(),
                    "network": network.status(),
                    "map": drive.map_status(),
                    "telemetry": drive.telemetry_status(),
                    "mission": patrol.status(),
                    "keepout": keepout.status(),
                    "safety": control.status(),
                },
            )
        elif self.path == "/api/mission/catalog":
            self.respond(200, patrol.catalog())
        elif self.path == "/api/me":
            session = auth.session(self.headers)
            self.respond(200, {"username": session["username"], "role": session["role"]})
        elif self.path == "/api/logs":
            self.respond(200, {"entries": system_log.recent()})
        elif path == "/api/snapshots":
            entries = []
            for item in sorted(snapshot_dir.glob("*.jpg"), reverse=True):
                try:
                    stat = item.stat()
                    entries.append(
                        {
                            "filename": item.name,
                            "size": stat.st_size,
                            "modified": datetime.fromtimestamp(stat.st_mtime).isoformat(
                                timespec="seconds"
                            ),
                            "url": f"/api/snapshots/{item.name}",
                        }
                    )
                except OSError:
                    pass
            self.respond(200, {"entries": entries})
        elif path.startswith("/api/snapshots/"):
            filename = path.rsplit("/", 1)[-1]
            if not re.fullmatch(r"\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}_\d{3}\.jpg", filename):
                self.send_error(404)
                return
            image_path = snapshot_dir / filename
            try:
                data = image_path.read_bytes()
            except OSError:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "private, max-age=3600")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        else:
            super().do_GET()

    def do_POST(self):
        origin = self.headers.get("Origin")
        if self.headers.get("Sec-Fetch-Site") == "cross-site" or (
            origin and urlsplit(origin).netloc != self.headers.get("Host")
        ):
            self.respond(403, {"error": "same-origin request required"})
            return
        if self.path == "/api/login":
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
                if not token:
                    self.respond(status, {"error": "login failed"})
                    return
                self.send_response(200)
                self.send_header(
                    "Set-Cookie",
                    f"limo_session={token}; HttpOnly; SameSite=Strict; Path=/; Max-Age=28800",
                )
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", "0")
                self.end_headers()
            except (ValueError, TypeError):
                self.respond(400, {"error": "invalid login request"})
            return
        if not auth.valid(self.headers):
            self.respond(401, {"error": "login required"})
            return
        if self.path in (
            "/api/safety/estop",
            "/api/safety/release",
            "/api/events/status",
            "/api/events/retry",
        ):
            if not auth.can_control(self.headers):
                self.respond(403, {"error": "administrator role required"})
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 4096 or self.headers.get("Content-Type") != "application/json":
                    raise ValueError("JSON 요청이 필요합니다.")
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError("잘못된 요청 형식입니다.")
                if self.path.startswith("/api/safety/"):
                    drive.set_manual_enabled(False)
                    result = control.emergency(
                        self.path.endswith("/estop"), data.get("acknowledgement") is True
                    )
                elif self.path.endswith("/status"):
                    result = {"result_code": control.event_status(data)}
                else:
                    result = {"result_code": control.retry_event(data["event_id"])}
                self.respond(200, {"ok": True, **result})
            except (ValueError, KeyError, OSError, RuntimeError) as error:
                self.respond(409, {"error": str(error)})
            return
        if self.path == "/api/logout":
            auth.logout(self.headers)
            self.send_response(200)
            self.send_header(
                "Set-Cookie", "limo_session=; HttpOnly; SameSite=Strict; Path=/; Max-Age=0"
            )
            self.send_header("Content-Length", "0")
            self.end_headers()
            return
        if self.path == "/api/snapshot":
            frame = drive.get_camera_frame()
            if frame is None:
                self.respond(503, {"error": "camera frame unavailable"})
                return
            stamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S_%f")[:-3]
            filename = f"{stamp}.jpg"
            try:
                with (snapshot_dir / filename).open("xb") as stream:
                    stream.write(frame)
                database.add_snapshot(
                    filename, datetime.now().isoformat(timespec="milliseconds"), len(frame)
                )
                self.respond(201, {"filename": filename})
            except OSError:
                self.respond(500, {"error": "snapshot write failed"})
            return
        if self.path == "/api/logs":
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 2048 or self.headers.get("Content-Type") != "application/json":
                    raise ValueError()
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError()
                message = data.get("message")
                level = data.get("level", "INFO")
                if (
                    not isinstance(message, str)
                    or not message.strip()
                    or len(message) > 500
                    or level not in {"INFO", "WARN", "ERROR", "SUCCESS"}
                ):
                    raise ValueError()
                self.respond(201, system_log.append(level, message.strip()))
            except (ValueError, TypeError, json.JSONDecodeError):
                self.respond(400, {"error": "invalid log entry"})
            return
        if self.path == "/api/localization":
            if self.headers.get("Content-Type") != "application/json":
                self.respond(403, {"error": "same-origin JSON required"})
                return
            if not auth.can_control(self.headers):
                self.respond(403, {"error": "administrator role required"})
                return
            if drive.initial_pose_publisher.get_subscription_count() == 0:
                self.respond(409, {"error": "AMCL /initialpose subscriber unavailable"})
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 256:
                    raise ValueError()
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError()
                x, y, yaw = (float(data[key]) for key in ("x", "y", "yaw"))
                if (
                    not all(math.isfinite(value) for value in (x, y, yaw))
                    or abs(x) > 10000
                    or abs(y) > 10000
                    or abs(yaw) > math.tau
                ):
                    raise ValueError()
                drive.set_initial_pose(x, y, yaw)
                self.respond(200, {"ok": True, "topic": "/initialpose"})
            except (ValueError, KeyError, TypeError, json.JSONDecodeError):
                self.respond(400, {"error": "invalid localization pose"})
            return
        if self.path == "/api/mission/cancel":
            if not auth.can_control(self.headers):
                self.respond(403, {"error": "administrator role required"})
                return
            drive.set_command(0.0, 0.0)
            try:
                patrol.cancel()
                self.respond(200, {"ok": True, "mission": patrol.status()})
            except MissionConfigError as error:
                self.respond(409, {"error": str(error)})
            return
        if self.path in ("/api/drive/enable", "/api/drive/disable"):
            if not auth.can_control(self.headers):
                self.respond(403, {"error": "administrator role required"})
                return
            drive.set_manual_enabled(self.path == "/api/drive/enable")
            system_log.append(
                "WARN" if self.path == "/api/drive/enable" else "SUCCESS",
                f"수동 제어 {'활성화' if self.path == '/api/drive/enable' else '비활성화'}",
            )
            self.respond(200, {"ok": True, "manual_enabled": drive.is_manual_enabled()})
            return
        if self.path == "/api/keepout":
            if not auth.can_control(self.headers):
                self.respond(403, {"error": "administrator role required"})
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 256 or self.headers.get("Content-Type") != "application/json":
                    raise ValueError()
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError()
                zone = keepout.add_zone(data["x"], data["y"], data.get("radius_m"))
                system_log.append(
                    "WARN", f"이동 금지 구역 등록 요청 · x={zone['center_x']}, y={zone['center_y']}"
                )
                self.respond(202, {"ok": True, "zone": zone, "keepout": keepout.status()})
            except (RuntimeError, OSError) as error:
                self.respond(409, {"error": str(error)})
            except (ValueError, KeyError, TypeError, json.JSONDecodeError) as error:
                self.respond(400, {"error": str(error) or "invalid keepout zone"})
            return
        if self.path == "/api/mission":
            if self.headers.get("Content-Type") != "application/json":
                self.respond(403, {"error": "same-origin JSON required"})
                return
            if not auth.can_control(self.headers):
                self.respond(403, {"error": "administrator role required"})
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 256:
                    raise ValueError()
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError()
                trajectory_id = data.get("trajectory_id")
                if not isinstance(trajectory_id, str) or not trajectory_id:
                    raise ValueError()
                drive.set_command(0.0, 0.0)
                patrol.start_trajectory(trajectory_id)
                self.respond(202, {"ok": True, "mission": patrol.status()})
            except MissionConfigError as error:
                self.respond(409, {"error": str(error)})
            except (ValueError, TypeError, json.JSONDecodeError):
                self.respond(400, {"error": "invalid mission request"})
            return
        if self.path != "/api/command":
            self.respond(404, {"error": "unknown endpoint"})
            return

        if (
            self.headers.get("Content-Type") != "application/json"
            or self.headers.get("Sec-Fetch-Site") == "cross-site"
        ):
            self.respond(403, {"error": "same-origin JSON required"})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 256:
                raise ValueError("invalid request size")
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError()
            linear, angular = float(data["linear"]), float(data["angular"])
            if (
                not all(math.isfinite(x) for x in (linear, angular))
                or abs(linear) > 0.5
                or abs(angular) > 0.8
            ):
                raise ValueError("speed out of range")

            if not auth.can_control(self.headers):
                self.respond(403, {"error": "administrator role required"})
                return
            if (linear or angular) and control.status()["blocked"]:
                self.respond(409, {"error": "안전 상태가 주행을 허용하지 않습니다."})
                return
            if (linear or angular) and drive.publisher.get_subscription_count() == 0:
                self.respond(409, {"error": "/unity/cmd_vel_manual subscriber unavailable"})
                return
            if (linear or angular) and not drive.is_manual_enabled():
                self.respond(409, {"error": "manual control is disabled"})
                return
            if (linear or angular) and patrol.status()["state"] in (
                "PATROLLING",
                "INSPECTING",
                "RETURNING",
            ):
                patrol.cancel()
            drive.set_command(linear, angular)
            self.respond(200, {"ok": True})
        except (ValueError, KeyError, TypeError):
            self.respond(400, {"error": "invalid command"})

    def do_DELETE(self):
        origin = self.headers.get("Origin")
        if self.headers.get("Sec-Fetch-Site") == "cross-site" or (
            origin and urlsplit(origin).netloc != self.headers.get("Host")
        ):
            self.respond(403, {"error": "same-origin request required"})
            return
        if not auth.valid(self.headers):
            self.respond(401, {"error": "login required"})
            return
        if not auth.can_control(self.headers):
            self.respond(403, {"error": "administrator role required"})
            return
        if urlsplit(self.path).path == "/api/keepout":
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 256 or self.headers.get("Content-Type") != "application/json":
                    raise ValueError()
                data = json.loads(self.rfile.read(size))
                if not isinstance(data, dict):
                    raise ValueError()
                zone_id = data.get("id")
                if not isinstance(zone_id, str) or not zone_id:
                    raise ValueError()
                removed = keepout.remove_zone(zone_id)
                system_log.append("SUCCESS", f"이동 금지 구역 삭제 · {removed['zone_id']}")
                self.respond(200, {"ok": True, "removed": removed, "keepout": keepout.status()})
            except KeyError as error:
                self.respond(404, {"error": str(error.args[0])})
            except (RuntimeError, OSError) as error:
                self.respond(409, {"error": str(error)})
            except (ValueError, TypeError, json.JSONDecodeError):
                self.respond(400, {"error": "invalid keepout delete request"})
            return
        if urlsplit(self.path).path != "/api/snapshots":
            self.respond(404, {"error": "unknown endpoint"})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 65536 or self.headers.get("Content-Type") != "application/json":
                raise ValueError()
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError()
            if data.get("all") is True:
                filenames = [item.name for item in snapshot_dir.glob("*.jpg")]
            else:
                filenames = data.get("filenames")
                if not isinstance(filenames, list) or not filenames or len(filenames) > 1000:
                    raise ValueError()
            pattern = r"\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}_\d{3}\.jpg"
            if not all(isinstance(name, str) and re.fullmatch(pattern, name) for name in filenames):
                raise ValueError()
            filenames = list(dict.fromkeys(filenames))
        except (ValueError, TypeError, json.JSONDecodeError):
            self.respond(400, {"error": "invalid snapshot delete request"})
            return

        deleted, failed = [], []
        for filename in filenames:
            try:
                (snapshot_dir / filename).unlink(missing_ok=True)
                deleted.append(filename)
            except OSError:
                failed.append(filename)
        database.delete_snapshots(deleted)
        if failed:
            self.respond(
                500,
                {
                    "error": "some snapshot files could not be deleted",
                    "deleted": deleted,
                    "failed": failed,
                },
            )
            return
        self.respond(200, {"deleted": deleted, "count": len(deleted)})


class PublicHandler(SimpleHTTPRequestHandler):
    ALLOWED_FILES = frozenset(
        {
            "/assets/css/styles.css",
            "/assets/css/camera.css",
            "/assets/css/log-overlay.css",
            "/assets/js/app.js",
            "/assets/js/bridge.js",
            "/assets/js/map3d.js",
        }
    )

    def log_message(self, *_):
        pass

    def respond(self, code, payload):
        data = json.dumps(payload).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        path = urlsplit(self.path).path
        if path in {"/", "/index.html"}:
            html = (WEB_ROOT / "index.html").read_text(encoding="utf-8")
            html = html.replace(
                '<script src="/assets/js/app.js',
                '<script>window.PUBLIC_DASHBOARD=true;</script><script src="/assets/js/app.js',
                1,
            )
            data = html.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/api/camera.jpg":
            frame = drive.get_camera_frame()
            if frame is None:
                self.respond(503, {"error": "camera frame unavailable"})
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Length", str(len(frame)))
            self.end_headers()
            try:
                self.wfile.write(frame)
            except (BrokenPipeError, ConnectionResetError):
                pass
            return
        if path == "/api/status":
            self.respond(
                200,
                {
                    "robot_connected": drive.publisher.get_subscription_count() > 0,
                    "battery": drive.battery_status(),
                    "network": network.status(),
                    "map": drive.map_status(),
                    "telemetry": drive.telemetry_status(),
                    "keepout": keepout.status(),
                },
            )
            return
        if path == "/api/map.png":
            image = drive.get_map_png()
            if image is None:
                self.respond(503, {"error": "map unavailable"})
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/png")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(image)))
            self.end_headers()
            self.wfile.write(image)
            return
        assets = {
            f"/assets/{item.name}" for item in (WEB_ROOT / "assets").iterdir() if item.is_file()
        }
        if path not in self.ALLOWED_FILES | assets:
            self.respond(403, {"error": "public endpoint not allowed"})
            return
        return super().do_GET()

    def do_POST(self):
        self.respond(403, {"error": "public dashboard is read-only"})

    def do_DELETE(self):
        self.respond(403, {"error": "public dashboard is read-only"})


if __name__ == "__main__":
    auth = Auth()
    database = DashboardDatabase(RUNTIME_ROOT / "data" / "dashboard.db")
    system_log = SystemLog(database)
    snapshot_dir = RUNTIME_ROOT / "blackbox"
    snapshot_dir.mkdir(parents=True, exist_ok=True)
    database.sync_snapshots(snapshot_dir)

    bind_host = os.environ.get("DASHBOARD_BIND_HOST", "127.0.0.1")
    server = ThreadingHTTPServer((bind_host, 8080), partial(Handler, directory=str(WEB_ROOT)))
    public_bind_host = os.environ.get("PUBLIC_DASHBOARD_BIND_HOST", "127.0.0.1")
    public_port = int(os.environ.get("PUBLIC_DASHBOARD_PORT", "8081"))
    public_server = ThreadingHTTPServer(
        (public_bind_host, public_port),
        partial(PublicHandler, directory=str(WEB_ROOT)),
    )
    rclpy.init()
    drive = Drive(database)
    patrol = PatrolLimo()
    keepout = KeepoutManager()
    control = ControlClient()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(drive)
    executor.add_node(patrol)
    executor.add_node(keepout)
    executor.add_node(control)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    network = NetworkMonitor(os.environ.get("LIMO_ROBOT_IP", "192.168.210.200"))
    public_thread = threading.Thread(target=public_server.serve_forever, daemon=True)
    public_thread.start()
    print(f"Dashboard listening on {bind_host}:8080", flush=True)
    print(f"Public read-only dashboard listening on {public_bind_host}:{public_port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            drive.set_command(0.0, 0.0)
            drive.tick()
        server.server_close()
        public_server.shutdown()
        public_server.server_close()
        public_thread.join(timeout=2)
        network.close()
        if rclpy.ok():
            try:
                patrol.cancel()
            except MissionConfigError:
                pass
            executor.shutdown(timeout_sec=2.0)
            rclpy.shutdown()
        thread.join(timeout=2)
        control.destroy_node()
        keepout.destroy_node()
        patrol.destroy_node()
        drive.destroy_node()
