"""장비·파일·Nav2 상태의 신선도를 확인하고 출발 준비 상태를 발행한다."""

import math
import os
import tempfile
import time
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

from lifecycle_msgs.srv import GetState

from nav2_msgs.action import NavigateToPose

from nav_msgs.msg import Odometry

import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import CameraInfo, Image, LaserScan
from vision_msgs.msg import Detection2DArray

from tf2_ros import Buffer, TransformException, TransformListener

from unity_interfaces.msg import (
    ComponentReadiness,
    LocalizedDetectionArray,
    LimoStatusSnapshot,
    Readiness,
    SafetyState,
    VelocitySource,
)

from unity_utils.startup_core import StartupReadinessModel


IMPLEMENTATION_STATUS = "implemented_offline_tested"
COMPONENTS = (
    "base",
    "lidar",
    "camera",
    "odometry",
    "tf",
    "assets",
    "navigation",
    "perception",
    "storage",
    "safety",
    "velocity_arbiter",
)


def _required(node, name, parameter_type):
    node.declare_parameter(name, parameter_type)
    value = node.get_parameter(name).value
    if value is None or value == "" or value == []:
        raise RuntimeError(f"required parameter {name!r} was not set")
    return value


def check_assets(paths):
    if not paths:
        return False, "ASSETS_NOT_CONFIGURED", "no required assets configured"
    for raw in paths:
        path = Path(raw)
        try:
            if raw.startswith("package://"):
                package, relative = raw[len("package://") :].split("/", 1)
                path = Path(get_package_share_directory(package)) / relative
            if not path.is_file() or path.stat().st_size == 0:
                return False, "ASSET_INVALID", str(path)
            with path.open("rb") as stream:
                stream.read(1)
        except (OSError, LookupError, ValueError) as exc:
            return False, "ASSET_UNREADABLE", f"{path}: {exc}"
    return True, "OK", f"{len(paths)} required assets readable"


def check_storage(path):
    root = Path(path)
    if not root.is_dir() or root.is_symlink():
        return False, "STORAGE_INVALID", str(root)
    probe = None
    try:
        descriptor, probe = tempfile.mkstemp(prefix=".readiness-", dir=root)
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(b"readiness\n")
            stream.flush()
            os.fsync(stream.fileno())
        Path(probe).unlink()
        probe = None
        directory = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    except OSError as exc:
        if probe is not None:
            try:
                Path(probe).unlink()
            except OSError:
                pass
        return False, "STORAGE_WRITE_FAILED", str(exc)
    return True, "OK", "append storage write and fsync probe passed"


class StartupMonitor(Node):
    def __init__(self):
        super().__init__("unity_startup_monitor")
        timeout = float(_required(self, "freshness_timeout_sec", rclpy.Parameter.Type.DOUBLE))
        rate = float(_required(self, "publish_rate_hz", rclpy.Parameter.Type.DOUBLE))
        if not math.isfinite(rate) or rate <= 0:
            raise RuntimeError("publish_rate_hz must be positive")
        self._assets = tuple(
            _required(self, "required_asset_paths", rclpy.Parameter.Type.STRING_ARRAY)
        )
        self._storage_path = _required(self, "event_storage_path", rclpy.Parameter.Type.STRING)
        lifecycle_names = tuple(
            _required(self, "required_lifecycle_nodes", rclpy.Parameter.Type.STRING_ARRAY)
        )
        self._expected_cmd_vel_node = _required(
            self, "expected_cmd_vel_node", rclpy.Parameter.Type.STRING
        )
        self._model = StartupReadinessModel(COMPONENTS, timeout)
        self._publisher = self.create_publisher(Readiness, "/unity/system/readiness", 1)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._navigate = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self._lifecycle = {
            name: self.create_client(GetState, f"{name}/get_state") for name in lifecycle_names
        }
        self._lifecycle_state = dict.fromkeys(lifecycle_names)
        self._lifecycle_pending = {}
        self._lifecycle_received = {}
        self._lifecycle_started = {}
        self._lifecycle_timeout = timeout
        self._camera_seen = {"rgb": None, "depth": None, "info": None}
        self._velocity_seen = None
        self._perception_seen = dict.fromkeys(("liquid", "yolo", "image", "localized", "confirmed"))
        self.create_subscription(LimoStatusSnapshot, "/unity/limo_status", self._on_base, 1)
        self.create_subscription(
            LaserScan, "/scan", lambda _: self._fresh("lidar"), qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/camera/color/image_raw", lambda _: self._camera("rgb"), qos_profile_sensor_data
        )
        self.create_subscription(
            Image,
            "/camera/depth/image_raw",
            lambda _: self._camera("depth"),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            CameraInfo,
            "/camera/color/camera_info",
            lambda _: self._camera("info"),
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Odometry,
            "/odometry/filtered",
            lambda _: self._fresh("odometry"),
            qos_profile_sensor_data,
        )
        for stage, topic, message_type in (
            ("liquid", "/unity/liquid_detections", Detection2DArray),
            ("yolo", "/unity/yolo_detections", Detection2DArray),
            ("image", "/unity/detection_image", Image),
            ("localized", "/unity/localized_detections", LocalizedDetectionArray),
            ("confirmed", "/unity/confirmed_detections", LocalizedDetectionArray),
        ):
            self.create_subscription(
                message_type,
                topic,
                lambda _, name=stage: self._perception(name),
                qos_profile_sensor_data,
            )
        self.create_subscription(SafetyState, "/unity/safety/state", self._on_safety, 1)
        self.create_subscription(VelocitySource, "/unity/velocity/source", self._on_velocity, 1)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1 / rate, self._tick, clock=self._steady_clock)
        self._tick()

    def _now(self):
        return time.monotonic_ns()

    def _observe(self, component, ready, reason="OK", message="ready"):
        self._model.observe(
            component, ready=ready, reason_code=reason, message=message, now_ns=self._now()
        )

    def _fresh(self, component):
        self._observe(component, True)

    def _camera(self, name):
        self._camera_seen[name] = self._now()
        if all(value is not None for value in self._camera_seen.values()):
            now = self._now()
            self._model.observe(
                "camera",
                ready=True,
                reason_code="OK",
                message="RGB, depth and camera info received",
                now_ns=now,
                observed_ns=min(self._camera_seen.values()),
            )

    def _perception(self, stage):
        self._perception_seen[stage] = self._now()
        if all(value is not None for value in self._perception_seen.values()):
            # 가장 오래된 단계의 수신 시각으로 전체 파이프라인의 신선도를 판정한다.
            self._model.observe(
                "perception",
                ready=True,
                reason_code="OK",
                message="all perception stages received",
                now_ns=self._now(),
                observed_ns=min(self._perception_seen.values()),
            )

    def _on_velocity(self, _message):
        self._velocity_seen = self._now()

    def _on_base(self, message):
        ready = (
            message.has_received
            and not message.stale
            and message.raw.error_code == 0
            and message.raw.motion_mode == 0
        )
        self._observe(
            "base",
            ready,
            "OK" if ready else "BASE_UNHEALTHY",
            (
                "fresh four-differential base"
                if ready
                else "base missing, stale, faulted or wrong motion mode"
            ),
        )

    def _on_safety(self, message):
        ready = message.state in ("NORMAL", "SLOW", "RETURN_REQUIRED")
        self._observe("safety", ready, "OK" if ready else "SAFETY_BLOCKED", message.reason_code)

    def _request_lifecycle(self):
        for name, client in self._lifecycle.items():
            pending = self._lifecycle_pending.get(name)
            if pending is not None and not pending.done():
                if time.monotonic() - self._lifecycle_started[name] < self._lifecycle_timeout:
                    continue
                client.remove_pending_request(pending)
                pending.cancel()
                self._lifecycle_state[name] = False
            if not client.service_is_ready():
                self._lifecycle_state[name] = False
                continue
            future = client.call_async(GetState.Request())
            self._lifecycle_pending[name] = future
            self._lifecycle_started[name] = time.monotonic()

            def completed(done, node_name=name):
                if self._lifecycle_pending.get(node_name) is not done:
                    return
                try:
                    self._lifecycle_received[node_name] = time.monotonic()
                    self._lifecycle_state[node_name] = done.result().current_state.label == "active"

                except Exception:  # noqa: B902
                    self._lifecycle_state[node_name] = False

            future.add_done_callback(completed)

    def _check_navigation(self):
        self._request_lifecycle()
        inactive = [
            name
            for name, active in self._lifecycle_state.items()
            if (
                active is not True
                or time.monotonic() - self._lifecycle_received.get(name, -float("inf"))
                >= self._lifecycle_timeout
            )
        ]
        ready = not inactive and self._navigate.server_is_ready()
        message = (
            "Nav2 lifecycle active and action ready"
            if ready
            else "inactive or unknown: " + ", ".join(inactive)
        )
        self._observe("navigation", ready, "OK" if ready else "NAVIGATION_NOT_READY", message)

    def _check_tf(self):
        pairs = (("map", "base_link"), ("base_link", "laser_link"), ("base_link", "camera_link"))
        missing = []
        for target, source in pairs:
            try:
                transform = self._tf_buffer.lookup_transform(target, source, rclpy.time.Time())
                if target == "map":
                    stamp = transform.header.stamp
                    age = self.get_clock().now().nanoseconds - (
                        stamp.sec * 1_000_000_000 + stamp.nanosec
                    )
                    if age < 0 or age >= self._lifecycle_timeout * 1_000_000_000:
                        missing.append(f"{target}->{source} (stale)")
            except TransformException:
                missing.append(f"{target}->{source}")
        self._observe(
            "tf",
            not missing,
            "OK" if not missing else "TF_MISSING",
            "required transforms available" if not missing else ", ".join(missing),
        )

    def _check_cmd_vel(self):
        publishers = self.get_publishers_info_by_topic("/cmd_vel")
        names = [item.node_name for item in publishers]
        ready = names == [self._expected_cmd_vel_node]
        if ready and self._velocity_seen is not None:
            now = self._now()
            self._model.observe(
                "velocity_arbiter",
                ready=True,
                reason_code="OK",
                message=repr(names),
                now_ns=now,
                observed_ns=self._velocity_seen,
            )
        else:
            reason = "VELOCITY_NOT_OBSERVED" if ready else "CMD_VEL_OWNERSHIP"
            self._observe("velocity_arbiter", False, reason, repr(names))

    def _tick(self):
        ready, reason, message = check_assets(self._assets)
        self._observe("assets", ready, reason, message)
        ready, reason, message = check_storage(self._storage_path)
        self._observe("storage", ready, reason, message)
        self._check_tf()
        self._check_navigation()
        self._check_cmd_vel()
        now = self._now()
        results = self._model.evaluate(now)
        stamp = self.get_clock().now().to_msg()
        components = [
            ComponentReadiness(
                component=item.component,
                ready=item.ready,
                reason_code=item.reason_code,
                message=item.message,
                stamp=stamp,
            )
            for item in results
        ]
        self._publisher.publish(
            Readiness(stamp=stamp, ready=all(item.ready for item in results), components=components)
        )


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = StartupMonitor()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
