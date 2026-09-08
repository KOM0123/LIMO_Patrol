"""Visualization-only cloud accumulation. Never publishes TF or motion."""

from concurrent.futures import ThreadPoolExecutor
import math
from pathlib import Path
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener
from unity_interfaces.msg import Map3dState
from unity_vision.localizer_core import _quaternion_rotate
from unity_vision.map3d_core import VoxelCloud

IMPLEMENTATION_STATUS = 'implemented_build_verified'


class Mapper3d(Node):
    """Drop input while saving, bound per-frame work and preserve map versions."""

    def __init__(self):
        super().__init__('unity_3d_mapper')
        self.config = {}
        for name in ('runtime_root', 'map_id', 'map_version', 'cloud_topic'):
            self.declare_parameter(name, rclpy.Parameter.Type.STRING)
            value = self.get_parameter(name).value
            if not value:
                raise ValueError(f'{name} required')
            self.config[name] = value
        self.root = Path(self.config['runtime_root'])
        self.output = self.root / 'maps_3d'
        if (not self.root.is_absolute() or self.root.is_symlink()
                or not self.output.is_dir() or self.output.is_symlink()):
            raise ValueError('pre-created runtime_root/maps_3d required')
        for name in ('voxel_size_m', 'max_update_hz', 'save_interval_sec'):
            self.declare_parameter(name, rclpy.Parameter.Type.DOUBLE)
            value = self.get_parameter(name).value
            if value is None or not math.isfinite(value) or value <= 0:
                raise ValueError(f'positive finite {name} required')
            self.config[name] = value
        self.declare_parameter('max_voxels', 200000)
        self.declare_parameter('max_points_per_frame', 20000)
        self.max_points = self.get_parameter('max_points_per_frame').value
        if type(self.max_points) is not int or self.max_points <= 0:
            raise ValueError('positive point limit required')
        self.cloud = VoxelCloud(self.config['voxel_size_m'],
                                self.get_parameter('max_voxels').value)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pub = self.create_publisher(Map3dState, '/unity/map3d/state', 1)
        self.state = Map3dState(map_id=self.config['map_id'],
                                map_version=self.config['map_version'])
        self.last_update = None
        self.last_save = time.monotonic()
        self.future = None
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.create_subscription(PointCloud2, self.config['cloud_topic'],
                                 self.on_cloud, qos_profile_sensor_data)
        self.create_timer(1., self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_cloud(self, message):
        now = time.monotonic()
        if self.future is not None:
            return
        if (self.last_update is not None
                and now - self.last_update < 1. / self.config['max_update_hz']):
            return
        self.last_update = now
        try:
            if not message.header.frame_id or (
                    message.header.stamp.sec == 0 and message.header.stamp.nanosec == 0):
                raise ValueError('INVALID_CLOUD_HEADER')
            tf = self.tf.lookup_transform('map', message.header.frame_id,
                                          Time.from_msg(message.header.stamp)).transform
            q = (tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w)
            translation = (tf.translation.x, tf.translation.y, tf.translation.z)
            if (not all(math.isfinite(v) for v in (*q, *translation))
                    or not math.isclose(sum(v * v for v in q), 1., abs_tol=1e-5)):
                raise ValueError('INVALID_TF')
            count = message.width * message.height
            if (count <= 0 or message.point_step <= 0
                    or message.row_step != message.width * message.point_step
                    or len(message.data) != message.row_step * message.height
                    or message.is_bigendian):
                raise ValueError('PACKED_LITTLE_ENDIAN_CLOUD_REQUIRED')
            stride = max(1, math.ceil(count / self.max_points))
            points = point_cloud2.read_points(message, field_names=('x', 'y', 'z'),
                                              skip_nans=False)
            # read_points returns a NumPy view in this Humble installation.
            # Slicing avoids iterating over every skipped point in Python.
            sampled = points[::stride]
            transformed = (tuple(v + t for v, t in zip(
                _quaternion_rotate(q, point), translation)) for point in sampled)
            self.cloud.add(transformed)
            self.state.reason_code = 'CAPACITY_REACHED' if self.cloud.full else 'OK'
        except (TransformException, ValueError, TypeError, AssertionError) as exc:
            self.state.reason_code = 'CLOUD_REJECTED: ' + str(exc)

    def tick(self):
        now = time.monotonic()
        if self.future is not None and self.future.done():
            try:
                path = self.future.result()
                self.state.path = str(path.relative_to(self.root))
                self.state.last_saved_stamp = self.get_clock().now().to_msg()
            except (OSError, ValueError) as exc:
                self.state.reason_code = 'SAVE_FAILED: ' + str(exc)
            self.future = None
            self.last_save = now
        if (self.future is None and self.cloud.points
                and now - self.last_save >= self.config['save_interval_sec']):
            self.future = self.worker.submit(self.cloud.save, self.output)
        self.state.save_in_progress = self.future is not None
        self.state.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.state)

    def destroy_node(self):
        self.worker.shutdown(wait=True)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Mapper3d()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
