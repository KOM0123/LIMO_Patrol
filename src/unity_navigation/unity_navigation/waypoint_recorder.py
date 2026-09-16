"""Record AMCL poses directly in the project's waypoint catalog schema."""

import argparse
import math
from pathlib import Path
import threading

from geometry_msgs.msg import PoseWithCovarianceStamped
import rclpy
from rclpy.node import Node
import yaml


def quaternion_to_yaw(x, y, z, w):
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def empty_catalog(map_id, map_version):
    return {
        'schema_version': 1,
        'kind': 'waypoint_template',
        'runtime_enabled': True,
        'map_id': str(map_id),
        'map_version': str(map_version),
        'frame_id': 'map',
        'home_waypoint': None,
        'waypoints': {},
    }


class WaypointRecorder(Node):
    def __init__(self, output_path, map_id, map_version):
        super().__init__('unity_waypoint_recorder')
        self.output_path = Path(output_path).expanduser().resolve()
        self.latest_pose = None
        self.catalog = self._load_or_create(map_id, map_version)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._on_pose, 10)

    def _load_or_create(self, map_id, map_version):
        if not self.output_path.exists():
            return empty_catalog(map_id, map_version)
        with self.output_path.open(encoding='utf-8') as handle:
            catalog = yaml.safe_load(handle)
        expected = (str(map_id), str(map_version))
        actual = (str(catalog.get('map_id')), str(catalog.get('map_version')))
        if actual != expected or catalog.get('kind') != 'waypoint_template':
            raise ValueError(
                f'waypoint catalog identity mismatch: {actual} != {expected}')
        if not isinstance(catalog.get('waypoints'), dict):
            raise ValueError('waypoints must be a mapping keyed by unique name')
        return catalog

    def _on_pose(self, message):
        self.latest_pose = message

    def save_current_pose(self, name):
        name = name.strip()
        if not name:
            raise ValueError('waypoint name is required')
        if name in self.catalog['waypoints']:
            raise ValueError(f'duplicate waypoint name: {name}')
        if self.latest_pose is None:
            raise RuntimeError('no /amcl_pose received; set the initial pose first')
        pose = self.latest_pose.pose.pose
        orientation = pose.orientation
        self.catalog['waypoints'][name] = {
            'pose': {
                'x': round(float(pose.position.x), 4),
                'y': round(float(pose.position.y), 4),
                'yaw': round(quaternion_to_yaw(
                    orientation.x, orientation.y,
                    orientation.z, orientation.w), 4),
            },
            'dwell_sec': 0.0,
        }
        self.output_path.parent.mkdir(parents=True, exist_ok=True)
        with self.output_path.open('w', encoding='utf-8') as handle:
            yaml.safe_dump(
                self.catalog, handle, allow_unicode=True, sort_keys=False)


def _input_loop(recorder):
    print('현재 위치를 저장할 고유 waypoint 이름을 입력하세요. Ctrl+C로 종료합니다.')
    while rclpy.ok():
        try:
            name = input('waypoint 이름: ')
            recorder.save_current_pose(name)
            print(f'저장 완료: {name.strip()}')
        except (EOFError, KeyboardInterrupt):
            return
        except (RuntimeError, ValueError) as exc:
            print(f'저장 실패: {exc}')


def main(args=None):
    parser = argparse.ArgumentParser(
        description='Record /amcl_pose in unity waypoint catalog format')
    parser.add_argument('--output', required=True)
    parser.add_argument('--map-id', default='mapping_20260914')
    parser.add_argument('--map-version', default='2')
    parsed, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    recorder = WaypointRecorder(
        parsed.output, parsed.map_id, parsed.map_version)
    input_thread = threading.Thread(
        target=_input_loop, args=(recorder,), daemon=True)
    input_thread.start()
    try:
        rclpy.spin(recorder)
    except KeyboardInterrupt:
        pass
    finally:
        recorder.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
