#!/usr/bin/env python3
"""Thin unity_mission_manager client for unity_ui's dashboard.

Waypoint/trajectory data and NavigateToPose goal execution belong to
unity_mission_manager alone (it owns the real waypoint_file/trajectory_file
and is the only node that talks to Nav2 for patrol). This module never
loads route data and never sends a navigation goal itself - it only
requests state transitions via the /unity/mission/command service and
mirrors the resulting /unity/mission/state back for the dashboard to
display. Running a second, independent NavigateToPose client here would
let the dashboard and unity_mission_manager issue conflicting goals to
the same Nav2 action server with no arbitration between them.
"""

import threading
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from unity_interfaces.msg import MissionState
from unity_interfaces.srv import MissionCommand
from unity_mission.mission_core import load_catalog


class MissionConfigError(ValueError):
    """Raised when unity_mission_manager rejects or fails to answer a request."""


def resolve_catalog_path(value):
    """Resolve the package:// catalog paths shared with Mission Manager."""
    prefix = 'package://'
    if not value.startswith(prefix):
        return value
    package_and_path = value[len(prefix):].split('/', 1)
    if len(package_and_path) != 2 or not all(package_and_path):
        raise MissionConfigError(f'invalid package URI: {value}')
    package_name, relative_path = package_and_path
    return str(Path(get_package_share_directory(package_name), relative_path))


class PatrolLimo(Node):
    """Requests mission state transitions via unity_mission_manager's service."""

    def __init__(self):
        super().__init__('dashboard_patrol_limo')
        self.client = self.create_client(MissionCommand, '/unity/mission/command')
        self.lock = threading.Lock()
        self._sequence = 0
        self._state = {
            'state': 'UNKNOWN', 'trajectory_id': '', 'waypoint_index': -1,
            'waypoint_id': '', 'completed_loops': 0, 'error_code': '',
            'message': '',
        }
        self.create_subscription(
            MissionState, '/unity/mission/state', self._on_state, 10)
        # Read-only mirror of the SAME catalog unity_mission_manager loads -
        # only to list trajectory names for the dashboard's picker. Never
        # used to plan or send a goal; that stays behind start_trajectory()'s
        # /unity/mission/command call.
        self.declare_parameter('waypoint_file', '')
        self.declare_parameter('trajectory_file', '')
        self._catalog = None
        self._catalog_error = ''
        self._load_catalog()

    def _load_catalog(self):
        waypoint_file = self.get_parameter('waypoint_file').value
        trajectory_file = self.get_parameter('trajectory_file').value
        if not waypoint_file or not trajectory_file:
            self._catalog_error = 'waypoint_file/trajectory_file not configured'
            return
        try:
            waypoint_file = resolve_catalog_path(waypoint_file)
            trajectory_file = resolve_catalog_path(trajectory_file)
            with open(waypoint_file, encoding='utf-8') as handle:
                waypoints_doc = yaml.safe_load(handle)
            with open(trajectory_file, encoding='utf-8') as handle:
                trajectories_doc = yaml.safe_load(handle)
            self._catalog = load_catalog(waypoints_doc, trajectories_doc)
        except (OSError, ValueError, yaml.YAMLError) as error:
            self._catalog_error = str(error)

    def catalog(self):
        if self._catalog is None:
            return {
                'map_id': '', 'map_version': '', 'trajectories': [],
                'waypoints': {}, 'routes': {}, 'error': self._catalog_error,
            }
        waypoints = {
            waypoint_id: {
                'x': waypoint['pose']['x'],
                'y': waypoint['pose']['y'],
                'yaw': waypoint['pose']['yaw'],
            }
            for waypoint_id, waypoint in self._catalog.waypoints.items()
        }
        routes = {
            name: list(sequence)
            for name, sequence in self._catalog.trajectories.items()
        }
        return {
            'map_id': self._catalog.map_id,
            'map_version': self._catalog.map_version,
            'trajectories': list(self._catalog.trajectories),
            'waypoints': waypoints,
            'routes': routes,
            'error': '',
        }

    def _on_state(self, msg):
        with self.lock:
            self._state = {
                'state': msg.state, 'trajectory_id': msg.trajectory_id,
                'waypoint_index': msg.waypoint_index,
                'waypoint_id': msg.waypoint_id,
                'completed_loops': msg.completed_loops,
                'error_code': msg.error_code, 'message': msg.message,
            }

    def _call(self, command, trajectory_id=''):
        if not self.client.wait_for_service(timeout_sec=2.0):
            raise MissionConfigError('mission_manager 서비스에 연결할 수 없습니다.')
        request = MissionCommand.Request()
        with self.lock:
            self._sequence += 1
            request.command_id = f'dashboard-{self._sequence}'
        request.command = command
        request.trajectory_id = trajectory_id
        request.actor = 'dashboard'
        request.stamp = self.get_clock().now().to_msg()
        done = threading.Event()
        future = self.client.call_async(request)
        future.add_done_callback(lambda _future: done.set())
        if not done.wait(timeout=5.0):
            raise MissionConfigError('mission_manager 응답 시간이 초과됐습니다.')
        response = future.result()
        if response is None:
            raise MissionConfigError('mission_manager 응답을 받지 못했습니다.')
        if not response.accepted:
            raise MissionConfigError(response.message or response.result_code)
        return response

    def start_trajectory(self, trajectory_id):
        self._call('START', str(trajectory_id))

    def cancel(self):
        try:
            self._call('CANCEL')
        except MissionConfigError as error:
            self.get_logger().warning(f'CANCEL 요청 실패: {error}')

    def status(self):
        with self.lock:
            return dict(self._state)


def main(args=None):
    rclpy.init(args=args)
    node = PatrolLimo()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
