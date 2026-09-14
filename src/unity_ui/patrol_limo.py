#!/usr/bin/env python3
"""Nav2 waypoint and repeating-trajectory controller for unity_ui."""

import argparse
import math
import threading
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Pose
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


CONFIG_DIR = Path(__file__).resolve().parent / 'config'
WAYPOINTS_FILE = CONFIG_DIR / 'waypoints.yaml'
TRAJECTORIES_FILE = CONFIG_DIR / 'trajectories.yaml'


class MissionConfigError(ValueError):
    """Raised when the dashboard mission YAML is invalid or incomplete."""


def _load_yaml(path):
    try:
        with path.open(encoding='utf-8') as stream:
            data = yaml.safe_load(stream)
    except OSError as error:
        raise MissionConfigError(f'설정 파일을 읽을 수 없습니다: {path}') from error
    except yaml.YAMLError as error:
        raise MissionConfigError(f'YAML 문법 오류: {path}: {error}') from error
    if not isinstance(data, dict):
        raise MissionConfigError(f'YAML 최상위 값은 객체여야 합니다: {path}')
    return data


def load_mission_config():
    waypoint_data = _load_yaml(WAYPOINTS_FILE)
    trajectory_data = _load_yaml(TRAJECTORIES_FILE)
    if waypoint_data.get('frame_id') != trajectory_data.get('frame_id'):
        raise MissionConfigError('두 YAML의 frame_id가 서로 다릅니다.')

    raw_waypoints = waypoint_data.get('waypoints')
    raw_trajectories = trajectory_data.get('trajectories')
    if not isinstance(raw_waypoints, dict) or not isinstance(raw_trajectories, dict):
        raise MissionConfigError('waypoints 또는 trajectories 항목이 없습니다.')

    waypoints = {}
    for raw_id, item in raw_waypoints.items():
        if not isinstance(item, dict):
            continue
        values = (item.get('x'), item.get('y'), item.get('theta'))
        # null 좌표는 아직 설정하지 않은 Waypoint이므로 실행 목록에서 제외한다.
        if any(value is None for value in values):
            continue
        if not all(isinstance(value, (int, float)) and math.isfinite(value)
                   for value in values):
            raise MissionConfigError(f'Waypoint {raw_id} 좌표는 유한한 숫자여야 합니다.')
        waypoints[int(raw_id)] = {
            'name': str(item.get('name') or f'Waypoint {int(raw_id):02d}'),
            'x': float(values[0]),
            'y': float(values[1]),
            'theta': float(values[2]),
        }

    trajectories = {}
    for raw_id, item in raw_trajectories.items():
        if not isinstance(item, dict):
            raise MissionConfigError(f'Trajectory {raw_id} 설정이 잘못되었습니다.')
        waypoint_ids = item.get('waypoints', [])
        if not isinstance(waypoint_ids, list):
            raise MissionConfigError(f'Trajectory {raw_id}의 waypoints는 배열이어야 합니다.')
        try:
            waypoint_ids = [int(value) for value in waypoint_ids]
        except (TypeError, ValueError) as error:
            raise MissionConfigError(
                f'Trajectory {raw_id}에 잘못된 Waypoint ID가 있습니다.') from error
        missing = [value for value in waypoint_ids if value not in waypoints]
        if missing:
            raise MissionConfigError(
                f'Trajectory {raw_id}가 미설정 Waypoint를 참조합니다: {missing}')
        trajectories[int(raw_id)] = {
            'name': str(item.get('name') or f'Trajectory {int(raw_id):02d}'),
            'loop': bool(item.get('loop', True)),
            'waypoints': waypoint_ids,
        }

    return waypoint_data['frame_id'], waypoints, trajectories


def waypoint_pose(waypoint):
    pose = Pose()
    pose.position.x = waypoint['x']
    pose.position.y = waypoint['y']
    pose.orientation.z = math.sin(waypoint['theta'] / 2.0)
    pose.orientation.w = math.cos(waypoint['theta'] / 2.0)
    return pose


class PatrolLimo(Node):
    """Send one waypoint or continuously follow a configured trajectory."""

    def __init__(self):
        super().__init__('dashboard_patrol_limo')
        self.action_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.lock = threading.RLock()
        self.frame_id = 'map'
        self.waypoints = {}
        self.trajectories = {}
        self.mode = 'idle'
        self.route = []
        self.route_index = 0
        self.goal_handle = None
        self.generation = 0
        self.last_error = None
        self.reload_config()

    def reload_config(self):
        frame_id, waypoints, trajectories = load_mission_config()
        with self.lock:
            self.frame_id = frame_id
            self.waypoints = waypoints
            self.trajectories = trajectories
        self.get_logger().info(
            f'설정 로드 완료: Waypoint {len(waypoints)}개, '
            f'Trajectory {len(trajectories)}개')

    def start_waypoint(self, waypoint_id):
        self.reload_config()
        waypoint_id = int(waypoint_id)
        if waypoint_id not in self.waypoints:
            raise MissionConfigError(f'Waypoint {waypoint_id} 좌표가 설정되지 않았습니다.')
        self._replace_mission('waypoint', [waypoint_id])

    def start_trajectory(self, trajectory_id):
        self.reload_config()
        trajectory_id = int(trajectory_id)
        trajectory = self.trajectories.get(trajectory_id)
        if trajectory is None:
            raise MissionConfigError(f'Trajectory {trajectory_id}가 없습니다.')
        if not trajectory['waypoints']:
            raise MissionConfigError(f'Trajectory {trajectory_id}의 경로가 비어 있습니다.')
        self._replace_mission(
            'trajectory', trajectory['waypoints'], trajectory['loop'])

    def _replace_mission(self, mode, route, loop=False):
        with self.lock:
            previous = self.goal_handle
            self.generation += 1
            generation = self.generation
            self.mode = mode
            self.route = list(route)
            self.route_index = 0
            self.loop = loop
            self.goal_handle = None
            self.last_error = None
        if previous is not None:
            previous.cancel_goal_async()
        self._send_current_goal(generation)

    def cancel(self):
        with self.lock:
            self.generation += 1
            goal_handle = self.goal_handle
            self.goal_handle = None
            self.mode = 'idle'
            self.route = []
            self.route_index = 0
        if goal_handle is not None:
            goal_handle.cancel_goal_async()
        self.get_logger().info('주행 미션을 중지했습니다.')

    def _send_current_goal(self, generation):
        with self.lock:
            if generation != self.generation or not self.route:
                return
            waypoint_id = self.route[self.route_index]
            waypoint = self.waypoints[waypoint_id]
            frame_id = self.frame_id

        if not self.action_client.wait_for_server(timeout_sec=2.0):
            self._fail(generation, 'Nav2 /navigate_to_pose 액션 서버에 연결할 수 없습니다.')
            return

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose = waypoint_pose(waypoint)
        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(
            lambda completed, token=generation, target=waypoint_id:
            self._goal_response(completed, token, target))

    def _goal_response(self, future, generation, waypoint_id):
        try:
            goal_handle = future.result()
        except Exception as error:
            self._fail(generation, f'Waypoint {waypoint_id} 전송 실패: {error}')
            return
        with self.lock:
            if generation != self.generation:
                if goal_handle.accepted:
                    goal_handle.cancel_goal_async()
                return
            if not goal_handle.accepted:
                self._fail(generation, f'Waypoint {waypoint_id} 목표가 거부됐습니다.')
                return
            self.goal_handle = goal_handle
        self.get_logger().info(f'Waypoint {waypoint_id} 이동 시작')
        result = goal_handle.get_result_async()
        result.add_done_callback(
            lambda completed, token=generation, target=waypoint_id:
            self._goal_result(completed, token, target))

    def _goal_result(self, future, generation, waypoint_id):
        try:
            wrapped_result = future.result()
            status = wrapped_result.status
        except Exception as error:
            self._fail(generation, f'Waypoint {waypoint_id} 결과 확인 실패: {error}')
            return
        with self.lock:
            if generation != self.generation:
                return
            self.goal_handle = None
            if status != 4:  # action_msgs/msg/GoalStatus.STATUS_SUCCEEDED
                self._fail(generation, f'Waypoint {waypoint_id} 이동 실패(status={status})')
                return
            self.get_logger().info(f'Waypoint {waypoint_id} 도착')
            if self.mode == 'waypoint':
                self.mode = 'idle'
                self.route = []
                return
            next_index = self.route_index + 1
            if next_index >= len(self.route):
                if not self.loop:
                    self.mode = 'idle'
                    self.route = []
                    return
                next_index = 0
            self.route_index = next_index
        self._send_current_goal(generation)

    def _fail(self, generation, message):
        with self.lock:
            if generation != self.generation:
                return
            self.last_error = message
            self.goal_handle = None
            self.mode = 'error'
        self.get_logger().error(message)

    def status(self):
        with self.lock:
            return {
                'mode': self.mode,
                'waypoint_id': (
                    self.route[self.route_index] if self.route else None),
                'route_index': self.route_index,
                'route_length': len(self.route),
                'error': self.last_error,
            }


def main(args=None):
    parser = argparse.ArgumentParser()
    target = parser.add_mutually_exclusive_group()
    target.add_argument('--waypoint', type=int)
    target.add_argument('--trajectory', type=int)
    cli_args, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)
    node = PatrolLimo()
    try:
        if cli_args.waypoint is not None:
            node.start_waypoint(cli_args.waypoint)
        elif cli_args.trajectory is not None:
            node.start_trajectory(cli_args.trajectory)
        rclpy.spin(node)
    except MissionConfigError as error:
        node.get_logger().error(str(error))
    finally:
        node.cancel()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
