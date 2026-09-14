#!/usr/bin/env python3
"""Print the LIMO pose in the unity_ui RTAB-Map coordinate frame."""

import math
import threading
from pathlib import Path

import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


MAP_YAML = Path(__file__).resolve().parent / 'web' / 'assets' / 'rtabmap.yaml'


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class CurrentPose(Node):
    def __init__(self):
        super().__init__('dashboard_current_pose')

        with MAP_YAML.open(encoding='utf-8') as stream:
            config = yaml.safe_load(stream)
        self.expected_resolution = float(config['resolution'])
        self.expected_origin = tuple(float(value) for value in config['origin'])

        map_qos = QoSProfile(depth=1)
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.map_subscription = self.create_subscription(
            OccupancyGrid, '/map', self.map_callback, map_qos)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(0.2, self.read_pose)
        self.map_verified = False
        self.current_pose = None
        self.current_frame = None
        self.pose_lock = threading.Lock()
        self.waiting_logged = False

        self.get_logger().info(f'기준 지도: {MAP_YAML}')
        self.get_logger().info('map → base_link 좌표를 기다리는 중입니다.')

    def map_callback(self, msg):
        actual = (
            float(msg.info.resolution),
            float(msg.info.origin.position.x),
            float(msg.info.origin.position.y),
        )
        expected = (
            self.expected_resolution,
            self.expected_origin[0],
            self.expected_origin[1],
        )
        if not all(math.isclose(a, b, abs_tol=1e-6)
                   for a, b in zip(actual, expected)):
            self.map_verified = False
            self.get_logger().error(
                '현재 /map이 rtabmap.yaml과 다릅니다. '
                f'현재(resolution, origin_x, origin_y)={actual}, '
                f'기대값={expected}')
            return
        if not self.map_verified:
            self.get_logger().info(
                f'지도 확인 완료: {msg.info.width}x{msg.info.height}, '
                f'{msg.info.resolution:.3f} m/cell')
        self.map_verified = True

    def read_pose(self):
        if not self.map_verified:
            return
        transform = None
        selected_frame = None
        for base_frame in ('base_link', 'base_footprint'):
            try:
                transform = self.tf_buffer.lookup_transform(
                    'map', base_frame, Time(), timeout=Duration(seconds=0.05))
                selected_frame = base_frame
                break
            except TransformException:
                continue

        if transform is None:
            if not self.waiting_logged:
                self.get_logger().warning(
                    'map → base_link/base_footprint TF가 없습니다. '
                    'Nav2와 AMCL을 먼저 실행하세요.')
                self.waiting_logged = True
            return

        self.waiting_logged = False
        translation = transform.transform.translation
        theta = yaw_from_quaternion(transform.transform.rotation)
        with self.pose_lock:
            self.current_pose = (translation.x, translation.y, theta)
            self.current_frame = selected_frame

    def print_current_pose(self):
        if not self.map_verified:
            print('현재 /map이 rtabmap.yaml과 일치하는지 아직 확인되지 않았습니다.',
                  flush=True)
            return
        with self.pose_lock:
            pose = self.current_pose
            selected_frame = self.current_frame
        if pose is None:
            print('현재 위치를 아직 수신하지 못했습니다. Nav2와 AMCL을 확인하세요.',
                  flush=True)
            return
        x, y, theta = pose
        print('\n[현재 로봇 좌표]', flush=True)
        print(
            f'[{selected_frame}] x={x:.6f}, y={y:.6f}, '
            f'theta={theta:.6f} rad', flush=True)
        print(
            f'pos_N.set_pose({x:.9f}, {y:.9f}, {theta:.9f})',
            flush=True)


def keyboard_loop(node):
    print('\nEnter: 현재 좌표 출력 | q + Enter: 종료', flush=True)
    while rclpy.ok():
        try:
            command = input().strip().lower()
        except (EOFError, KeyboardInterrupt):
            command = 'q'
        if command == 'q':
            rclpy.shutdown()
            return
        if not command:
            node.print_current_pose()
        else:
            print('Enter만 누르면 좌표를 출력하고, q 입력 후 Enter로 종료합니다.',
                  flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = CurrentPose()
    keyboard_thread = threading.Thread(
        target=keyboard_loop, args=(node,), daemon=True)
    keyboard_thread.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
