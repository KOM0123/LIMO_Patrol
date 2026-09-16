#!/usr/bin/env python3
"""Manual keepout zones via unity_navigation's real registration/release path.

This used to independently store its own zone list and publish its own
mask on /keepout_filter_mask + /costmap_filter_info, competing with
unity_navigation/keepout_filter_adapter.py's /unity/keepout/mask +
/unity/keepout/filter_info for the same Nav2 costmap filter slot with no
coordination between the two. unity_navigation owns keepout registration
and publishes nothing here - a manual "add zone" request instead goes
through the same /unity/navigation/execute_event_step service a real
detected hazard uses (REGISTER_KEEPOUT step, synthesized event_id prefixed
"manual-" so it can never be confused with - or auto-released alongside -
a real hazard event), and "remove" goes through the dedicated
/unity/navigation/release_manual_keepout service, which refuses to touch
any zone not registered through this same manual path.
"""

import math
import threading
import time
import uuid

from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from unity_interfaces.msg import EventResponseState
from unity_interfaces.srv import ExecuteEventStep, ReleaseManualKeepout

MANUAL_EVENT_PREFIX = 'manual-'
SERVICE_TIMEOUT_SEC = 5.0


def transient_qos():
    qos = QoSProfile(depth=1)
    qos.reliability = ReliabilityPolicy.RELIABLE
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    return qos


class KeepoutManager(Node):
    """Mirrors /unity/keepout/mask; requests changes via unity_navigation."""

    def __init__(self):
        super().__init__('unity_ui_keepout_manager')
        self.lock = threading.RLock()
        self.mask = None
        self.received_at = None
        self.manual_zones = {}
        self.create_subscription(
            OccupancyGrid, '/unity/keepout/mask', self._on_mask,
            transient_qos())
        self.create_subscription(
            EventResponseState, '/unity/event_response/state',
            self._on_response_state, 10)
        self.execute_client = self.create_client(
            ExecuteEventStep, '/unity/navigation/execute_event_step')
        self.release_client = self.create_client(
            ReleaseManualKeepout, '/unity/navigation/release_manual_keepout')

    def _on_mask(self, message):
        with self.lock:
            self.mask = message
            self.received_at = time.monotonic()

    def _on_response_state(self, message):
        with self.lock:
            record = self.manual_zones.get(message.event_id)
            if record is None:
                return
            record['state'] = message.state
            record['result_code'] = message.result_code
            if message.state == 'SUCCEEDED' and message.keepout_zone_id:
                record['zone_id'] = message.keepout_zone_id

    def _call(self, client, request, timeout_sec=SERVICE_TIMEOUT_SEC):
        if not client.wait_for_service(timeout_sec=2.0):
            raise RuntimeError('navigation 서비스에 연결할 수 없습니다.')
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda _future: done.set())
        if not done.wait(timeout=timeout_sec):
            raise RuntimeError('navigation 응답 시간이 초과됐습니다.')
        response = future.result()
        if response is None:
            raise RuntimeError('navigation 응답을 받지 못했습니다.')
        return response

    def add_zone(self, center_x, center_y, radius_m=None):
        x, y = float(center_x), float(center_y)
        if not all(math.isfinite(value) for value in (x, y)):
            raise ValueError('금지 구역 좌표가 올바르지 않습니다.')
        event_id = f'{MANUAL_EVENT_PREFIX}{uuid.uuid4().hex[:12]}'
        request = ExecuteEventStep.Request(
            command_id=f'dashboard-{uuid.uuid4().hex[:8]}',
            response_id=event_id, event_id=event_id, scenario_id=1,
            step='REGISTER_KEEPOUT', actor='dashboard',
            stamp=self.get_clock().now().to_msg(), location_valid=True,
            zone_radius_m=float(radius_m) if radius_m else 0.0)
        request.location.header.frame_id = 'map'
        request.location.point.x, request.location.point.y = x, y
        with self.lock:
            self.manual_zones[event_id] = {
                'zone_id': None, 'state': 'PENDING', 'result_code': '',
                'center_x': x, 'center_y': y,
                'radius_m': float(radius_m) if radius_m else None}
        try:
            response = self._call(self.execute_client, request)
            if not response.accepted:
                raise RuntimeError(f'구역 등록이 거부됐습니다: {response.message}')
        except Exception:
            with self.lock:
                self.manual_zones.pop(event_id, None)
            raise
        return {'event_id': event_id, 'center_x': x, 'center_y': y}

    def remove_zone(self, zone_id):
        if not zone_id:
            raise ValueError('zone_id가 필요합니다.')
        request = ReleaseManualKeepout.Request(zone_id=zone_id, actor='dashboard')
        response = self._call(self.release_client, request)
        if not response.released:
            raise KeyError(response.message or 'RELEASE_REJECTED')
        with self.lock:
            stale = [event_id for event_id, record in self.manual_zones.items()
                     if record.get('zone_id') == zone_id]
            for event_id in stale:
                del self.manual_zones[event_id]
        return {'zone_id': zone_id}

    def status(self):
        with self.lock:
            mask, received_at = self.mask, self.received_at
            zones = [dict(event_id=event_id, **record)
                     for event_id, record in self.manual_zones.items()]
        if mask is None:
            summary = {'available': False, 'occupied_cells': 0,
                       'age_seconds': None}
        else:
            occupied = sum(1 for value in mask.data if value >= 50)
            summary = {'available': True, 'occupied_cells': occupied,
                       'age_seconds': time.monotonic() - received_at}
        summary.update(source='unity_navigation', zones=zones)
        return summary
