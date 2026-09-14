#!/usr/bin/env python3
"""Publish multiple map-selected Nav2 keepout zones without modifying the map."""

import json
import math
import threading
import uuid
from datetime import datetime
from pathlib import Path

from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


ROOT = Path(__file__).resolve().parent
STATE_FILE = ROOT / 'data' / 'keepout_zones.json'
LEGACY_STATE_FILE = ROOT / 'data' / 'keepout_zone.json'
DEFAULT_SIZE_M = 0.40
MIN_SIZE_M = 0.10
MAX_SIZE_M = 2.00


def transient_qos():
    qos = QoSProfile(depth=1)
    qos.reliability = ReliabilityPolicy.RELIABLE
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    return qos


class KeepoutManager(Node):
    """Maintain independently addable and removable square keepout zones."""

    def __init__(self):
        super().__init__('unity_ui_keepout_manager')
        self.lock = threading.RLock()
        self.map_message = None
        self.zones = self._load_state()
        qos = transient_qos()
        self.mask_publisher = self.create_publisher(
            OccupancyGrid, '/keepout_filter_mask', qos)
        self.info_publisher = self.create_publisher(
            CostmapFilterInfo, '/costmap_filter_info', qos)
        self.map_subscription = self.create_subscription(
            OccupancyGrid, '/map', self.receive_map, qos)
        self.publish_filter_info()

    @staticmethod
    def _valid_zone(value):
        try:
            size = float(value.get('size_m', DEFAULT_SIZE_M))
            return (isinstance(value, dict)
                    and isinstance(value.get('id'), str)
                    and bool(value['id'])
                    and math.isfinite(float(value['center_x']))
                    and math.isfinite(float(value['center_y']))
                    and MIN_SIZE_M <= size <= MAX_SIZE_M)
        except (AttributeError, KeyError, TypeError, ValueError):
            return False

    def _load_state(self):
        for path in (STATE_FILE, LEGACY_STATE_FILE):
            try:
                data = json.loads(path.read_text(encoding='utf-8'))
                if isinstance(data, dict) and isinstance(data.get('zones'), list):
                    return [zone for zone in data['zones'] if self._valid_zone(zone)]
                # Migrate the original single-zone state on first launch.
                if isinstance(data, dict) and all(
                        math.isfinite(float(data[key]))
                        for key in ('center_x', 'center_y')):
                    data = dict(data)
                    data.setdefault('id', f"zone-{uuid.uuid4().hex[:10]}")
                    data.setdefault('size_m', DEFAULT_SIZE_M)
                    return [data] if self._valid_zone(data) else []
            except (OSError, ValueError, KeyError, TypeError, json.JSONDecodeError):
                continue
        return []

    def _save_state(self):
        STATE_FILE.parent.mkdir(parents=True, exist_ok=True)
        if not self.zones:
            STATE_FILE.unlink(missing_ok=True)
            LEGACY_STATE_FILE.unlink(missing_ok=True)
            return
        temporary = STATE_FILE.with_suffix('.json.tmp')
        temporary.write_text(
            json.dumps({'zones': self.zones}, ensure_ascii=False, indent=2) + '\n',
            encoding='utf-8')
        temporary.replace(STATE_FILE)
        LEGACY_STATE_FILE.unlink(missing_ok=True)

    def receive_map(self, message):
        if not message.info.width or not message.info.height:
            return
        with self.lock:
            self.map_message = message
            self._publish_mask_locked()
        self.publish_filter_info()

    def publish_filter_info(self):
        message = CostmapFilterInfo()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'map'
        message.type = 0
        message.filter_mask_topic = '/keepout_filter_mask'
        message.base = 0.0
        message.multiplier = 1.0
        self.info_publisher.publish(message)

    def _publish_mask_locked(self):
        source = self.map_message
        if source is None:
            return
        mask = OccupancyGrid()
        mask.header.stamp = self.get_clock().now().to_msg()
        mask.header.frame_id = source.header.frame_id or 'map'
        mask.info = source.info
        values = [0] * (source.info.width * source.info.height)
        for zone in self.zones:
            self._mark_zone(values, source.info, zone)
        mask.data = values
        self.mask_publisher.publish(mask)

    @staticmethod
    def _mark_zone(values, info, zone):
        resolution = info.resolution
        origin = info.origin
        q = origin.orientation
        origin_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cosine, sine = math.cos(origin_yaw), math.sin(origin_yaw)
        dx = float(zone['center_x']) - origin.position.x
        dy = float(zone['center_y']) - origin.position.y
        center_x = (cosine * dx + sine * dy) / resolution
        center_y = (-sine * dx + cosine * dy) / resolution
        half_size = float(zone.get('size_m', DEFAULT_SIZE_M)) / 2.0
        radius = math.ceil(half_size / resolution)
        min_x = max(0, math.floor(center_x - radius))
        max_x = min(info.width - 1, math.ceil(center_x + radius))
        min_y = max(0, math.floor(center_y - radius))
        max_y = min(info.height - 1, math.ceil(center_y + radius))
        for row in range(min_y, max_y + 1):
            for column in range(min_x, max_x + 1):
                cell_x = (column + 0.5) * resolution
                cell_y = (row + 0.5) * resolution
                world_x = origin.position.x + cosine * cell_x - sine * cell_y
                world_y = origin.position.y + sine * cell_x + cosine * cell_y
                if (abs(world_x - float(zone['center_x'])) <= half_size
                        and abs(world_y - float(zone['center_y'])) <= half_size):
                    values[row * info.width + column] = 100

    def _inside_map(self, x, y):
        source = self.map_message
        if source is None:
            raise RuntimeError('/map을 아직 수신하지 못했습니다.')
        info = source.info
        q = info.origin.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cosine, sine = math.cos(yaw), math.sin(yaw)
        dx, dy = x - info.origin.position.x, y - info.origin.position.y
        cell_x = (cosine * dx + sine * dy) / info.resolution
        cell_y = (-sine * dx + cosine * dy) / info.resolution
        return 0 <= cell_x < info.width and 0 <= cell_y < info.height

    def add_zone(self, center_x, center_y, size_m=DEFAULT_SIZE_M):
        x, y, size = float(center_x), float(center_y), float(size_m)
        if not all(math.isfinite(value) for value in (x, y, size)):
            raise ValueError('금지 구역 좌표가 올바르지 않습니다.')
        if not MIN_SIZE_M <= size <= MAX_SIZE_M:
            raise ValueError('금지 구역 크기는 0.1~2.0m여야 합니다.')
        with self.lock:
            if not self._inside_map(x, y):
                raise ValueError('선택한 위치가 지도 범위를 벗어났습니다.')
            zone = {
                'id': f"zone-{uuid.uuid4().hex[:10]}",
                'center_x': round(x, 4),
                'center_y': round(y, 4),
                'size_m': round(size, 3),
                'created_at': datetime.now().isoformat(timespec='seconds'),
            }
            self.zones.append(zone)
            self._save_state()
            self._publish_mask_locked()
            return dict(zone)

    def remove_zone(self, zone_id):
        with self.lock:
            index = next((i for i, zone in enumerate(self.zones)
                          if zone['id'] == zone_id), None)
            if index is None:
                raise KeyError('선택한 이동 금지 구역을 찾을 수 없습니다.')
            removed = self.zones.pop(index)
            self._save_state()
            self._publish_mask_locked()
            return dict(removed)

    def status(self):
        with self.lock:
            zones = [dict(zone) for zone in self.zones]
            return {
                'active': bool(zones),
                'zones': zones,
                'count': len(zones),
                'size_m': DEFAULT_SIZE_M,
                'map_available': self.map_message is not None,
                'filter_subscribers': self.info_publisher.get_subscription_count(),
                'mask_subscribers': self.mask_publisher.get_subscription_count(),
            }
