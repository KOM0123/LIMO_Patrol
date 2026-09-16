"""GUI/ROS-independent event processing; not a service or safety controller."""

import copy
from dataclasses import dataclass
import json
import math
from threading import RLock
from uuid import uuid4

from unity_event.file_log import (
    _require, _shape, FileLogStore, HEADER, POINT, POSE,
    read_log, REFERENCE, STATUSES, STATUS_COMMAND,
)


LOCALIZED = {
    'header': HEADER, 'detection': REFERENCE, 'class_id': str,
    'confidence': float, 'map_position': POINT, 'location_valid': bool,
    'location_quality': str, 'reason_code': str, 'extent_radius_m': float,
}
TERMINAL = {'CLEARED', 'FALSE_POSITIVE'}


def _time(ns):
    _require(type(ns) is int and 0 <= ns < 2 ** 31 * 1000000000,
             'invalid ROS time')
    return {'sec': ns // 1000000000, 'nanosec': ns % 1000000000}


def _pose(value):
    if value is not None:
        return copy.deepcopy(value)
    return {'position': dict(x=0., y=0., z=0.),
            'orientation': dict(x=0., y=0., z=0., w=0.)}


@dataclass
class EventResult:
    accepted: bool
    code: str
    event: dict = None
    message: str = ''
    storage_fault: bool = False


class EventProcessor:
    """Process explicitly confirmed candidates using caller-supplied policy.

    Dedup distances/time are not production defaults. Image encoding, candidate
    confirmation, authentication, ROS services and safety actions belong to
    future adapters. There is deliberately no automatic event clearance.
    """

    def __init__(self, root_path, *, class_scenarios, dedup_radius_m,
                 dedup_window_ns):
        _require(type(dedup_radius_m) in (int, float) and
                 math.isfinite(dedup_radius_m) and dedup_radius_m > 0,
                 'explicit positive dedup radius required')
        _require(type(dedup_window_ns) is int and dedup_window_ns > 0,
                 'explicit positive dedup window required')
        _require(isinstance(class_scenarios, dict) and class_scenarios and
                 all(isinstance(key, str) and key and type(value) is int and
                     1 <= value <= 6
                     for key, value in class_scenarios.items()),
                 'explicit visual class/scenario map required')
        self._mutex = RLock()
        self._classes = dict(class_scenarios)
        self._radius = dedup_radius_m
        self._window = dedup_window_ns
        self._events, self._seen, self._commands = {}, {}, {}
        self._clock_latest = {}
        self._failed = False
        self.store = FileLogStore(root_path)
        try:
            replay = read_log(root_path)
            _require(replay.complete or (not replay.loaded and
                     replay.issues == ['NOT_LOADED: log file missing']),
                     'event history requires recovery')
            for record in replay.records:
                self._remember(record['payload'])
        except Exception:
            self.store.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def close(self):
        with self._mutex:
            self.store.close()

    @property
    def events(self):
        with self._mutex:
            return copy.deepcopy(self._events)

    def _remember(self, payload):
        payload = copy.deepcopy(payload)
        eid = payload['event']['event_id']
        self._events[eid] = payload
        for item in payload['source_sessions']:
            if payload['evidence_state'] != 'COMMITTED':
                continue
            if item.get('kind') != 'event_core_observation_v1':
                continue  # Legacy snapshots can lack dedup metadata.
            key = item['observation_key']
            _require(isinstance(key, str) and
                     isinstance(item['signature'], str),
                     'invalid persisted observation identity')
            value = (eid, item['signature'])
            _require(key not in self._seen or self._seen[key] == value,
                     'conflicting persisted observation')
            self._seen[key] = value
            epoch, arrival = item['clock_epoch'], item['received_at_ns']
            _require(isinstance(epoch, str) and type(arrival) is int and
                     arrival >= 0, 'invalid persisted clock metadata')
            self._clock_latest[epoch] = max(
                arrival, self._clock_latest.get(epoch, 0))
        command = payload.get('status_command')
        if command is not None:
            cid = command['command_id']
            previous = self._commands.get(cid)
            _require(previous is None or previous[0] == command,
                     'conflicting persisted command')
            self._commands[cid] = (command, copy.deepcopy(payload['event']))

    def _failure(self, exc, ros_time_ns):
        self._failed = True
        message = f'{type(exc).__name__}: {exc}'
        try:
            self.store.append('system_message', {
                'component': 'event_manager', 'severity': 'ERROR',
                'code': 'EVENT_STORAGE_FAILED', 'message': message,
            }, ros_time_ns=ros_time_ns)
        except (OSError, ValueError):
            message += '; diagnostic file unavailable'
        return EventResult(False, 'STORAGE_FAILED', message=message,
                           storage_fault=True)

    def _matches(self, detection, map_id, map_version, epoch, arrival):
        if not detection['location_valid'] or not map_id or not map_version:
            return []
        matches = []
        for eid, payload in self._events.items():
            if payload['evidence_state'] != 'COMMITTED':
                continue
            event = payload['event']
            if (event['event_type'] != detection['class_id'] or
                    not event['location_valid'] or
                    payload['map_id'] != map_id or
                    payload['map_version'] != map_version):
                continue
            observations = [item for item in payload['source_sessions']
                            if item.get('kind') == 'event_core_observation_v1']
            if event['status'] not in TERMINAL:
                if not observations:
                    continue
                latest = observations[-1]
                age = arrival - latest['received_at_ns']
                if (latest['clock_epoch'] != epoch or
                        not 0 <= age <= self._window):
                    continue
            position = event['map_position']
            distance = math.hypot(
                position['x'] - detection['map_position']['x'],
                position['y'] - detection['map_position']['y'])
            if distance <= self._radius:
                matches.append((distance, eid))
        return sorted(matches)

    def reserve_event_id(self, detection, *, map_id, map_version,
                         clock_epoch, received_at_ns):
        """Resolve identity before STOP without storing photos or publishing an event.

        The caller must serialize reservation/commit. register rechecks the
        identity so a concurrent change cannot silently switch event IDs.
        """
        with self._mutex:
            _shape(detection, LOCALIZED)
            _require(detection['class_id'] in self._classes, 'unknown class')
            matches = self._matches(detection, map_id, map_version,
                                    clock_epoch, received_at_ns)
            active = [m for m in matches
                      if self._events[m[1]]['event']['status'] not in TERMINAL]
            eligible = active if active else matches
            _require(len(eligible) <= 1, 'ambiguous event identity')
            return eligible[0][1] if eligible else str(uuid4())

    def register(self, detection, *, confirmed, source_stream,
                 source_session_id, image_header, original_jpeg,
                 annotated_jpeg, clock_epoch, received_at_ns, ros_time_ns,
                 map_id=None, map_version=None, robot_pose=None,
                 trajectory_id='', waypoint_id='', reserved_event_id=None):
        """Register one confirmed LocalizedDetection represented as a dict."""
        with self._mutex:
            if self._failed or self.store.closed:
                return EventResult(False, 'UNAVAILABLE',
                                   storage_fault=self._failed)
            try:
                _require(type(confirmed) is bool, 'confirmation required')
                if not confirmed:
                    return EventResult(False, 'AWAITING_CONFIRMATION')
                detection = copy.deepcopy(detection)
                _shape(detection, LOCALIZED)
                _shape(image_header, HEADER)
                _require(detection['class_id'] in self._classes,
                         'class has no approved scenario mapping')
                sources = (source_stream, source_session_id, clock_epoch)
                _require(all(isinstance(value, str) and value.strip()
                             for value in sources),
                         'stream, sensor session and clock epoch required')
                _require(type(received_at_ns) is int and received_at_ns >= 0,
                         'invalid monotonic receipt time')
                stamp = _time(ros_time_ns)
                reference = detection['detection']
                _require(detection['header']['frame_id'] == 'map' and
                         reference['source_header'] == image_header and
                         detection['header']['stamp'] == image_header['stamp']
                         and image_header['frame_id'],
                         'image/observation mismatch')
                _require(all(isinstance(value, bytes) and value for value in
                             (original_jpeg, annotated_jpeg)),
                         'both encoded images required')
                _require(0 <= detection['confidence'] <= 1 and
                         0 <= reference['detection_index'] < 2 ** 32,
                         'invalid detection values')
                _require(all(value is None or isinstance(value, str)
                             for value in (map_id, map_version)),
                         'invalid map metadata')
                _require(isinstance(trajectory_id, str) and
                         isinstance(waypoint_id, str),
                         'invalid mission metadata')
                if robot_pose is not None:
                    _shape(robot_pose, POSE)
                key = json.dumps([source_stream, source_session_id, reference],
                                 sort_keys=True, allow_nan=False)
                signature = json.dumps([detection, map_id, map_version],
                                       sort_keys=True, allow_nan=False)
                if key in self._seen:
                    eid, previous = self._seen[key]
                    _require(signature == previous, 'observation ID conflict')
                    return EventResult(
                        True, 'ALREADY_RECORDED',
                        copy.deepcopy(self._events[eid]['event']))
                _require(received_at_ns >=
                         self._clock_latest.get(clock_epoch, 0),
                         'monotonic clock moved backwards')
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                return EventResult(False, 'INVALID_INPUT', message=str(exc))

            matches = self._matches(detection, map_id, map_version,
                                    clock_epoch, received_at_ns)
            active = [
                match for match in matches
                if self._events[match[1]]['event']['status'] not in TERMINAL]
            # Multiple nearby same-class events are not silently coalesced.
            eligible = active if active else matches
            if len(eligible) > 1:
                return EventResult(False, 'AMBIGUOUS_MATCH')
            existing = eligible[0][1] if eligible else None
            if reserved_event_id is not None and (
                    not isinstance(reserved_event_id, str)
                    or not reserved_event_id.strip()
                    or (existing is not None and existing != reserved_event_id)
                    or (existing is None and reserved_event_id in self._events)):
                return EventResult(False, 'RESERVATION_CONFLICT')
            metadata = dict(kind='event_core_observation_v1',
                            observation_key=key, signature=signature,
                            source_stream=source_stream,
                            source_session_id=source_session_id,
                            clock_epoch=clock_epoch,
                            received_at_ns=received_at_ns)
            if existing:
                payload = copy.deepcopy(self._events[existing])
                payload.pop('status_command', None)
                payload.update(actor='', note='')
                event = payload['event']
                event['header']['stamp'] = stamp
                event['last_seen'] = detection['header']['stamp']
                event['observations'].append(reference)
                payload['source_sessions'].append(metadata)
                code = 'MERGED'
                if event['status'] in TERMINAL:
                    event['status'] = 'ACTIVE'
                    event['cleared_at'] = _time(0)
                    event.update(
                        confidence=detection['confidence'],
                        map_position=detection['map_position'],
                        location_quality=detection['location_quality'],
                        trajectory_id=trajectory_id, waypoint_id=waypoint_id,
                        robot_pose_valid=robot_pose is not None,
                        robot_pose=_pose(robot_pose))
                    code = 'REACTIVATED'
            else:
                event = dict(
                    header={'stamp': stamp, 'frame_id': 'map'},
                    event_id=reserved_event_id or str(uuid4()),
                    event_type=detection['class_id'],
                    confidence=detection['confidence'], status='ACTIVE',
                    first_seen=detection['header']['stamp'],
                    last_seen=detection['header']['stamp'],
                    cleared_at=_time(0),
                    map_position=detection['map_position'],
                    location_valid=detection['location_valid'],
                    location_quality=detection['location_quality'],
                    robot_pose=_pose(robot_pose),
                    robot_pose_valid=robot_pose is not None,
                    original_image_path='', annotated_image_path='',
                    observations=[reference],
                    scenario_id=self._classes[detection['class_id']],
                    trajectory_id=trajectory_id, waypoint_id=waypoint_id)
                code = 'CREATED'
            try:
                if existing and code != 'REACTIVATED':
                    record = self.store.append('event_snapshot', payload,
                                               ros_time_ns=ros_time_ns)
                else:
                    record = self.store.save_event(
                        event, original_jpeg, annotated_jpeg,
                        ros_time_ns=ros_time_ns, map_id=map_id,
                        map_version=map_version,
                        source_sessions=(payload['source_sessions']
                                         if existing else [metadata]))
                self._remember(record['payload'])
            except (OSError, ValueError) as exc:
                return self._failure(exc, ros_time_ns)
            return EventResult(True, code,
                               copy.deepcopy(record['payload']['event']))

    def set_status(self, command, *, authorized, ros_time_ns):
        """Apply a service-shaped request after caller authorization."""
        with self._mutex:
            if self._failed or self.store.closed:
                return EventResult(False, 'UNAVAILABLE',
                                   storage_fault=self._failed)
            if authorized is not True:
                return EventResult(False, 'NOT_AUTHORIZED')
            try:
                command = copy.deepcopy(command)
                _shape(command, STATUS_COMMAND)
                stamp = _time(ros_time_ns)
                _require(command['command_id'].strip() and
                         command['actor'].strip(),
                         'command ID and verified actor required')
                _require(command['target_status'] in STATUSES,
                         'unknown status')
                cid, eid = command['command_id'], command['event_id']
                if cid in self._commands:
                    previous, event = self._commands[cid]
                    _require(command == previous, 'command ID conflict')
                    return EventResult(
                        True, 'ALREADY_APPLIED',
                        copy.deepcopy(self._events[eid]['event']))
                if eid not in self._events:
                    return EventResult(False, 'EVENT_NOT_FOUND')
            except (ValueError, TypeError, KeyError) as exc:
                return EventResult(False, 'INVALID_COMMAND', message=str(exc))
            payload = copy.deepcopy(self._events[eid])
            event = payload['event']
            changed = event['status'] != command['target_status']
            event['status'] = command['target_status']
            event['header']['stamp'] = stamp
            if changed:
                event['cleared_at'] = (stamp if event['status'] == 'CLEARED'
                                       else _time(0))
            payload.update(status_command=command, actor=command['actor'],
                           note=command['note'])
            try:
                record = self.store.append('event_snapshot', payload,
                                           record_id='status:' + cid,
                                           ros_time_ns=ros_time_ns)
                self._remember(record['payload'])
            except (OSError, ValueError) as exc:
                return self._failure(exc, ros_time_ns)
            return EventResult(True, 'STATUS_UPDATED', copy.deepcopy(event))
