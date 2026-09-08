"""Local JSONL primitives, without ROS nodes, GUI, or an implicit root."""

from contextlib import contextmanager
from dataclasses import dataclass, field
from datetime import datetime, timezone
import fcntl
from functools import wraps
import json
import math
import os
from pathlib import Path, PurePosixPath
import re
import stat
from threading import RLock
from uuid import uuid4


FILES = {'event_snapshot': 'events', 'response_snapshot': 'responses',
         'sync_update': 'sync', 'system_message': 'system'}
STATUSES = {'ACTIVE', 'ACKNOWLEDGED', 'IN_PROGRESS', 'CLEARED',
            'FALSE_POSITIVE'}
TIME = {'sec': int, 'nanosec': int}
HEADER = {'stamp': TIME, 'frame_id': str}
POINT = {'x': float, 'y': float, 'z': float}
POSE = {'position': POINT, 'orientation': dict(POINT, w=float)}
REFERENCE = {'source_header': HEADER, 'detection_index': int}
EVENT = {
    'header': HEADER, 'event_id': str, 'event_type': str, 'confidence': float,
    'status': str, 'first_seen': TIME, 'last_seen': TIME, 'cleared_at': TIME,
    'map_position': POINT, 'location_valid': bool, 'location_quality': str,
    'robot_pose': POSE, 'robot_pose_valid': bool,
    'original_image_path': str, 'annotated_image_path': str,
    'observations': [REFERENCE], 'scenario_id': int, 'trajectory_id': str,
    'waypoint_id': str,
}
RESPONSE = {
    'stamp': TIME, 'response_id': str, 'event_id': str, 'command_id': str,
    'scenario_id': int, 'step': str, 'state': str, 'component': str,
    'result_code': str, 'message': str, 'evidence_committed': bool,
    'original_image_path': str, 'annotated_image_path': str,
    'keepout_zone_id': str,
}
STATUS_COMMAND = {
    'command_id': str, 'event_id': str, 'target_status': str,
    'actor': str, 'note': str, 'stamp': TIME,
}
ENVELOPE = {'schema_version', 'log_id', 'sequence', 'record_id',
            'record_type', 'recorded_at_utc', 'ros_time_ns', 'payload'}


class LogError(ValueError):
    """Invalid, incomplete or conflicting stored data."""


def _require(condition, message):
    if not condition:
        raise LogError(message)


def _serialized(method):
    @wraps(method)
    def call(self, *args, **kwargs):
        with self._mutex:
            return method(self, *args, **kwargs)
    return call


def _shape(value, schema):
    if isinstance(schema, dict):
        _require(isinstance(value, dict) and set(value) == set(schema),
                 'message fields do not match schema')
        for key, child in schema.items():
            _shape(value[key], child)
        if schema == TIME:
            _require(-(2 ** 31) <= value['sec'] < 2 ** 31, 'invalid seconds')
            _require(0 <= value['nanosec'] < 1000000000, 'invalid nanosec')
    elif isinstance(schema, list):
        _require(isinstance(value, list), 'expected array')
        for item in value:
            _shape(item, schema[0])
    elif schema is float:
        try:
            finite = type(value) in (int, float) and math.isfinite(value)
        except OverflowError:
            finite = False
        _require(finite, 'expected finite number')
    else:
        _require(type(value) is schema, 'invalid field type')


def _positive(value):
    return type(value) is int and value > 0


def _nonempty(value):
    return isinstance(value, str) and bool(value.strip())


def relative_parts(value):
    """Reject escapes and ambiguous paths; never normalize untrusted input."""
    _require(isinstance(value, str) and value and '\x00' not in value,
             'invalid relative path')
    path = PurePosixPath(value)
    _require(not path.is_absolute() and '\\' not in value,
             'absolute or platform-dependent path')
    parts = value.split('/')
    _require(all(part not in ('', '.', '..') for part in parts), 'path escape')
    return parts


def _image_refs(event, committed=False):
    for key in ('original_image_path', 'annotated_image_path'):
        if committed:
            _require(_nonempty(event[key]), 'image reference missing')
        if event[key]:
            relative_parts(event[key])


def validate_record(record):
    """Validate the envelope and payload, independently of filesystem state."""
    _require(isinstance(record, dict) and set(record) == ENVELOPE,
             'invalid record envelope')
    _require(type(record['schema_version']) is int and
             record['schema_version'] in (1, 2), 'unsupported schema version')
    _require(all(_nonempty(record[key]) for key in ('log_id', 'record_id')),
             'empty record identity')
    _require(_positive(record['sequence']), 'invalid sequence')
    _require(type(record['ros_time_ns']) is int and record['ros_time_ns'] >= 0,
             'invalid ROS time')
    try:
        when = datetime.fromisoformat(
            record['recorded_at_utc'].replace('Z', '+00:00'))
        _require(when.utcoffset() == timezone.utc.utcoffset(when),
                 'record time must be UTC')
    except (TypeError, AttributeError, ValueError) as exc:
        raise LogError('invalid UTC time') from exc
    kind, payload = record['record_type'], record['payload']
    _require(isinstance(kind, str) and kind in FILES, 'unknown record type')
    _require(isinstance(payload, dict), 'invalid payload')
    if kind == 'event_snapshot':
        expected = {'event', 'evidence_state', 'map_id', 'map_version',
                    'source_sessions', 'actor', 'note'}
        if record['schema_version'] == 2:
            expected.add('status_command')
        _require(set(payload) == expected, 'invalid event payload')
        event = payload['event']
        _shape(event, EVENT)
        _require(_nonempty(event['event_id']), 'missing event ID')
        _require(event['status'] in STATUSES, 'unknown event status')
        _require(0 <= event['confidence'] <= 1, 'invalid confidence')
        _require(0 <= event['scenario_id'] <= 6, 'invalid scenario')
        _require(not event['location_valid'] or
                 event['header']['frame_id'] == 'map', 'invalid map frame')
        _require(all(0 <= ref['detection_index'] < 2 ** 32
                     for ref in event['observations']), 'invalid observation')
        _require(payload['evidence_state'] in
                 ('PENDING', 'COMMITTED', 'FAILED'),
                 'invalid evidence state')
        _image_refs(event, payload['evidence_state'] == 'COMMITTED')
        _require(all(payload[key] is None or isinstance(payload[key], str)
                     for key in ('map_id', 'map_version')),
                 'invalid map metadata')
        _require(isinstance(payload['source_sessions'], list) and
                 all(isinstance(item, dict)
                     for item in payload['source_sessions']),
                 'invalid source sessions')
        _require(all(isinstance(payload[key], str)
                     for key in ('actor', 'note')),
                 'invalid history metadata')
        if record['schema_version'] == 2:
            command = payload['status_command']
            _shape(command, STATUS_COMMAND)
            _require(_nonempty(command['command_id']) and
                     command['event_id'] == event['event_id'] and
                     command['target_status'] == event['status'] and
                     command['actor'] == payload['actor'] and
                     command['note'] == payload['note'],
                     'status command/snapshot mismatch')
    elif kind == 'response_snapshot':
        _require(record['schema_version'] == 1, 'unsupported record version')
        _require(set(payload) == {'request', 'state'}, 'invalid response')
        _shape(payload['state'], RESPONSE)
        state = payload['state']
        _require(isinstance(payload['request'], dict), 'invalid request')
        _require(_nonempty(state['command_id']) and
                 state['command_id'] == payload['request'].get('command_id'),
                 'request/response ID mismatch')
        _require(state['state'] in
                 ('UNKNOWN', 'PENDING', 'RUNNING', 'SUCCEEDED',
                  'FAILED', 'BLOCKED'), 'invalid step state')
        _require(1 <= state['scenario_id'] <= 6, 'invalid scenario')
        _image_refs(state, state['evidence_committed'])
    elif kind == 'sync_update':
        _require(record['schema_version'] == 1, 'unsupported record version')
        _shape(payload, {'message_id': str, 'source_log_id': str,
                         'source_sequence': int, 'sync_state': str})
        _require(_nonempty(payload['message_id']) and
                 _nonempty(payload['source_log_id']) and
                 _positive(payload['source_sequence']), 'invalid sync ref')
        _require(payload['sync_state'] in ('PENDING', 'ACKNOWLEDGED'),
                 'invalid sync state')
    else:
        _require(record['schema_version'] == 1, 'unsupported record version')
        _shape(payload, {key: str for key in (
            'component', 'severity', 'code', 'message')})
    # Reject NaN/Infinity anywhere, including extension metadata.
    try:
        json.dumps(record, allow_nan=False)
    except (TypeError, ValueError, RecursionError) as exc:
        raise LogError('payload is not finite JSON') from exc


class _Root:
    """Linux dir-fd traversal rejecting symlinks beneath an explicit root."""

    def __init__(self, root):
        _require(isinstance(root, (str, os.PathLike)), 'root not configured')
        path = Path(root)
        _require(path.is_absolute(), 'an explicit absolute root is required')
        self.fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)

    def close(self):
        os.close(self.fd)

    @contextmanager
    def parent(self, relative, create=False):
        parts = relative_parts(relative)
        fd = os.dup(self.fd)
        try:
            for part in parts[:-1]:
                if create:
                    try:
                        os.mkdir(part, mode=0o700, dir_fd=fd)
                        os.fsync(fd)
                    except FileExistsError:
                        pass
                child = os.open(part, os.O_RDONLY | os.O_DIRECTORY |
                                os.O_NOFOLLOW, dir_fd=fd)
                os.close(fd)
                fd = child
            yield fd, parts[-1]
        finally:
            os.close(fd)

    def open(self, relative, flags=os.O_RDONLY, create_parents=False):
        with self.parent(relative, create_parents) as (parent, name):
            fd = os.open(name, flags | os.O_NOFOLLOW | os.O_NONBLOCK,
                         0o600, dir_fd=parent)
            info = os.fstat(fd)
            if not stat.S_ISREG(info.st_mode) or info.st_nlink != 1:
                os.close(fd)
                raise LogError('not a private regular file')
            if flags & os.O_CREAT:
                try:
                    os.fsync(parent)
                except OSError:
                    os.close(fd)
                    raise
            return fd

    def write_new(self, relative, data):
        _require(isinstance(data, bytes) and data, 'empty file contents')
        with self.parent(relative, create=True) as (parent, name):
            temporary = '.pending-' + str(uuid4())
            fd = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL |
                         os.O_NOFOLLOW, 0o600, dir_fd=parent)
            try:
                with os.fdopen(fd, 'wb') as stream:
                    stream.write(data)
                    stream.flush()
                    os.fsync(stream.fileno())
                # link is atomic and refuses to replace an existing name.
                os.link(temporary, name, src_dir_fd=parent, dst_dir_fd=parent,
                        follow_symlinks=False)
            finally:
                os.unlink(temporary, dir_fd=parent)
                os.fsync(parent)


@dataclass
class Replay:
    records: list = field(default_factory=list)
    issues: list = field(default_factory=list)
    loaded: bool = False

    @property
    def complete(self):
        return self.loaded and not self.issues


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        _require(key not in result, 'duplicate JSON key')
        result[key] = value
    return result


def _replay(root, kind, max_line_bytes):
    result = Replay()
    try:
        fd = root.open('logs/' + FILES[kind] + '.jsonl')
    except FileNotFoundError:
        result.issues.append('NOT_LOADED: log file missing')
        return result
    except (OSError, LogError) as exc:
        result.issues.append('READ_ERROR: ' + str(exc))
        return result
    result.loaded = True
    known, positions = {}, {}
    with os.fdopen(fd, 'rb') as stream:
        number = 0
        while True:
            line = stream.readline(max_line_bytes + 1)
            if not line:
                break
            number += 1
            try:
                _require(len(line) <= max_line_bytes, 'record size limit')
                _require(line.endswith(b'\n'), 'incomplete last line')
                record = json.loads(line.decode('utf-8'),
                                    object_pairs_hook=_unique_object)
                validate_record(record)
                _require(record['record_type'] == kind, 'wrong log file')
                rid = record['record_id']
                position = (record['log_id'], record['sequence'])
                if rid in known or position in positions:
                    _require(known.get(rid) == record and
                             positions.get(position) == record,
                             'conflicting duplicate')
                    continue
                if result.records:
                    previous = result.records[-1]
                    _require(record['log_id'] == previous['log_id'] and
                             record['sequence'] == previous['sequence'] + 1,
                             'log identity changed or sequence gap')
                else:
                    _require(record['sequence'] == 1, 'history prefix missing')
                known[rid] = positions[position] = record
                result.records.append(record)
            except (ValueError, TypeError, KeyError, UnicodeError,
                    RecursionError) as exc:
                result.issues.append(f'INVALID_RECORD line {number}: {exc}')
                break  # Retain the valid prefix, not untrusted later state.
    return result


def read_log(root_path, kind='event_snapshot', max_line_bytes=1048576):
    """Read the valid prefix without creating or repairing files."""
    _require(kind in FILES and _positive(max_line_bytes), 'invalid options')
    try:
        root = _Root(root_path)
    except (OSError, LogError) as exc:
        return Replay(issues=['NOT_LOADED: ' + str(exc)])
    try:
        return _replay(root, kind, max_line_bytes)
    except OSError as exc:
        return Replay(issues=['READ_ERROR: ' + str(exc)])
    finally:
        root.close()


def check_image(root_path, relative):
    """Check a private nonempty regular image file without decoding it."""
    root = _Root(root_path)
    try:
        fd = root.open(relative)
        try:
            _require(os.fstat(fd).st_size > 0, 'empty image')
        finally:
            os.close(fd)
    finally:
        root.close()


def read_image(root_path, relative, max_bytes=67108864):
    """Read image bytes securely; decoding belongs to the GUI."""
    _require(_positive(max_bytes), 'invalid image size limit')
    root = _Root(root_path)
    try:
        with os.fdopen(root.open(relative), 'rb') as stream:
            data = stream.read(max_bytes + 1)
        _require(data and len(data) <= max_bytes, 'empty or oversized image')
        return data
    finally:
        root.close()


class FileLogStore:
    """Explicit, single-writer store; use as a context manager and close it."""

    def __init__(self, root_path, max_line_bytes=1048576):
        self._mutex = RLock()
        _require(_positive(max_line_bytes), 'invalid record size limit')
        self.root = _Root(root_path)
        self.max_line_bytes = max_line_bytes
        self.closed = False
        self.failed = False
        self.lock = None
        try:
            self.lock = self.root.open('.writer.lock', os.O_RDWR | os.O_CREAT)
            fcntl.flock(self.lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except Exception:
            self.close()
            raise

    @_serialized
    def close(self):
        if not self.closed:
            if self.lock is not None:
                os.close(self.lock)
            self.root.close()
            self.closed = True

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    @_serialized
    def append(self, kind, payload, *, ros_time_ns=0, record_id=None):
        """Return after fsync; uncertain I/O failure latches this writer."""
        _require(not self.closed and not self.failed, 'writer unavailable')
        _require(kind in FILES, 'unknown record type')
        replay = _replay(self.root, kind, self.max_line_bytes)
        _require(replay.complete or (not replay.loaded and
                 replay.issues == ['NOT_LOADED: log file missing']),
                 'damaged log: explicit recovery required')
        rid = record_id if record_id is not None else str(uuid4())
        version = (2 if kind == 'event_snapshot' and
                   isinstance(payload, dict) and 'status_command' in payload
                   else 1)
        record = dict(schema_version=version, record_id=rid, record_type=kind,
                      log_id=(replay.records[0]['log_id'] if replay.records
                              else str(uuid4())),
                      sequence=(replay.records[-1]['sequence'] + 1
                                if replay.records else 1),
                      recorded_at_utc=datetime.now(timezone.utc).isoformat(),
                      ros_time_ns=ros_time_ns, payload=payload)
        validate_record(record)
        for previous in replay.records:
            if previous['record_id'] == rid:
                _require(previous['payload'] == payload and
                         previous['ros_time_ns'] == ros_time_ns,
                         'record ID reused with different contents')
                return previous
        if (kind == 'event_snapshot' and
                payload['evidence_state'] == 'COMMITTED'):
            self._check_images(payload['event'])
        if (kind == 'response_snapshot' and
                payload['state']['evidence_committed']):
            self._check_images(payload['state'])
        encoded = (json.dumps(record, ensure_ascii=False, allow_nan=False) +
                   '\n').encode('utf-8')
        _require(len(encoded) <= self.max_line_bytes, 'record size limit')
        try:
            fd = self.root.open('logs/' + FILES[kind] + '.jsonl',
                                os.O_WRONLY | os.O_APPEND | os.O_CREAT, True)
            with os.fdopen(fd, 'ab') as stream:
                stream.write(encoded)
                stream.flush()
                os.fsync(stream.fileno())
        except OSError:
            self.failed = True
            raise
        return json.loads(encoded)

    def _check_images(self, event):
        for key in ('original_image_path', 'annotated_image_path'):
            fd = self.root.open(event[key])
            try:
                _require(os.fstat(fd).st_size > 0, 'empty evidence image')
            finally:
                os.close(fd)

    @_serialized
    def save_event(self, event, original_jpeg, annotated_jpeg, *,
                   ros_time_ns=0, map_id=None, map_version=None, actor='',
                   note='', source_sessions=None):
        """Store caller-encoded images and a snapshot without overwriting."""
        _require(not self.closed and not self.failed, 'writer unavailable')
        _require(all(isinstance(data, bytes) and data
                     for data in (original_jpeg, annotated_jpeg)),
                 'encoded image bytes are required')
        event = json.loads(json.dumps(event, allow_nan=False))
        _shape(event, EVENT)
        _require(re.fullmatch(r'[A-Za-z0-9_-]{1,128}', event['event_id'])
                 is not None,
                 'event ID cannot be used as a safe filename')
        stamp = datetime.now(timezone.utc)
        directory = ('events/' + stamp.strftime('%Y-%m-%d/%H-%M-%S-%f_') +
                     event['event_id'] + '/' + str(uuid4()))
        event['original_image_path'] = directory + '/original.jpg'
        event['annotated_image_path'] = directory + '/annotated.jpg'
        payload = dict(event=event, evidence_state='COMMITTED', map_id=map_id,
                       map_version=map_version, actor=actor, note=note,
                       source_sessions=[] if source_sessions is None
                       else source_sessions)
        # Validate first. A failed write can leave orphan files,
        # but never a successful evidence record referencing partial images.
        validate_record(dict(schema_version=1, log_id='validation', sequence=1,
                             record_id='validation',
                             record_type='event_snapshot',
                             recorded_at_utc=stamp.isoformat(),
                             ros_time_ns=ros_time_ns, payload=payload))
        self.root.write_new(event['original_image_path'], original_jpeg)
        self.root.write_new(event['annotated_image_path'], annotated_jpeg)
        self.root.write_new(directory + '/metadata.json',
                            json.dumps({'recorded_at_utc': stamp.isoformat(),
                                        'ros_time_ns': ros_time_ns,
                                        'event': event}, allow_nan=False,
                                       ensure_ascii=False).encode('utf-8'))
        return self.append('event_snapshot', payload, ros_time_ns=ros_time_ns)
