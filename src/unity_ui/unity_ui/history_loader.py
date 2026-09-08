"""Read-only GUI history model. No widgets, network, ROS or command replay."""

from dataclasses import dataclass, field

from unity_event.file_log import check_image, LogError, read_image, read_log


@dataclass
class HistoryView:
    latest: dict = field(default_factory=dict)
    history: dict = field(default_factory=dict)
    issues: list = field(default_factory=list)
    loaded: bool = False

    @property
    def complete(self):
        return self.loaded and not self.issues

    @property
    def active_markers(self):
        return {
            key: value for key, value in self.latest.items()
            if value['event']['status'] not in ('CLEARED', 'FALSE_POSITIVE')
            and value['event']['location_valid']}


class HistoryLoader:
    """Call refresh on GUI startup and after new local/cache records arrive.

    This bounded prototype rescans the file each time; schedule it outside the
    GUI render thread. A cache/network transport and incremental index are not
    provided. Historical snapshots never populate live robot readiness.
    """

    def __init__(self, root_path, max_line_bytes=1048576):
        self.root_path = root_path
        self.max_line_bytes = max_line_bytes
        self._last_identity = None
        self._last_sequence = 0
        self._continuity_broken = False

    def refresh(self):
        replay = read_log(self.root_path, max_line_bytes=self.max_line_bytes)
        view = HistoryView(loaded=replay.loaded, issues=list(replay.issues))
        if replay.records:
            identity = replay.records[0]['log_id']
            sequence = replay.records[-1]['sequence']
            if self._last_identity is not None and (
                    identity != self._last_identity or
                    sequence < self._last_sequence):
                self._continuity_broken = True
            self._last_identity, self._last_sequence = identity, sequence
        elif self._last_identity is not None:
            view.issues.append('PREVIOUS_HISTORY_UNAVAILABLE')
        if self._continuity_broken:
            view.issues.append('LOG_REPLACED_OR_TRUNCATED')
        for record in replay.records:
            payload = record['payload']
            event_id = payload['event']['event_id']
            view.history.setdefault(event_id, []).append(record)
            view.latest[event_id] = payload
        for event_id, payload in view.latest.items():
            event = payload['event']
            for key in ('original_image_path', 'annotated_image_path'):
                if not event[key]:
                    continue  # Pending/failed evidence may have no image yet.
                try:
                    check_image(self.root_path, event[key])
                except (OSError, LogError) as exc:
                    view.issues.append(f'IMAGE_UNAVAILABLE {event_id} {key}: '
                                       f'{exc}')
        return view

    def image_bytes(self, relative, max_bytes=67108864):
        """Load only the selected image; reject root escapes and symlinks."""
        return read_image(self.root_path, relative, max_bytes)
