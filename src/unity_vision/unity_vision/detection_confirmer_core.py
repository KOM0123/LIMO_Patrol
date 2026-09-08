"""Turn a stream of raw per-frame localized detections into confirmed
sightings, before unity_event_manager will treat anything as a real event.

Pure logic, no ROS. A single bad frame (a shadow, a reflection, glare
mistaken for a puddle) must not trigger STOP/DETOUR - only a detection seen
consistently, in roughly the same map location, across several frames
within a short time window counts as confirmed. This does not replace
unity_event_manager's own dedup (which matches already-confirmed events
against each other by map position); it only decides when a raw stream
first counts as real enough to reach that stage at all.

confirm_count/window_sec/radius_m have no defaults on purpose - like every
other detection threshold in this project (docs/19 pending_decisions),
these need real-world tuning, not a guess.
"""

import math


def _distance(a, b):
    return math.hypot(a['x'] - b['x'], a['y'] - b['y'])


class DetectionConfirmer:
    """Bounded per-class, per-location voting window over raw detections."""

    def __init__(self, *, confirm_count, window_sec, radius_m):
        if type(confirm_count) is not int or confirm_count < 1:
            raise ValueError('confirm_count must be a positive integer')
        if not (isinstance(window_sec, (int, float))
                and math.isfinite(window_sec) and window_sec > 0):
            raise ValueError('window_sec must be a positive finite number')
        if not (isinstance(radius_m, (int, float))
                and math.isfinite(radius_m) and radius_m > 0):
            raise ValueError('radius_m must be a positive finite number')
        self._confirm_count = confirm_count
        self._window = window_sec
        self._radius = radius_m
        self._candidates = {}
        self._next_id = 0
        self._last_now = None

    def observe(self, detection, now):
        """detection: dict with 'class_id' (str), 'map_position'
        ({'x', 'y', ...}) and 'location_valid' (bool) - the same shape
        used elsewhere for a LocalizedDetection.

        Returns `detection` unchanged the moment its spatial cluster first
        reaches confirm_count sightings within window_sec (edge-triggered:
        a cluster that later drops below the count, e.g. because the spill
        was cleaned up and stopped being detected, must cross the
        threshold again before it is reported as confirmed a second time).
        Returns None otherwise. An invalid (location_valid=False)
        detection is never confirmable, but still advances the clock so
        other candidates age out correctly.
        """
        if not math.isfinite(now):
            raise ValueError('finite clock required')
        if self._last_now is not None and now < self._last_now:
            raise ValueError('clock moved backwards')
        self._last_now = now
        # Prune every candidate's window first, so a spot that stopped
        # being detected ages out even though no new observation is ever
        # routed to it again.
        for candidate in self._candidates.values():
            candidate['observations'] = [
                (t, d) for t, d in candidate['observations']
                if now - t <= self._window]
        self._candidates = {cid: c for cid, c in self._candidates.items()
                            if c['observations']}
        if not detection.get('location_valid'):
            return None
        class_id = detection['class_id']
        position = detection['map_position']
        match_id, best_distance = None, None
        for candidate_id, candidate in self._candidates.items():
            if candidate['class_id'] != class_id:
                continue
            distance = _distance(candidate['position'], position)
            if distance <= self._radius and (
                    best_distance is None or distance < best_distance):
                match_id, best_distance = candidate_id, distance
        if match_id is None:
            match_id = self._next_id
            self._next_id += 1
            self._candidates[match_id] = dict(
                class_id=class_id, position=position, observations=[],
                confirmed=False)
        candidate = self._candidates[match_id]
        candidate['position'] = position
        candidate['observations'].append((now, detection))
        if len(candidate['observations']) < self._confirm_count:
            candidate['confirmed'] = False
            return None
        if candidate['confirmed']:
            return None
        candidate['confirmed'] = True
        return detection
