"""서로 다른 프레임의 동일 종류·근접 위치 탐지가 누적됐을 때만 확정한다."""

import math


def _distance(a, b):
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])


class DetectionConfirmer:
    def __init__(self, *, confirm_count, window_sec, radius_m):
        if type(confirm_count) is not int or confirm_count < 1:
            raise ValueError("confirm_count must be a positive integer")
        if not (
            isinstance(window_sec, (int, float)) and math.isfinite(window_sec) and window_sec > 0
        ):
            raise ValueError("window_sec must be a positive finite number")
        if not (isinstance(radius_m, (int, float)) and math.isfinite(radius_m) and radius_m > 0):
            raise ValueError("radius_m must be a positive finite number")
        self._confirm_count = confirm_count
        self._window = window_sec
        self._radius = radius_m
        self._candidates = {}
        self._next_id = 0
        self._last_now = None

    def observe(self, detection, now):
        if not math.isfinite(now):
            raise ValueError("finite clock required")
        if self._last_now is not None and now < self._last_now:
            raise ValueError("clock moved backwards")
        self._last_now = now

        for candidate in self._candidates.values():
            candidate["observations"] = [
                (t, d) for t, d in candidate["observations"] if now - t <= self._window
            ]
        self._candidates = {cid: c for cid, c in self._candidates.items() if c["observations"]}
        if not detection.get("location_valid"):
            return None
        class_id = detection["class_id"]
        position = detection["map_position"]
        match_id, best_distance = None, None
        for candidate_id, candidate in self._candidates.items():
            if candidate["class_id"] != class_id:
                continue
            distance = _distance(candidate["position"], position)
            if distance <= self._radius and (best_distance is None or distance < best_distance):
                match_id, best_distance = candidate_id, distance
        if match_id is None:
            match_id = self._next_id
            self._next_id += 1
            self._candidates[match_id] = dict(
                class_id=class_id, position=position, observations=[], confirmed=False
            )
        candidate = self._candidates[match_id]
        candidate["position"] = position
        reference = detection.get("detection")
        if reference is not None:
            header = reference["source_header"]
            frame = (header["frame_id"], header["stamp"]["sec"], header["stamp"]["nanosec"])
            for _, previous in candidate["observations"]:
                old = previous.get("detection", {}).get("source_header")
                if old and frame == (old["frame_id"], old["stamp"]["sec"], old["stamp"]["nanosec"]):
                    return None
        candidate["observations"].append((now, detection))
        if len(candidate["observations"]) < self._confirm_count:
            candidate["confirmed"] = False
            return None
        if candidate["confirmed"]:
            return None
        candidate["confirmed"] = True
        return detection
