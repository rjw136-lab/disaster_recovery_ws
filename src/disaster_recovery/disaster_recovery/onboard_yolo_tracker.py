"""Tracker, marker ids and the /semantic_map/cached_objects payload of the onboard YOLO26n node (#56, design §6.6).

ROS-free. Detections arrive already projected into odom. Per class, each detection is matched greedily (smallest
distance first) to the track whose smoothed position is within the class gate (0.5 m low obstacle, 0.8 m person).
A track's position is the EMA (alpha 0.7) of the median of its last 5 positions; a track is published once it has
3 hits and is dropped 5 s after its last sighting. A box cut off by the frame's bottom still counts as a sighting
but does not move the track, and marks it low-confidence until the next whole box.

marker_id = 90000 + run_index * 10000 + seq, with run_index = int(start time) % 100000 and monotonic seq from 1, so
the ids of one run never repeat even past 10,000 tracks (reset() keeps seq) and differ from the Host's ids (#64).
"""
import json
from collections import deque
from dataclasses import dataclass, field
from typing import Deque, Dict, List, Mapping, Sequence

import numpy as np

CHANNEL_OF_CLASS: Dict[int, int] = {0: 1, 1: 2}


@dataclass(frozen=True)
class Detection:
    class_id: int
    x: float
    y: float
    conf: float
    truncated: bool


@dataclass(frozen=True)
class TrackerConfig:
    median_window: int = 5
    ema_alpha: float = 0.7
    track_ttl_s: float = 5.0
    gates_m: Mapping[int, float] = field(default_factory=lambda: {0: 0.5, 1: 0.8})
    min_publish_hits: int = 3
    low_conf_hits_threshold: int = 3
    marker_id_offset: int = 90000
    run_index: int = 0


@dataclass(frozen=True)
class TrackView:
    marker_id: int
    class_id: int
    x: float
    y: float
    conf: float
    hits: int
    low_confidence: bool


def run_index_from_time(t_s: float) -> int:
    return int(t_s) % 100000


@dataclass
class _Track:
    marker_id: int
    class_id: int
    xs: Deque[float]
    ys: Deque[float]
    x: float
    y: float
    conf: float
    hits: int
    last_seen: float
    last_truncated: bool


class OnboardTracker:
    def __init__(self, cfg: TrackerConfig):
        self.cfg = cfg
        self._tracks: List[_Track] = []
        self._seq = 0

    def __len__(self) -> int:
        return len(self._tracks)

    def reset(self) -> None:
        """Drop every track; the id sequence continues so no id of this run is reused."""
        self._tracks = []

    def _new_id(self) -> int:
        self._seq += 1
        return self.cfg.marker_id_offset + self.cfg.run_index * 10000 + self._seq

    def _start(self, d: Detection, now_s: float) -> None:
        n = self.cfg.median_window
        xs: Deque[float] = deque([] if d.truncated else [d.x], maxlen=n)
        ys: Deque[float] = deque([] if d.truncated else [d.y], maxlen=n)
        self._tracks.append(_Track(
            marker_id=self._new_id(), class_id=d.class_id, xs=xs, ys=ys,
            x=d.x, y=d.y, conf=d.conf, hits=1, last_seen=now_s, last_truncated=d.truncated))

    def _absorb(self, tr: _Track, d: Detection, now_s: float) -> None:
        a = self.cfg.ema_alpha
        tr.hits += 1
        tr.last_seen = now_s
        tr.conf = a * d.conf + (1.0 - a) * tr.conf
        tr.last_truncated = d.truncated
        if d.truncated:
            return
        was_empty = len(tr.xs) == 0
        tr.xs.append(d.x)
        tr.ys.append(d.y)
        if was_empty:
            tr.x = d.x
            tr.y = d.y
        else:
            tr.x = a * float(np.median(tr.xs)) + (1.0 - a) * tr.x
            tr.y = a * float(np.median(tr.ys)) + (1.0 - a) * tr.y

    def update(self, dets: Sequence[Detection], now_s: float) -> None:
        """Expire tracks unseen for longer than the TTL, then associate this frame's detections."""
        self._tracks = [t for t in self._tracks if now_s - t.last_seen <= self.cfg.track_ttl_s]
        for cls in sorted({d.class_id for d in dets}):
            cls_dets = [d for d in dets if d.class_id == cls]
            cls_tracks = [t for t in self._tracks if t.class_id == cls]
            gate = float(self.cfg.gates_m.get(cls, 0.5))
            pairs = []
            for ti, tr in enumerate(cls_tracks):
                for di, d in enumerate(cls_dets):
                    dist = float(np.hypot(d.x - tr.x, d.y - tr.y))
                    if dist <= gate:
                        pairs.append((dist, ti, di))
            used_t, used_d = set(), set()
            for _, ti, di in sorted(pairs):
                if ti in used_t or di in used_d:
                    continue
                used_t.add(ti)
                used_d.add(di)
                self._absorb(cls_tracks[ti], cls_dets[di], now_s)
            for di, d in enumerate(cls_dets):
                if di not in used_d:
                    self._start(d, now_s)

    def _view(self, t: _Track) -> TrackView:
        low = t.hits < self.cfg.low_conf_hits_threshold or t.last_truncated
        return TrackView(marker_id=t.marker_id, class_id=t.class_id, x=t.x, y=t.y, conf=t.conf, hits=t.hits,
                         low_confidence=bool(low))

    def views(self) -> List[TrackView]:
        """Every live track, publishable or not, by marker_id."""
        return sorted((self._view(t) for t in self._tracks), key=lambda v: v.marker_id)

    def live_count(self, now_s: float) -> int:
        """Tracks still within the TTL at now_s."""
        return sum(1 for t in self._tracks if now_s - t.last_seen <= self.cfg.track_ttl_s)

    def publishable(self, now_s: float) -> List[TrackView]:
        """Tracks with at least min_publish_hits hits that are still within the TTL at now_s, by marker_id."""
        live = [t for t in self._tracks
                if t.hits >= self.cfg.min_publish_hits and now_s - t.last_seen <= self.cfg.track_ttl_s]
        return sorted((self._view(t) for t in live), key=lambda v: v.marker_id)


def build_payload(tracks: Sequence[TrackView], names: Mapping[int, str], radii: Mapping[int, float],
                  frame_id: str = 'odom') -> str:
    """The Host's cached_objects JSON: frame_id and one object per track, floats rounded to 4 decimals, z 0."""
    objects = []
    for v in tracks:
        objects.append({
            'marker_id': int(v.marker_id),
            'class_id': int(v.class_id),
            'class_name': str(names.get(v.class_id, str(v.class_id))),
            'x': round(float(v.x), 4),
            'y': round(float(v.y), 4),
            'z': 0.0,
            'radius': round(float(radii.get(v.class_id, 0.22)), 4),
            'channel': int(CHANNEL_OF_CLASS.get(v.class_id, 1)),
            'conf': round(float(v.conf), 4),
            'hits': int(v.hits),
            'low_confidence': bool(v.low_confidence),
        })
    return json.dumps({'frame_id': frame_id, 'objects': objects})
