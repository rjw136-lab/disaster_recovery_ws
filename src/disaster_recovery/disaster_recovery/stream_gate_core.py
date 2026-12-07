"""ROS-free state machine and byte/message counters for outbound Wi-Fi stream gating (#62).

Reuses FailoverSupervisor from onboard_yolo_supervisor with the same defaults:
  - Before the first /heartbeat arrives: OPEN (forward).
  - After heartbeat_timeout_s (3.0 s) without /heartbeat: BLOCKED (ACTIVE, drop without buffering).
  - After failback_stable_s (2.0 s) of /heartbeat with gaps <= failback_max_gap_s (0.5 s): OPEN (IDLE).
"""
from dataclasses import dataclass
from typing import Any, Dict, Sequence

from disaster_recovery.onboard_yolo_supervisor import FailoverSupervisor


@dataclass
class StreamCounters:
    forwarded_msgs: int = 0
    forwarded_bytes: int = 0
    dropped_msgs: int = 0
    dropped_bytes: int = 0

    def as_dict(self) -> Dict[str, int]:
        return {
            'forwarded_msgs': self.forwarded_msgs,
            'forwarded_bytes': self.forwarded_bytes,
            'dropped_msgs': self.dropped_msgs,
            'dropped_bytes': self.dropped_bytes,
        }


class StreamGateCore:
    """Decides whether each outbound stream packet should be forwarded or dropped."""

    def __init__(
        self,
        stream_names: Sequence[str] = ('camera', 'audio'),
        heartbeat_timeout_s: float = 3.0,
        failback_stable_s: float = 2.0,
        failback_max_gap_s: float = 0.5,
        require_first_heartbeat: bool = True,
        force_active: bool = False,
        start_s: float = 0.0,
    ) -> None:
        self._sup = FailoverSupervisor(
            heartbeat_timeout_s=heartbeat_timeout_s,
            failback_stable_s=failback_stable_s,
            failback_max_gap_s=failback_max_gap_s,
            require_first_heartbeat=require_first_heartbeat,
            force_active=force_active,
            start_s=start_s,
        )
        self._streams: Dict[str, StreamCounters] = {name: StreamCounters() for name in stream_names}

    def is_blocked(self, now_s: float) -> bool:
        """True while the link is considered disconnected (supervisor ACTIVE)."""
        return self._sup.update(now_s)

    def on_heartbeat(self, now_s: float) -> bool:
        """Record a /heartbeat arrival and return whether the gate is currently blocked.

        Calling update() before on_heartbeat() ensures an outage exceeding heartbeat_timeout_s
        is never masked when no poll happened during the silent interval.
        """
        self._sup.update(now_s)
        self._sup.on_heartbeat(now_s)
        return self._sup.update(now_s)

    def on_message(self, stream: str, nbytes: int, now_s: float) -> bool:
        """Record an incoming packet on `stream` and return True if it should be forwarded."""
        counters = self._streams.get(stream)
        if counters is None:
            raise ValueError(f'unknown stream: {stream!r}')
        blocked = self._sup.update(now_s)
        size = max(0, int(nbytes))
        if blocked:
            counters.dropped_msgs += 1
            counters.dropped_bytes += size
            return False
        counters.forwarded_msgs += 1
        counters.forwarded_bytes += size
        return True

    def status_dict(self, now_s: float) -> Dict[str, Any]:
        """Build JSON-ready gate status snapshot."""
        blocked = self._sup.update(now_s)
        hb_age = self._sup.seconds_since_heartbeat(now_s)
        return {
            'state': 'BLOCKED' if blocked else 'OPEN',
            'supervisor_state': 'ACTIVE' if blocked else 'IDLE',
            'heartbeat_age_s': None if hb_age is None else round(hb_age, 3),
            'streams': {name: c.as_dict() for name, c in self._streams.items()},
        }
