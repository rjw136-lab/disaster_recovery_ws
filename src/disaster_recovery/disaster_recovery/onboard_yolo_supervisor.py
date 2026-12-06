"""When the onboard YOLO26n node runs, and how fast (#56, design §6.1 and §6.2). ROS-free.

FailoverSupervisor: the node is ACTIVE only while the Host is unreachable. It goes ACTIVE when no /heartbeat has
arrived for heartbeat_timeout_s (3.0 s, the controller's own timeout) after a first heartbeat was seen, so a Host
that has not started yet does not wake it. It returns to IDLE only after failback_stable_s (2.0 s) of heartbeats
with no gap over failback_max_gap_s (0.5 s), so a flapping link keeps the onboard detector on.

ThermalGovernor: 2.5 Hz normally, 1.5 Hz from 76 degC until the SoC is back at 70 degC or below.
"""
import math
from typing import Optional


class FailoverSupervisor:
    def __init__(self, heartbeat_timeout_s: float = 3.0, failback_stable_s: float = 2.0,
                 failback_max_gap_s: float = 0.5, require_first_heartbeat: bool = True,
                 force_active: bool = False, start_s: float = 0.0):
        self.heartbeat_timeout_s = float(heartbeat_timeout_s)
        self.failback_stable_s = float(failback_stable_s)
        self.failback_max_gap_s = float(failback_max_gap_s)
        self.require_first_heartbeat = bool(require_first_heartbeat)
        self.force_active = bool(force_active)
        self.start_s = float(start_s)
        self._last_hb: Optional[float] = None
        self._streak_start: Optional[float] = None
        self._active = False

    @property
    def active(self) -> bool:
        return self.force_active or self._active

    def seconds_since_heartbeat(self, now_s: float) -> Optional[float]:
        return None if self._last_hb is None else now_s - self._last_hb

    def on_heartbeat(self, now_s: float) -> None:
        """A heartbeat more than failback_max_gap_s after the previous one starts a new streak."""
        if self._last_hb is None or now_s - self._last_hb > self.failback_max_gap_s:
            self._streak_start = now_s
        self._last_hb = now_s

    def should_publish(self, now_s: float) -> bool:
        """True when ACTIVE and not in a fresh-heartbeat failback window (always True under force_active)."""
        if self.force_active:
            return True
        if not self._active:
            return False
        return self._last_hb is None or now_s - self._last_hb > self.failback_max_gap_s

    def update(self, now_s: float) -> bool:
        """True while ACTIVE."""
        if self.force_active:
            return True
        if self._active:
            if (self._last_hb is not None and self._streak_start is not None
                    and self._last_hb - self._streak_start >= self.failback_stable_s
                    and now_s - self._last_hb <= self.failback_max_gap_s):
                self._active = False
        else:
            ref = self._last_hb
            if ref is None and not self.require_first_heartbeat:
                ref = self.start_s
            if ref is not None and now_s - ref > self.heartbeat_timeout_s:
                self._active = True
                self._streak_start = None
        return self._active


class ThermalGovernor:
    def __init__(self, rate_hz: float = 2.5, backoff_rate_hz: float = 1.5, backoff_c: float = 76.0,
                 recover_c: float = 70.0):
        self.rate_hz = float(rate_hz)
        self.backoff_rate_hz = float(backoff_rate_hz)
        self.backoff_c = float(backoff_c)
        self.recover_c = float(recover_c)
        self._backoff = False

    @property
    def backoff(self) -> bool:
        return self._backoff

    def update(self, temp_c: Optional[float]) -> float:
        """The inference rate for this SoC temperature; an unknown temperature keeps the current rate."""
        if temp_c is not None:
            if temp_c >= self.backoff_c:
                self._backoff = True
            elif temp_c <= self.recover_c:
                self._backoff = False
        return self.backoff_rate_hz if self._backoff else self.rate_hz


def read_temp_c(path: str) -> Optional[float]:
    """A thermal_zone temp file (millidegrees) in degC, or None when it is missing, unparsable or not finite."""
    try:
        with open(path, encoding='utf-8') as f:
            value = float(f.read().strip()) / 1000.0
    except (OSError, ValueError):
        return None
    return value if math.isfinite(value) else None


def read_throttled(path: str) -> Optional[str]:
    """The stripped text of a throttled-status file (e.g. vcgencmd output saved by a helper), or None."""
    try:
        with open(path, encoding='utf-8') as f:
            return f.read().strip()
    except OSError:
        return None
