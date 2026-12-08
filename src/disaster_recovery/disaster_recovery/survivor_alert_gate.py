"""ROS-free re-trigger gate for the survivor alert (#66 follow-up).

The host AI pipeline used to publish /disaster/victim_alert on every confirmed frame
(15 Hz), so a person staying in view kept the HUD alert banner lit indefinitely.
The gate confirms a person over `min_consecutive` frames (flicker debounce), then
rate-limits re-announcement to one alert per `cooldown_sec` while the person stays
visible. A missed frame resets the streak and re-arms the gate, so the next
confirmation alerts immediately.
"""
from typing import Optional


class SurvivorAlertGate:
    """Consecutive-frame debounce plus re-trigger cooldown for survivor alerts."""

    def __init__(self, min_consecutive: int = 2, cooldown_sec: float = 5.0):
        self.min_consecutive = max(1, int(min_consecutive))
        self.cooldown_sec = max(0.0, float(cooldown_sec))
        self._consecutive = 0
        self._last_alert: Optional[float] = None

    @property
    def consecutive(self) -> int:
        """Current streak of consecutive person-detected frames."""
        return self._consecutive

    @property
    def confirmed(self) -> bool:
        """True once the streak reaches min_consecutive."""
        return self._consecutive >= self.min_consecutive

    def update(self, person_detected: bool, now: float) -> bool:
        """Feed one detection frame; return True iff the survivor alert should publish."""
        if person_detected:
            self._consecutive += 1
        else:
            self._consecutive = 0
            self._last_alert = None
        if not self.confirmed:
            return False
        if self._last_alert is not None and (now - self._last_alert) < self.cooldown_sec:
            return False
        self._last_alert = now
        return True
