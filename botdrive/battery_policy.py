"""Motor-side battery supervision. Times are Pi monotonic seconds."""

from collections import deque
import math


DEFAULTS = dict(warn_v=25.8, return_v=25.4, critical_v=23.6, emergency_v=22.4,
                recover_v=26.4, auto_return=True)
STALE_S = 2.0


def settings(overrides):
    if not isinstance(overrides, dict) or overrides.keys() - DEFAULTS.keys():
        raise ValueError("Expected a battery object with known settings")
    cfg = {**DEFAULTS, **overrides}
    if type(cfg["auto_return"]) is not bool:
        raise ValueError("battery.auto_return must be boolean")
    keys = ("emergency_v", "critical_v", "return_v", "warn_v", "recover_v")
    thresholds = [cfg[key] for key in keys]
    if not all(type(v) in (int, float) and 20 <= v <= 29.2 for v in thresholds):
        raise ValueError("Battery thresholds must be numbers from 20 to 29.2 V")
    if any(a >= b for a, b in zip(thresholds, thresholds[1:])):
        raise ValueError("Expected emergency_v < critical_v < return_v < warn_v < recover_v")
    return cfg


class BatteryPolicy:
    """One instance per motor service. Call under the controller lock."""

    def __init__(self, overrides):
        self.cfg = settings(overrides)
        self.volts = self.at = None
        self.sample_id = 0
        self.latch = None
        self.low = False
        self.history = deque(maxlen=64)
        self.interrupt()

    def interrupt(self):
        # Missing observations cannot count toward recovery or another dwell.
        self.history.clear()
        self.trend = None
        self.warn_since = self.reserve_since = self.critical_since = self.recover_since = None

    def fresh(self, now):
        return self.at is not None and 0 <= now - self.at < STALE_S

    def locked(self, now):
        return (not self.fresh(now) or self.latch is not None or
                self.volts <= self.cfg["return_v"])

    def observe(self, volts, at, *, parked):
        """Commit one completed CAN sample. Repeated status reads never enter here."""
        if not math.isfinite(at) or not math.isfinite(volts):
            raise ValueError("Invalid battery reading")
        if self.at is not None and at <= self.at:
            return
        if not self.fresh(at):
            self.interrupt()
        self.volts, self.at = volts, at
        self.sample_id += 1
        cfg = self.cfg

        # Debounce the warning in both directions. A smaller voltage may cross
        # several thresholds in one sample, so the three timers are independent.
        def since(start, active):
            return (at if start is None else start) if active else None

        warning = volts <= cfg["warn_v"]
        self.warn_since = since(self.warn_since, warning != self.low)
        if self.warn_since is not None and at - self.warn_since >= 3:
            self.low, self.warn_since = warning, None
        self.reserve_since = since(self.reserve_since, volts <= cfg["return_v"])
        self.critical_since = since(self.critical_since, volts <= cfg["critical_v"])
        if (volts <= cfg["emergency_v"] or
                (self.critical_since is not None and at - self.critical_since >= 1)):
            self.latch = "critical"
        elif self.latch is None and self.reserve_since is not None and at - self.reserve_since >= 2:
            self.latch = "reserve"

        self.recover_since = since(self.recover_since, self.latch and parked and volts > cfg["recover_v"])
        if self.recover_since is not None and at - self.recover_since >= 15:
            self.latch = self.recover_since = None
        self._update_trend()

    def _update_trend(self):
        # Linear fit with actual sample times. Never extrapolate charge or runtime.
        self.history.append((self.at, self.volts))
        while self.at - self.history[0][0] > 30:
            self.history.popleft()
        self.trend = None
        if self.at - self.history[0][0] < 10:
            return
        sx = sy = sxx = sxy = 0.
        for stamp, value in self.history:
            x, y = stamp - self.at, value - self.volts
            sx += x
            sy += y
            sxx += x*x
            sxy += x*y
        n = len(self.history)
        self.trend = round(60 * (n*sxy - sx*sy) / (n*sxx - sx*sx), 3)

    def snapshot(self, now):
        state = self.latch or ("low" if self.low else "normal")
        if not self.fresh(now):
            state = "unknown" if self.at is None else "stale"
        return dict(self.cfg, profile="8S LiFePO₄", state=state, volts=self.volts,
                    trend_v_min=None if state == "stale" else self.trend,
                    locked=self.locked(now))
