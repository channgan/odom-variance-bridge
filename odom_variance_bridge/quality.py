"""Sustained consistency alarms, independent of adaptive baseline learning.

Times are monotonic reception times (or ordered log publication times), in
seconds. Residual inputs are the estimator's latest three-axis RMS in cm and
dimensionless baseline ratios. This detects internal inconsistency, not
absolute position accuracy.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Tuple


Vector3 = Tuple[float, float, float]
QUALITY_DEFAULTS = {
    "warning_ratio": 2.0,
    "critical_ratio": 3.0,
    "warning_abs_cm": 2.0,
    "critical_abs_cm": 3.0,
    "warn_hold_s": 0.3,
    "critical_hold_s": 0.2,
    "recover_ratio": 1.5,
    "recover_abs_cm": 1.5,
    "recover_hold_s": 2.0,
    "max_update_gap_s": 0.2,
}


@dataclass(frozen=True)
class QualityDecision:
    level: str
    degraded: bool
    warning: bool
    critical: bool
    reason: str


def _vector(value) -> Optional[Vector3]:
    """Return a valid nonnegative three-vector, never propagate NaN."""
    try:
        if len(value) != 3:
            return None
        result = tuple(float(item) for item in value)
    except (TypeError, ValueError, OverflowError):
        return None
    if not all(math.isfinite(item) and item >= 0.0 for item in result):
        return None
    return result


def _positive(name, value):
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        raise ValueError("%s must be finite and positive" % name)
    if not math.isfinite(number) or number <= 0.0:
        raise ValueError("%s must be finite and positive" % name)
    return number


class QualityMonitor:
    """Latch sustained alarms and clear them only after healthy recovery.

    Any axis crossing either the relative OR absolute threshold starts the
    corresponding dwell timer. Recovery requires every axis below BOTH lower
    thresholds. Missing data, unknown airborne state after takeoff, unhealthy
    flight, explicit faults and timing discontinuities interrupt all dwell
    timers; they cannot quietly clear an active alarm.
    """

    def __init__(self, *, warning_ratio=2.0, critical_ratio=3.0,
                 warning_abs_cm=2.0, critical_abs_cm=3.0,
                 warn_hold_s=0.3, critical_hold_s=0.2,
                 recover_ratio=1.5, recover_abs_cm=1.5,
                 recover_hold_s=2.0, max_update_gap_s=0.2):
        settings = dict(
            warning_ratio=warning_ratio, critical_ratio=critical_ratio,
            warning_abs_cm=warning_abs_cm, critical_abs_cm=critical_abs_cm,
            warn_hold_s=warn_hold_s, critical_hold_s=critical_hold_s,
            recover_ratio=recover_ratio, recover_abs_cm=recover_abs_cm,
            recover_hold_s=recover_hold_s, max_update_gap_s=max_update_gap_s,
        )
        self.parameters = {name: _positive(name, value)
                           for name, value in settings.items()}
        p = self.parameters
        if not p["recover_ratio"] < p["warning_ratio"] <= p["critical_ratio"]:
            raise ValueError("ratio thresholds must satisfy recovery < warning <= critical")
        if not p["recover_abs_cm"] < p["warning_abs_cm"] <= p["critical_abs_cm"]:
            raise ValueError("absolute thresholds must satisfy recovery < warning <= critical")
        self.reset()

    def reset(self):
        """Start a new flight; do not carry its predecessor's alarm or timers."""
        self._level = "warming"
        self._reason = "residual_warming"
        self._last_time = None
        self._was_airborne = False
        self._seen_valid_airborne = False
        self._clear_dwell()

    def _clear_dwell(self):
        self._warn_since = None
        self._critical_since = None
        self._recover_since = None

    def _decision(self):
        return QualityDecision(
            level=self._level,
            degraded=self._level == "degraded",
            warning=self._level == "warning",
            critical=self._level in ("error", "degraded"),
            reason=self._reason,
        )

    def _degrade(self, reason):
        self._clear_dwell()
        self._level, self._reason = "degraded", reason
        return self._decision()

    @staticmethod
    def _elapsed(now, since, duration):
        return since is not None and now - since >= duration - 1e-9

    def update(self, time_s, ratio, residual_rms_cm, *, airborne,
               healthy, fault=False) -> QualityDecision:
        # A positively known landing is the only implicit flight reset.
        if airborne is False:
            self.reset()
            self._reason = "not_airborne"
            return self._decision()

        try:
            now = float(time_s)
            finite_time = math.isfinite(now)
        except (TypeError, ValueError, OverflowError):
            now, finite_time = 0.0, False
        timing_issue = None
        if not finite_time:
            timing_issue = "time_invalid"
        elif self._last_time is not None:
            delta = now - self._last_time
            if delta <= 0.0:
                timing_issue = "time_nonmonotonic"
            elif delta > self.parameters["max_update_gap_s"] + 1e-9:
                timing_issue = "update_gap"
        self._last_time = now if finite_time else None

        if airborne is None:
            self._clear_dwell()
            if self._was_airborne:
                return self._degrade("flight_state_unknown")
            self._reason = "flight_state_unknown"
            return self._decision()
        self._was_airborne = True
        if fault:
            return self._degrade("fault")
        if not healthy:
            return self._degrade("unhealthy")
        if timing_issue is not None:
            self._clear_dwell()
            if self._seen_valid_airborne or self._level in ("warning", "error", "degraded"):
                return self._degrade(timing_issue)
            self._reason = timing_issue
            return self._decision()

        if ratio is None or residual_rms_cm is None:
            self._clear_dwell()
            if self._seen_valid_airborne:
                return self._degrade("residual_missing")
            # An explicit fault during startup must remain latched, too.
            if self._level == "warming":
                self._reason = "residual_warming"
            return self._decision()
        relative = _vector(ratio)
        absolute = _vector(residual_rms_cm)
        if relative is None or absolute is None:
            return self._degrade("invalid_residual")
        self._seen_valid_airborne = True
        p = self.parameters
        peak_ratio, peak_cm = max(relative), max(absolute)
        warning = peak_ratio >= p["warning_ratio"] or peak_cm >= p["warning_abs_cm"]
        critical = peak_ratio >= p["critical_ratio"] or peak_cm >= p["critical_abs_cm"]
        recovery = peak_ratio < p["recover_ratio"] and peak_cm < p["recover_abs_cm"]
        self._warn_since = (now if self._warn_since is None else self._warn_since) if warning else None
        self._critical_since = (now if self._critical_since is None else self._critical_since) if critical else None

        if self._level == "warming":
            self._level, self._reason = "ok", "consistent"
        if self._level != "degraded":
            if self._elapsed(now, self._critical_since, p["critical_hold_s"]):
                self._level, self._reason = "error", "residual_critical"
            elif self._level == "ok" and self._elapsed(now, self._warn_since, p["warn_hold_s"]):
                self._level, self._reason = "warning", "residual_warning"

        if self._level in ("warning", "error", "degraded") and recovery:
            if self._recover_since is None:
                self._recover_since = now
            if self._elapsed(now, self._recover_since, p["recover_hold_s"]):
                self._level, self._reason = "ok", "recovered"
                self._clear_dwell()
        else:
            self._recover_since = None
        return self._decision()


def guarded_variances(suggested, decision, *, warning_std_m=0.10,
                      critical_std_m=0.20) -> Optional[Vector3]:
    """Apply an alarm floor to three position variances, in square metres.

    Values already above the floor are preserved. The ROS adapter separately
    preserves larger incoming covariance during alarms, even when ordinary
    output mapping was configured to replace incoming covariance.
    """
    warning_std = _positive("warning_std_m", warning_std_m)
    critical_std = _positive("critical_std_m", critical_std_m)
    if critical_std < warning_std:
        raise ValueError("critical_std_m must be >= warning_std_m")
    values = None if suggested is None else _vector(suggested)
    if suggested is not None and values is None:
        raise ValueError("suggested variances must be three finite nonnegative values")
    if decision.critical or decision.degraded:
        floor = critical_std * critical_std
    elif decision.warning:
        floor = warning_std * warning_std
    else:
        return values
    return tuple(max(value, floor) for value in (values or (0.0, 0.0, 0.0)))
