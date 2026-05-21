"""Anomaly detection over live telemetry.

Three detectors run side by side. A threshold detector with hysteresis, a rate
of change detector fitting a slope over a short window, and a rolling z score
detector. The engine composes them, dedups, and keeps a bounded history.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from enum import Enum
from typing import TYPE_CHECKING

import numpy as np

from .models import Anomaly, AnomalyKind, Severity

if TYPE_CHECKING:
    from decoder import CANDatabase, DecodedFrame

    from .telemetry import TelemetryState


class _Op(str, Enum):
    """Comparison used by a threshold rule."""

    GT = "gt"
    LT = "lt"
    ABS_GT = "abs_gt"


@dataclass(frozen=True)
class _Rule:
    """One threshold rule with its hysteresis release margin.

    release is the distance the value must travel back past the threshold before
    the rule clears. Without it a signal parked exactly on the threshold would
    flip active and inactive every frame and bury the operator in alerts.
    """

    signal: str
    op: _Op
    threshold: float
    severity: Severity
    message: str
    release: float


# The rule table drives the detector so adding a limit is a data change, not a
# new branch in a growing if else chain.
_RULES: tuple[_Rule, ...] = (
    _Rule("MotorTemp", _Op.GT, 120.0, Severity.CRITICAL, "Motor over temperature", 2.0),
    _Rule("InverterTemp", _Op.GT, 110.0, Severity.CRITICAL, "Inverter over temperature", 2.0),
    _Rule("CellTempMax", _Op.GT, 55.0, Severity.CRITICAL, "Cell over temperature", 2.0),
    _Rule("CellTempMax", _Op.GT, 45.0, Severity.WARNING, "Cell temperature high", 2.0),
    _Rule("PackSOC", _Op.LT, 5.0, Severity.CRITICAL, "Pack state of charge critical", 2.0),
    _Rule("PackSOC", _Op.LT, 15.0, Severity.WARNING, "Pack state of charge low", 2.0),
    _Rule("CellVoltageDelta", _Op.GT, 0.2, Severity.WARNING, "Pack cell imbalance", 0.02),
    _Rule("PackCurrent", _Op.ABS_GT, 900.0, Severity.CRITICAL, "Pack over current", 20.0),
    _Rule("CellVoltageMin", _Op.LT, 3.0, Severity.CRITICAL, "Cell under voltage", 0.05),
    # The ECUs already assert these fault flags on the bus and something has to watch
    # them. A flag is one bit, so it is compared against a half count and released well
    # below that. The physical limits above are what a monitor infers. These are what the
    # vehicle itself has concluded, which makes them the more authoritative signal.
    _Rule("IsolationFault", _Op.GT, 0.5, Severity.CRITICAL, "Battery isolation fault", 0.4),
    _Rule("OverTempFault", _Op.GT, 0.5, Severity.CRITICAL,
          "Battery pack over temperature fault", 0.4),
    _Rule("OverCurrentFault", _Op.GT, 0.5, Severity.CRITICAL,
          "Battery pack over current fault", 0.4),
    _Rule("MotorDerateActive", _Op.GT, 0.5, Severity.WARNING,
          "Motor power derated to protect the drivetrain", 0.4),
)


def _make_id(kind: AnomalyKind, signal: str, severity: Severity) -> str:
    """Build the stable dedup identity shared by every firing of one condition."""
    return f"{kind.value}:{signal}:{severity.value}"


class ThresholdDetector:
    """Flags signals crossing a fixed limit, with hysteresis to avoid storms."""

    def __init__(self) -> None:
        # Active state keyed by rule identity. A rule only emits on the rising
        # edge into active, never while it stays active, so hysteresis alone
        # governs how often the operator hears about a sustained fault.
        self._active: dict[str, bool] = {}

    @staticmethod
    def _fires(rule: _Rule, value: float) -> bool:
        if rule.op is _Op.GT:
            return value > rule.threshold
        if rule.op is _Op.LT:
            return value < rule.threshold
        return abs(value) > rule.threshold

    @staticmethod
    def _clears(rule: _Rule, value: float) -> bool:
        if rule.op is _Op.GT:
            return value < rule.threshold - rule.release
        if rule.op is _Op.LT:
            return value > rule.threshold + rule.release
        return abs(value) < rule.threshold - rule.release

    def evaluate(self, decoded: DecodedFrame, t_s: float) -> list[Anomaly]:
        found: list[Anomaly] = []
        for rule in _RULES:
            if rule.signal not in decoded.signals:
                continue
            value = decoded.signals[rule.signal]
            key = _make_id(AnomalyKind.THRESHOLD, rule.signal, rule.severity)
            key = f"{key}:{rule.threshold}"
            was_active = self._active.get(key, False)

            if not was_active and self._fires(rule, value):
                self._active[key] = True
                found.append(
                    Anomaly(
                        id=_make_id(AnomalyKind.THRESHOLD, rule.signal, rule.severity),
                        kind=AnomalyKind.THRESHOLD,
                        severity=rule.severity,
                        signal=rule.signal,
                        value=value,
                        threshold=rule.threshold,
                        description=rule.message,
                        ts=t_s,
                    )
                )
            elif was_active and self._clears(rule, value):
                self._active[key] = False
        return found


@dataclass(frozen=True)
class _RateRule:
    """One rate of change limit fitted over a trailing window."""

    signal: str
    window_s: float
    limit: float
    rising: bool
    severity: Severity
    message: str


_RATE_RULES: tuple[_RateRule, ...] = (
    # 2 percent per minute is 0.0333 percent per second.
    _RateRule("PackSOC", 20.0, -2.0 / 60.0, False, Severity.WARNING,
              "State of charge dropping fast"),
    _RateRule("MotorTemp", 3.0, 5.0, True, Severity.WARNING, "Motor temperature rising fast"),
)

_MIN_SLOPE_SAMPLES = 5


class RateOfChangeDetector:
    """Flags signals whose fitted slope exceeds a limit.

    The slope comes from a degree one least squares fit over the window rather
    than a two point difference. A naive difference of the two newest samples is
    dominated by sensor noise and would trip constantly.
    """

    def evaluate(self, state: TelemetryState, decoded: DecodedFrame, t_s: float) -> list[Anomaly]:
        found: list[Anomaly] = []
        for rule in _RATE_RULES:
            if rule.signal not in decoded.signals:
                continue
            samples = state.history(rule.signal, rule.window_s)
            if len(samples) < _MIN_SLOPE_SAMPLES:
                continue
            times = np.array([s[0] for s in samples], dtype=float)
            values = np.array([s[1] for s in samples], dtype=float)
            span = times[-1] - times[0]
            if span <= 0.0:
                # No time base means no slope. Skip rather than divide the fit
                # by a degenerate spread.
                continue
            times = times - times[0]
            slope = float(np.polyfit(times, values, 1)[0])

            tripped = slope > rule.limit if rule.rising else slope < rule.limit
            if tripped:
                found.append(
                    Anomaly(
                        id=_make_id(AnomalyKind.RATE_OF_CHANGE, rule.signal, rule.severity),
                        kind=AnomalyKind.RATE_OF_CHANGE,
                        severity=rule.severity,
                        signal=rule.signal,
                        value=slope,
                        threshold=rule.limit,
                        description=rule.message,
                        ts=t_s,
                    )
                )
        return found


_ZSCORE_WINDOW = 200
_ZSCORE_WARMUP = 30
_ZSCORE_LIMIT = 3.0
_ZSCORE_MIN_STD = 1e-9

# A z score is a test of statistical significance, not of practical significance. A
# signal whose rolling standard deviation is a millivolt will cross three sigma on
# noise that no engineer would call an anomaly. Requiring the spread to be at least
# this fraction of the signal's declared range adds the missing practical test, so a
# reading has to be both improbable and physically meaningful before it is reported.
_ZSCORE_MIN_STD_FRACTION = 0.005

# Cumulative counters have no stationary mean. Every fresh sample of a ramp sits above
# the mean of the samples behind it, so a rolling z score reports an outlier forever.
# Detecting a fault in these belongs to the rate of change detector, not to this one.
_CUMULATIVE_SIGNALS = frozenset({"Odometer", "TripDistance"})


class ZScoreDetector:
    """Flags samples far from a signal's rolling mean.

    Categorical and boolean signals are skipped. A z score on an enumeration
    like GearPosition is meaningless, and a constant signal has a near zero
    standard deviation that would both divide by zero and flag every sample.
    """

    def __init__(self, database: CANDatabase) -> None:
        self._skip = self._derive_skip(database)
        self._min_std = self._derive_min_std(database)
        self._windows: dict[str, deque[float]] = {}

    @staticmethod
    def _derive_skip(database: CANDatabase) -> set[str]:
        """Build the skip set from the DBC.

        A signal is categorical if it is four bits or fewer or if it carries a
        VAL_ enumeration table. Both are derived from the database so the list
        never drifts from the signal definitions. Cumulative counters are skipped
        too because a monotonic ramp has no stationary mean to score against.
        """
        skip: set[str] = set(_CUMULATIVE_SIGNALS)
        for message in database.messages:
            for sig in message.signals:
                if sig.bit_length <= 4 or sig.values:
                    skip.add(sig.name)
        return skip

    @staticmethod
    def _derive_min_std(database: CANDatabase) -> dict[str, float]:
        """Per signal spread floor, taken as a fraction of the declared range."""
        floors: dict[str, float] = {}
        for message in database.messages:
            for sig in message.signals:
                span = abs(sig.maximum - sig.minimum)
                floors[sig.name] = max(_ZSCORE_MIN_STD, span * _ZSCORE_MIN_STD_FRACTION)
        return floors

    def evaluate(self, decoded: DecodedFrame, t_s: float) -> list[Anomaly]:
        found: list[Anomaly] = []
        for name, value in decoded.signals.items():
            if name in self._skip:
                continue
            window = self._windows.get(name)
            if window is None:
                window = deque(maxlen=_ZSCORE_WINDOW)
                self._windows[name] = window

            # Score against the distribution before adding this sample so a
            # fresh outlier is measured against history, not against itself.
            if len(window) >= _ZSCORE_WARMUP:
                mean = float(np.mean(window))
                std = float(np.std(window))
                # Both tests must pass. The spread has to be wide enough for the
                # distribution to mean anything, and the sample has to sit far outside it.
                if std > self._min_std.get(name, _ZSCORE_MIN_STD):
                    z = (value - mean) / std
                    if abs(z) > _ZSCORE_LIMIT:
                        found.append(
                            Anomaly(
                                id=_make_id(AnomalyKind.ZSCORE, name, Severity.INFO),
                                kind=AnomalyKind.ZSCORE,
                                # A statistical outlier is informational. It says a reading
                                # is unusual against its own recent history, not that
                                # anything is broken. Faults come from the threshold and
                                # rate detectors, which encode real physical limits.
                                severity=Severity.INFO,
                                signal=name,
                                value=value,
                                threshold=_ZSCORE_LIMIT,
                                description=f"{name} statistical outlier z {z:.1f}",
                                ts=t_s,
                            )
                        )
            window.append(value)
        return found


_HISTORY_CAP = 500
_SUPPRESS_WINDOW_S = 2.0


class AnomalyEngine:
    """Runs all three detectors and dedups their output."""

    def __init__(self, database: CANDatabase) -> None:
        self._threshold = ThresholdDetector()
        self._rate = RateOfChangeDetector()
        self._zscore = ZScoreDetector(database)
        self._recent: deque[Anomaly] = deque(maxlen=_HISTORY_CAP)
        # Last emit time per (signal, kind, severity) so an identical alert does
        # not refire while the same condition persists frame after frame.
        self._last_emit: dict[tuple[str, AnomalyKind, Severity], float] = {}

    def evaluate(self, state: TelemetryState, decoded: DecodedFrame) -> list[Anomaly]:
        t_s = decoded.timestamp_us / 1_000_000.0
        candidates: list[Anomaly] = []
        candidates.extend(self._threshold.evaluate(decoded, t_s))
        candidates.extend(self._rate.evaluate(state, decoded, t_s))
        candidates.extend(self._zscore.evaluate(decoded, t_s))

        emitted: list[Anomaly] = []
        for anomaly in candidates:
            key = (anomaly.signal, anomaly.kind, anomaly.severity)
            last = self._last_emit.get(key)
            if last is not None and (t_s - last) < _SUPPRESS_WINDOW_S:
                continue
            self._last_emit[key] = t_s
            self._recent.append(anomaly)
            emitted.append(anomaly)
        return emitted

    def recent(self, limit: int | None = None) -> list[Anomaly]:
        """Return recent anomalies newest last, optionally capped to limit."""
        items = list(self._recent)
        if limit is not None and limit < len(items):
            return items[-limit:]
        return items
