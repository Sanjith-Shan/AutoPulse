"""Properties of the three anomaly detectors and the engine that composes them.

The detectors are driven directly with synthesised frames so each property is
isolated. Assertions are made on the anomaly fields rather than the concatenated
id string so a change to the id format does not silently break these tests.
"""

from __future__ import annotations

import pytest

from backend.anomaly import (
    AnomalyEngine,
    RateOfChangeDetector,
    ThresholdDetector,
    ZScoreDetector,
)
from backend.models import AnomalyKind, Severity
from backend.telemetry import TelemetryState
from decoder import DecodedFrame


def _frame(signals, t_s, frame_id=0x100, name="MotorStatus"):
    """Build a decoded frame carrying the given signals at time t_s seconds."""
    return DecodedFrame(
        frame_id=frame_id,
        name=name,
        timestamp_us=int(round(t_s * 1_000_000)),
        raw=b"",
        signals=dict(signals),
    )


def test_threshold_fires_on_rising_edge_and_holds_through_hysteresis():
    det = ThresholdDetector()

    def motor_temp(value, t):
        return det.evaluate(_frame({"MotorTemp": value}, t), t)

    # Rising past 120 fires once.
    first = motor_temp(121.0, 0.0)
    assert len(first) == 1
    assert first[0].kind is AnomalyKind.THRESHOLD
    assert first[0].severity is Severity.CRITICAL
    assert first[0].signal == "MotorTemp"

    # 119 is above the release point of 118, so the rule stays active and 121 does
    # not fire again while it is still active.
    assert motor_temp(119.0, 0.1) == []
    assert motor_temp(121.0, 0.2) == []

    # 117 is below the release point, so the rule clears without emitting.
    assert motor_temp(117.0, 0.3) == []

    # Having cleared, a fresh crossing fires again.
    assert len(motor_temp(121.0, 0.4)) == 1


def test_rate_of_change_fires_on_fast_motor_temp_rise(database):
    state = TelemetryState(database, history_seconds=60)
    det = RateOfChangeDetector()
    # Six samples rising at 6 degC per second, above the 5 degC per second limit.
    last = None
    for k in range(6):
        t = k * 0.5
        last = _frame({"MotorTemp": 50.0 + 6.0 * t}, t)
        state.update(last)
    found = det.evaluate(state, last, 2.5)
    assert len(found) == 1
    assert found[0].kind is AnomalyKind.RATE_OF_CHANGE
    assert found[0].signal == "MotorTemp"


def test_rate_of_change_ignores_slow_motor_temp_drift(database):
    state = TelemetryState(database, history_seconds=60)
    det = RateOfChangeDetector()
    last = None
    for k in range(6):
        t = k * 0.5
        last = _frame({"MotorTemp": 50.0 + 1.0 * t}, t)
        state.update(last)
    assert det.evaluate(state, last, 2.5) == []


def test_rate_of_change_fires_on_fast_soc_fall(database):
    state = TelemetryState(database, history_seconds=60)
    det = RateOfChangeDetector()
    # Falling at 3 percent per minute, faster than the 2 percent per minute limit.
    last = None
    for k in range(6):
        t = k * 4.0
        last = _frame({"PackSOC": 90.0 - 0.05 * t}, t, frame_id=0x200, name="BatteryPackState")
        state.update(last)
    found = det.evaluate(state, last, 20.0)
    assert len(found) == 1
    assert found[0].kind is AnomalyKind.RATE_OF_CHANGE
    assert found[0].signal == "PackSOC"


def test_zscore_fires_on_a_genuine_outlier_after_warmup(database):
    det = ZScoreDetector(database)
    # Thirty five samples with a spread wide enough to clear the per signal floor,
    # which for MotorTemp is 0.5 percent of its 255 degC declared range.
    for k in range(35):
        det.evaluate(_frame({"MotorTemp": 45.0 if k % 2 else 55.0}, k * 0.01), k * 0.01)
    found = det.evaluate(_frame({"MotorTemp": 200.0}, 1.0), 1.0)
    assert len(found) == 1
    assert found[0].kind is AnomalyKind.ZSCORE
    # A statistical outlier is informational, not a fault.
    assert found[0].severity is Severity.INFO
    assert found[0].signal == "MotorTemp"


def test_zscore_stays_silent_during_warmup(database):
    det = ZScoreDetector(database)
    for k in range(10):
        det.evaluate(_frame({"MotorTemp": 45.0 if k % 2 else 55.0}, k * 0.01), k * 0.01)
    # An outlier arriving before the warmup count is reached must not fire.
    assert det.evaluate(_frame({"MotorTemp": 200.0}, 1.0), 1.0) == []


def test_zscore_survives_a_constant_signal_without_dividing_by_zero(database):
    det = ZScoreDetector(database)
    emitted = []
    for k in range(40):
        emitted.extend(det.evaluate(_frame({"MotorTemp": 50.0}, k * 0.01), k * 0.01))
    assert emitted == []


def test_zscore_skips_categorical_and_flag_signals(database):
    det = ZScoreDetector(database)
    for name in ("GearPosition", "MotorState", "ChargeState", "HVACMode"):
        assert name in det._skip
    for flag in ("MotorDerateActive", "ContactorClosed", "ABSActive", "HeaterActive"):
        assert flag in det._skip


def test_normal_values_produce_zero_alerts(database):
    engine = AnomalyEngine(database)
    state = TelemetryState(database, history_seconds=60)
    normal = _frame(
        {"MotorTemp": 55.0, "InverterTemp": 60.0, "MotorRPM": 3000.0, "MotorTorque": 120.0},
        0.0,
    )
    assert engine.evaluate(state, normal) == []


def test_duplicate_alerts_are_suppressed_within_the_window(database):
    engine = AnomalyEngine(database)
    state = TelemetryState(database, history_seconds=60)
    # Prime a fast falling state of charge so the rate rule keeps firing.
    for k in range(6):
        t = k * 4.0
        state.update(
            _frame({"PackSOC": 90.0 - 0.05 * t}, t, frame_id=0x200, name="BatteryPackState")
        )

    def evaluate_at(t):
        frame = _frame({"PackSOC": 88.0}, t, frame_id=0x200, name="BatteryPackState")
        return engine.evaluate(state, frame)

    # First firing emits, a second inside two seconds is suppressed, and once the
    # window has passed the same condition emits again.
    assert len(evaluate_at(20.0)) == 1
    assert evaluate_at(20.5) == []
    assert len(evaluate_at(23.0)) == 1
