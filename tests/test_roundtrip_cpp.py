"""End to end proof that the C++ encoder and the Python decoder agree.

This is the Definition of Done for the wire format. The simulator is run for a
full drive cycle, every frame it emits is decoded, and the decoded values are
checked against the physical behaviour and the DBC declared ranges.

Note on duration. The contract example uses a thirty second run, but the drive
cycle only brakes to a full stop after roughly sixty three seconds. The run here
uses the full ninety second cycle so the moves and stops property can be checked
against real behaviour rather than a run that never reaches the stop.
"""

from __future__ import annotations

import subprocess
from pathlib import Path

import pytest

from decoder import FrameDecoder, parse_dbc

_DURATION_S = 90.0
_SCENARIO = "drive_cycle"

# Publish rate per CAN id from the message inventory.
_RATES_HZ = {
    0x100: 100.0,
    0x101: 100.0,
    0x200: 10.0,
    0x201: 10.0,
    0x202: 10.0,
    0x203: 10.0,
    0x300: 50.0,
    0x301: 50.0,
    0x400: 100.0,
    0x401: 100.0,
    0x500: 5.0,
    0x501: 5.0,
    0x310: 100.0,
    0x311: 100.0,
}

_WIRE_FRAME_SIZE = 21


def _binary_path(repo_root: Path) -> Path:
    return repo_root / "build" / "simulator" / "can_simulator"


@pytest.fixture(scope="session")
def sim_run(repo_root, dbc_path):
    """Run the simulator once and decode every frame it emits.

    Skips the whole module when the binary has not been built.
    """
    binary = _binary_path(repo_root)
    if not binary.exists():
        pytest.skip(
            "simulator binary not built. build it with "
            "cmake -S . -B build && cmake --build build -j8"
        )

    result = subprocess.run(
        [
            str(binary),
            "--fast",
            "--duration",
            str(int(_DURATION_S)),
            "--scenario",
            _SCENARIO,
            "--output",
            "stdout",
            "--quiet",
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        timeout=120,
        check=True,
    )
    raw = result.stdout

    decoder = FrameDecoder(dbc_path)
    frames = []
    for offset in range(0, len(raw) - (len(raw) % _WIRE_FRAME_SIZE), _WIRE_FRAME_SIZE):
        record = raw[offset : offset + _WIRE_FRAME_SIZE]
        frames.append(decoder.decode_wire(record))

    sig_index = {}
    for message in parse_dbc(dbc_path).messages:
        for sig in message.signals:
            sig_index[(message.name, sig.name)] = sig

    return {
        "raw": raw,
        "frames": frames,
        "sig_index": sig_index,
    }


def _series(frames, message_name, signal_name):
    return [f.signals[signal_name] for f in frames if f is not None and f.name == message_name]


def test_output_byte_count_is_an_exact_multiple_of_the_record_size(sim_run):
    assert len(sim_run["raw"]) % _WIRE_FRAME_SIZE == 0


def test_every_frame_decodes_to_a_known_can_id(sim_run):
    unknown = sum(1 for f in sim_run["frames"] if f is None)
    assert unknown == 0


def test_all_fourteen_message_ids_appear(sim_run):
    seen = {f.frame_id for f in sim_run["frames"] if f is not None}
    assert seen == set(_RATES_HZ)


def test_observed_frame_counts_match_the_ecu_rates(sim_run):
    counts = {}
    for f in sim_run["frames"]:
        counts[f.frame_id] = counts.get(f.frame_id, 0) + 1
    for frame_id, rate in _RATES_HZ.items():
        expected = rate * _DURATION_S
        observed = counts.get(frame_id, 0)
        assert abs(observed - expected) <= 0.02 * expected, (
            f"id {frame_id:#x} observed {observed} expected about {expected}"
        )


def test_every_signal_value_lies_inside_its_declared_range(sim_run):
    sig_index = sim_run["sig_index"]
    violations = []
    for frame in sim_run["frames"]:
        if frame is None:
            continue
        for name, value in frame.signals.items():
            sig = sig_index[(frame.name, name)]
            tol = abs(sig.factor)
            if value < sig.minimum - tol or value > sig.maximum + tol:
                violations.append((frame.name, name, value, sig.minimum, sig.maximum))
    assert not violations, violations[:10]


def test_timestamps_are_monotonically_non_decreasing(sim_run):
    timestamps = [f.timestamp_us for f in sim_run["frames"] if f is not None]
    inversions = [
        (i, timestamps[i - 1], timestamps[i])
        for i in range(1, len(timestamps))
        if timestamps[i] < timestamps[i - 1]
    ]
    assert not inversions, f"{len(inversions)} backward steps, first few {inversions[:5]}"


def test_vehicle_moves_and_then_comes_to_rest(sim_run):
    speeds = _series(sim_run["frames"], "VehicleDynamics", "VehicleSpeed")
    assert max(speeds) > 50.0
    assert speeds[-1] < 0.5


def test_state_of_charge_falls_and_pack_current_swings_both_ways(sim_run):
    soc = _series(sim_run["frames"], "BatteryPackState", "PackSOC")
    current = _series(sim_run["frames"], "BatteryPackState", "PackCurrent")
    assert soc[-1] < soc[0]
    assert min(current) < 0.0  # regen charges the pack
    assert max(current) > 0.0  # traction discharges it


def test_big_endian_cell_temperatures_decode_to_sane_values(sim_run):
    for name in ("CellTempMin", "CellTempMax", "CellTempAvg"):
        values = _series(sim_run["frames"], "BatteryCellTemp", name)
        assert values, f"no {name} samples"
        assert min(values) >= -40.0
        assert max(values) <= 100.0
