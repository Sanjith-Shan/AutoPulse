"""Properties of the bit level CAN codec and the frame decoder.

The decoder is a direct port of the simulator's C++ codec. These tests pin the
bit placement, the signed decode, saturation on overflow, and a full round trip
of every signal in every message so a drift between the two implementations would
show up here first.
"""

from __future__ import annotations

import pytest

from decoder import ByteOrder, SignalDef
from decoder.frame_decoder import decode_signal, encode_signal, insert_raw

_MESSAGE_NAMES = [
    "MotorStatus",
    "MotorPower",
    "BatteryPackState",
    "BatteryCellVoltage",
    "BatteryCellTemp",
    "BatteryStatus",
    "VehicleDynamics",
    "VehicleState",
    "BrakeStatus",
    "WheelSpeeds",
    "ThermalStatus",
    "CabinClimate",
]


def _make_signal(name, start_bit, bit_length, byte_order, is_signed, factor, offset):
    """Build a minimal SignalDef for a placement or codec test."""
    return SignalDef(
        name=name,
        start_bit=start_bit,
        bit_length=bit_length,
        byte_order=byte_order,
        is_signed=is_signed,
        factor=factor,
        offset=offset,
        minimum=0.0,
        maximum=0.0,
        unit="",
        receivers=(),
    )


def _encodable_physical_bounds(sig: SignalDef):
    """Return the lowest and highest physical value the field can hold."""
    if sig.is_signed:
        raw_lo = -(1 << (sig.bit_length - 1))
        raw_hi = (1 << (sig.bit_length - 1)) - 1
    else:
        raw_lo = 0
        raw_hi = (1 << sig.bit_length) - 1
    lo = raw_lo * sig.factor + sig.offset
    hi = raw_hi * sig.factor + sig.offset
    return (lo, hi) if lo <= hi else (hi, lo)


def test_big_endian_signal_places_msb_in_first_byte():
    sig = _make_signal("be", 7, 16, ByteOrder.BIG_ENDIAN, False, 1.0, 0.0)
    data = bytearray(8)
    insert_raw(data, sig, 0xABCD)
    assert data[0] == 0xAB
    assert data[1] == 0xCD


def test_little_endian_signal_places_lsb_in_first_byte():
    sig = _make_signal("le", 0, 16, ByteOrder.LITTLE_ENDIAN, False, 1.0, 0.0)
    data = bytearray(8)
    insert_raw(data, sig, 0xABCD)
    assert data[0] == 0xCD
    assert data[1] == 0xAB


def test_signed_field_decodes_two_complement_including_most_negative(dbc):
    torque = dbc.message_by_name("MotorStatus").signal_by_name("MotorTorque")
    # Most negative representable raw for a 16 bit field is minus 32768.
    most_negative = -(1 << (torque.bit_length - 1)) * torque.factor
    data = bytearray(8)
    encode_signal(data, torque, most_negative)
    assert decode_signal(data, torque) == pytest.approx(most_negative)

    # A small negative exercises the sign bit without saturating.
    data = bytearray(8)
    encode_signal(data, torque, -0.1)
    assert decode_signal(data, torque) == pytest.approx(-0.1)


@pytest.mark.parametrize("message_name", _MESSAGE_NAMES)
def test_every_signal_round_trips_within_one_quantisation_step(dbc, message_name):
    message = dbc.message_by_name(message_name)
    for sig in message.signals:
        enc_lo, enc_hi = _encodable_physical_bounds(sig)
        lo = max(sig.minimum, enc_lo)
        hi = min(sig.maximum, enc_hi)
        assert lo <= hi, f"{message_name}.{sig.name} has no encodable overlap"
        steps = 15
        for k in range(steps):
            frac = k / (steps - 1)
            value = lo + frac * (hi - lo)
            data = bytearray(8)
            encode_signal(data, sig, value)
            decoded = decode_signal(data, sig)
            assert abs(decoded - value) <= abs(sig.factor) + 1e-9, (
                f"{message_name}.{sig.name} value {value} decoded {decoded}"
            )


def test_encode_saturates_at_the_top_of_the_field(dbc):
    rpm = dbc.message_by_name("MotorStatus").signal_by_name("MotorRPM")
    data = bytearray(8)
    encode_signal(data, rpm, 99999.0)
    assert decode_signal(data, rpm) == pytest.approx(32767.5)


def test_encode_saturates_at_the_bottom_of_the_field(dbc):
    rpm = dbc.message_by_name("MotorStatus").signal_by_name("MotorRPM")
    data = bytearray(8)
    encode_signal(data, rpm, -5.0)
    assert decode_signal(data, rpm) == pytest.approx(0.0)


def test_adjacent_little_endian_signals_do_not_corrupt_each_other(decoder):
    data = decoder.encode("MotorStatus", {"MotorState": 3.0, "MotorDerateActive": 1.0})
    # MotorState occupies bits 48 to 51 and MotorDerateActive bit 52, both in byte 6.
    assert data[6] == 0x13
    frame = decoder.decode(0x100, data)
    assert frame.signals["MotorState"] == pytest.approx(3.0)
    assert frame.signals["MotorDerateActive"] == pytest.approx(1.0)


def test_decode_of_unknown_can_id_returns_none(decoder):
    assert decoder.decode(0x999, b"\x00" * 8) is None


def test_decode_wire_rejects_a_record_that_is_not_twenty_one_bytes(decoder):
    assert decoder.decode_wire(b"\x00" * 20) is None
    assert decoder.decode_wire(b"\x00" * 22) is None


def test_adjacent_big_endian_signals_do_not_overlap(decoder):
    frame_both = decoder.encode("BatteryCellTemp", {"CellTempMin": 10.0, "CellTempMax": 90.0})
    decoded = decoder.decode(0x202, frame_both)
    assert decoded.signals["CellTempMin"] == pytest.approx(10.0, abs=0.1)
    assert decoded.signals["CellTempMax"] == pytest.approx(90.0, abs=0.1)

    # Encoding only the first big endian signal must leave the second field's
    # bytes untouched at zero, which proves the two do not share any bits.
    frame_min_only = decoder.encode("BatteryCellTemp", {"CellTempMin": 10.0})
    assert frame_min_only[2] == 0x00
    assert frame_min_only[3] == 0x00
