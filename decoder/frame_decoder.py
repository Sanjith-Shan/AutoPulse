"""Bit level CAN signal codec and a frame decoder built on it.

The bit extraction here is a direct port of simulator/include/signal.hpp. Both
sides must agree bit for bit or a value encoded by the simulator would decode to
something else in Python. Keeping the two implementations line aligned is the
whole point of this module.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from pathlib import Path

from .dbc_parser import ByteOrder, MessageDef, SignalDef, parse_dbc

# Wire record layout from the interface contract. can_id, dlc, eight payload
# bytes, then a microsecond timestamp, packed little endian with no padding.
WIRE_FRAME_SIZE = 21
WIRE_STRUCT = struct.Struct("<IB8sQ")
assert WIRE_STRUCT.size == WIRE_FRAME_SIZE, "wire record must be 21 bytes"


def _msb_index(dbc_bit: int) -> int:
    """Map a DBC bit position to a most significant bit first linear index.

    DBC numbers bits as byte times eight plus the bit inside the byte, where bit
    zero is the least significant. Motorola signals step downward inside a byte
    and then continue at the most significant bit of the next byte. Re indexing
    so consecutive indices follow that walk turns an awkward traversal into a
    plain loop. Byte zero bit seven maps to zero, byte zero bit zero maps to
    seven, byte one bit seven maps to eight.
    """
    byte = dbc_bit // 8
    bit_in_byte = dbc_bit % 8
    return byte * 8 + (7 - bit_in_byte)


def _max_raw(bit_length: int) -> int:
    """Largest unsigned value that fits in bit_length bits."""
    if bit_length >= 64:
        return (1 << 64) - 1
    return (1 << bit_length) - 1


def _pad(data: bytes) -> bytes:
    """Right pad a payload with zeros to a full eight bytes.

    The C++ side always works on a fixed eight byte array. Padding keeps the
    Python indexing identical for shorter frames.
    """
    if len(data) >= 8:
        return bytes(data[:8])
    return bytes(data) + b"\x00" * (8 - len(data))


def extract_raw(data: bytes, sig: SignalDef) -> int:
    """Pull bit_length bits out of the payload and return them zero extended."""
    payload = _pad(data)
    raw = 0
    if sig.byte_order == ByteOrder.LITTLE_ENDIAN:
        for i in range(sig.bit_length):
            pos = sig.start_bit + i
            if pos >= 64:
                break
            bit = (payload[pos // 8] >> (pos % 8)) & 1
            raw |= bit << i
    else:
        start = _msb_index(sig.start_bit)
        for i in range(sig.bit_length):
            m = start + i
            if m >= 64:
                break
            byte = m // 8
            bit_in_byte = 7 - (m % 8)
            bit = (payload[byte] >> bit_in_byte) & 1
            # The most significant bit of the value arrives first.
            raw = (raw << 1) | bit
    return raw


def insert_raw(data: bytearray, sig: SignalDef, raw: int) -> None:
    """Write bit_length bits of raw into the payload, leaving other bits alone."""
    # Confine raw to its field so a negative or oversized value cannot spill.
    raw &= _max_raw(sig.bit_length)
    if sig.byte_order == ByteOrder.LITTLE_ENDIAN:
        for i in range(sig.bit_length):
            pos = sig.start_bit + i
            if pos >= 64:
                break
            mask = 1 << (pos % 8)
            if (raw >> i) & 1:
                data[pos // 8] |= mask
            else:
                data[pos // 8] &= ~mask & 0xFF
    else:
        start = _msb_index(sig.start_bit)
        for i in range(sig.bit_length):
            m = start + i
            if m >= 64:
                break
            byte = m // 8
            bit_in_byte = 7 - (m % 8)
            # Bit i counted from the value's most significant bit.
            bit = (raw >> (sig.bit_length - 1 - i)) & 1
            mask = 1 << bit_in_byte
            if bit:
                data[byte] |= mask
            else:
                data[byte] &= ~mask & 0xFF


def _sign_extend(raw: int, bit_length: int) -> int:
    """Interpret a two's complement field as a signed integer."""
    if bit_length == 0 or bit_length >= 64:
        return raw
    sign_bit = 1 << (bit_length - 1)
    if raw & sign_bit:
        return raw - (1 << bit_length)
    return raw


def _round_half_away(value: float) -> float:
    """Round half away from zero the way C++ std::round does.

    Python's built in round uses banker's rounding, which would disagree with
    the simulator on exact halves. Splitting on sign reproduces the C++ result.
    """
    if value >= 0.0:
        return math.floor(value + 0.5)
    return math.ceil(value - 0.5)


def decode_signal(data: bytes, sig: SignalDef) -> float:
    """Decode one signal from a payload into its physical value."""
    raw = extract_raw(data, sig)
    scaled = _sign_extend(raw, sig.bit_length) if sig.is_signed else raw
    return scaled * sig.factor + sig.offset


def encode_signal(data: bytearray, sig: SignalDef, physical: float) -> None:
    """Encode a physical value into one signal field of the payload.

    The raw value is clamped to the field's encodable range before it is
    written. Real ECUs saturate rather than wrap, because a wrapped field would
    read as a wildly wrong value downstream.
    """
    if sig.is_signed:
        lo = -float(1 << (sig.bit_length - 1))
        hi = float((1 << (sig.bit_length - 1)) - 1)
    else:
        lo = 0.0
        hi = float(_max_raw(sig.bit_length))

    raw_f = _round_half_away((physical - sig.offset) / sig.factor)
    raw_f = min(max(raw_f, lo), hi)

    if sig.is_signed:
        raw = int(raw_f) & _max_raw(sig.bit_length)
    else:
        raw = int(raw_f)
    insert_raw(data, sig, raw)


@dataclass(frozen=True)
class DecodedFrame:
    """A CAN frame with every known signal already decoded."""

    frame_id: int
    name: str
    timestamp_us: int
    raw: bytes
    signals: dict[str, float]


class FrameDecoder:
    """Decodes and encodes CAN frames against a loaded DBC file."""

    def __init__(self, dbc_path: str | Path) -> None:
        self._dbc = parse_dbc(dbc_path)
        self._by_id: dict[int, MessageDef] = {m.frame_id: m for m in self._dbc.messages}
        self._by_name: dict[str, MessageDef] = {m.name: m for m in self._dbc.messages}

    def decode(self, frame_id: int, data: bytes, timestamp_us: int = 0) -> DecodedFrame | None:
        """Decode a raw payload for frame_id, or return None if the id is unknown."""
        message = self._by_id.get(frame_id)
        if message is None:
            return None
        signals = {sig.name: decode_signal(data, sig) for sig in message.signals}
        return DecodedFrame(
            frame_id=frame_id,
            name=message.name,
            timestamp_us=timestamp_us,
            raw=bytes(data),
            signals=signals,
        )

    def decode_wire(self, record: bytes) -> DecodedFrame | None:
        """Parse a 21 byte wire record and decode it.

        Returns None when the record is the wrong length or carries an unknown
        CAN id.
        """
        if len(record) != WIRE_FRAME_SIZE:
            return None
        can_id, dlc, payload, timestamp_us = WIRE_STRUCT.unpack(record)
        return self.decode(can_id, payload[:dlc], timestamp_us)

    def encode(self, message_name: str, values: dict[str, float]) -> bytes:
        """Encode named signals into an eight byte payload.

        Any signal not present in values stays zero. An unknown message name
        raises KeyError. Unknown signal names are ignored.
        """
        message = self._by_name[message_name]
        data = bytearray(8)
        for sig in message.signals:
            if sig.name in values:
                encode_signal(data, sig, values[sig.name])
        return bytes(data)

    def label(self, message_name: str, signal_name: str, value: float) -> str | None:
        """Return the VAL_ enumeration label for a raw value if one exists."""
        message = self._by_name.get(message_name)
        if message is None:
            return None
        sig = message.signal_by_name(signal_name)
        if sig is None:
            return None
        return sig.values.get(int(value))
