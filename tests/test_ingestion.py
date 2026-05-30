"""Properties of the record assembler and the UDP datagram handler.

Splitting a record stream at arbitrary byte boundaries is the classic bug in this
kind of code, so the assembler is driven with awkward chunk sizes and a trailing
partial record. The UDP handler is driven with a datagram that is not a whole
number of records.
"""

from __future__ import annotations

import struct

from backend.ingestion import WIRE_FRAME_SIZE, _RecordAssembler, _UdpProtocol

_WIRE = struct.Struct("<IB8sQ")


def _record(can_id: int, payload: bytes, ts_us: int) -> bytes:
    """Pack one 21 byte wire record with a full eight byte payload."""
    return _WIRE.pack(can_id, 8, payload, ts_us)


def _expected(can_id: int, payload: bytes, ts_us: int):
    return (can_id, payload, ts_us)


def _sample_records(count: int):
    records = []
    expected = []
    for i in range(count):
        can_id = 0x100 + i
        payload = bytes((i + j) & 0xFF for j in range(8))
        ts = 1000 * (i + 1)
        records.append(_record(can_id, payload, ts))
        expected.append(_expected(can_id, payload, ts))
    return records, expected


class _FakeQueue:
    """Captures put_nowait items so the UDP handler needs no event loop."""

    def __init__(self) -> None:
        self.items = []

    def put_nowait(self, item) -> None:
        self.items.append(item)


def test_records_survive_reassembly_across_awkward_chunk_sizes():
    records, expected = _sample_records(12)
    stream = b"".join(records)

    assembler = _RecordAssembler()
    got = []
    offset = 0
    for size in _cycle_sizes(len(stream)):
        chunk = stream[offset : offset + size]
        offset += size
        got.extend(assembler.feed(chunk))
        if offset >= len(stream):
            break

    assert got == expected
    assert len(got) == len(expected)


def _cycle_sizes(total: int):
    """Yield chunk sizes cycling through 1, 7, 20, 21, and 64 bytes."""
    sizes = [1, 7, 20, 21, 64]
    i = 0
    produced = 0
    while produced < total:
        size = sizes[i % len(sizes)]
        i += 1
        produced += size
        yield size


def test_trailing_partial_record_is_retained_until_completed():
    records, expected = _sample_records(2)
    stream = b"".join(records)

    assembler = _RecordAssembler()
    # Deliver the first whole record plus ten bytes of the second.
    first_out = assembler.feed(stream[: WIRE_FRAME_SIZE + 10])
    assert first_out == [expected[0]]

    # The remaining eleven bytes complete the second record.
    second_out = assembler.feed(stream[WIRE_FRAME_SIZE + 10 :])
    assert second_out == [expected[1]]


def test_udp_datagram_that_is_not_a_multiple_of_21_is_rejected_without_raising():
    records, expected = _sample_records(2)
    # Two whole records followed by five stray bytes.
    datagram = b"".join(records) + b"\x01\x02\x03\x04\x05"

    queue = _FakeQueue()
    protocol = _UdpProtocol(queue)
    protocol.datagram_received(datagram, ("127.0.0.1", 9000))
    assert queue.items == expected

    # A datagram shorter than one record yields nothing and does not raise.
    short_queue = _FakeQueue()
    _UdpProtocol(short_queue).datagram_received(b"\x00" * 10, ("127.0.0.1", 9000))
    assert short_queue.items == []
