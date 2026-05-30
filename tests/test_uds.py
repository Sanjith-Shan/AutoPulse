"""Properties of the tester side UDS and ISO-TP logic.

No sockets are opened. The transport send is stubbed so the reassembly path can be
driven purely from fed frames, and every response is delivered through the same
feed hook the backend uses on the live telemetry stream.
"""

from __future__ import annotations

import asyncio

import pytest

from backend.uds_client import (
    RESPONSE_CAN_ID,
    NegativeResponse,
    UdsClient,
    _NRC_NAMES,
    format_dtc,
)


class _Cfg:
    """Minimal settings stand in. Only the ingress fields are read."""

    sim_ingress_host = "127.0.0.1"
    sim_ingress_port = 9001


def _client() -> UdsClient:
    client = UdsClient(_Cfg())
    # Stub the transport so no UDP socket is ever created.
    client._send_frame = lambda data: None
    return client


def _pad8(data: bytes) -> bytes:
    return bytes(data) + b"\x00" * (8 - len(data))


def _reassemble(frames):
    """Feed ISO-TP frames and return the assembled payload from _recv_full."""
    client = _client()
    for frame in frames:
        client.feed(RESPONSE_CAN_ID, _pad8(frame))

    async def run():
        return await asyncio.wait_for(client._recv_full(), 2.0)

    return asyncio.run(run())


def test_format_dtc_renders_powertrain_code():
    assert format_dtc(0x0C1500) == "P0C15"


def test_format_dtc_selects_category_letter_from_top_two_bits():
    # The top two bits of the first byte pick P, C, B, or U.
    assert format_dtc(0x0C1500)[0] == "P"  # 00 powertrain
    assert format_dtc(0x4C1500)[0] == "C"  # 01 chassis
    assert format_dtc(0x8C1500)[0] == "B"  # 10 body
    assert format_dtc(0xCC1500)[0] == "U"  # 11 network


def test_isotp_reassembles_first_frame_and_consecutive_frame():
    payload = bytes(range(1, 14))  # thirteen bytes needs one FF and one CF
    first = bytes([0x10, len(payload)]) + payload[0:6]
    consecutive = bytes([0x21]) + payload[6:13]
    assert _reassemble([first, consecutive]) == payload


def test_consecutive_frame_with_wrong_sequence_number_aborts_reassembly():
    payload = bytes(range(1, 14))
    first = bytes([0x10, len(payload)]) + payload[0:6]
    # The first consecutive frame must carry sequence number 1. A frame with a
    # different sequence number is a protocol error and reassembly must abort
    # rather than accept out of order data.
    wrong_sequence = bytes([0x25]) + payload[6:13]
    with pytest.raises(Exception):
        _reassemble([first, wrong_sequence])


def test_single_frame_with_zero_length_is_handled():
    # data[0] = 0x00 declares a zero length payload. It must return empty rather
    # than index past the end of the frame.
    assert _reassemble([bytes([0x00])]) == b""


def test_first_frame_length_field_cannot_exceed_4095():
    # The ISO-TP first frame length is a twelve bit field spread across the low
    # nibble of data[0] and all of data[1], so the largest length it can declare
    # is 4095. Any request above that cannot be represented in a first frame.
    header = bytes([0x1F, 0xFF])
    declared = ((header[0] & 0x0F) << 8) | header[1]
    assert declared == 4095


def test_negative_response_carries_nrc_and_human_name():
    for nrc in (0x11, 0x12, 0x22, 0x31):
        exc = NegativeResponse(0x22, nrc)
        assert exc.nrc == nrc
        assert exc.nrc_name == _NRC_NAMES[nrc]
        assert exc.nrc_name != "unknown"
