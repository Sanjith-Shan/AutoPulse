"""Tester side of the diagnostic link. ISO-TP plus UDS over UDP.

Requests go out as 21 byte wire frames to the simulator ingress with CAN id
0x7E0. Responses arrive on the normal telemetry stream with CAN id 0x7E8 and are
handed to this client through feed. Multi frame responses are reassembled, and a
FlowControl clear to send is returned as soon as a FirstFrame appears.
"""

from __future__ import annotations

import asyncio
import logging
import socket
import struct
from typing import TYPE_CHECKING

from .models import Dtc

if TYPE_CHECKING:
    from .config import Settings

logger = logging.getLogger("autopulse.uds")

_WIRE_STRUCT = struct.Struct("<IB8sQ")

REQUEST_CAN_ID = 0x7E0
RESPONSE_CAN_ID = 0x7E8

_TIMEOUT_S = 2.0

# NRC codes mapped to their human names for a readable error.
_NRC_NAMES: dict[int, str] = {
    0x11: "serviceNotSupported",
    0x12: "subFunctionNotSupported",
    0x22: "conditionsNotCorrect",
    0x31: "requestOutOfRange",
}

# Descriptions for the trouble codes the simulator can set. Anything else reads
# back with an empty description rather than a wrong guess.
_DTC_DESCRIPTIONS: dict[int, str] = {
    0x0C1500: "Motor over-temperature",
    0x0A0B00: "Battery isolation fault",
    0x0C5400: "Drive motor over-current",
    0x0A8000: "Replace hybrid battery pack",
    0x0C7300: "Inverter over-temperature",
}


class NegativeResponse(Exception):
    """Raised when the ECU answers 0x7F with a negative response code."""

    def __init__(self, sid: int, nrc: int) -> None:
        self.sid = sid
        self.nrc = nrc
        self.nrc_name = _NRC_NAMES.get(nrc, "unknown")
        super().__init__(
            f"negative response to service 0x{sid:02X}. nrc 0x{nrc:02X} {self.nrc_name}"
        )


class UdsTimeout(Exception):
    """Raised when no complete response arrives within the timeout."""


def format_dtc(code: int) -> str:
    """Return the SAE J2012 string for a three byte DTC.

    The top two bits of the first byte pick the category letter. The rest of the
    first two bytes become the four character code. Computed, not looked up.
    """
    b0 = (code >> 16) & 0xFF
    b1 = (code >> 8) & 0xFF
    letter = "PCBU"[(b0 >> 6) & 0x3]
    return f"{letter}{(b0 >> 4) & 0x3}{b0 & 0xF:X}{(b1 >> 4) & 0xF:X}{b1 & 0xF:X}"


def _pad8(data: bytes) -> bytes:
    if len(data) >= 8:
        return bytes(data[:8])
    return bytes(data) + b"\x00" * (8 - len(data))


class UdsClient:
    """Drives UDS services against the simulator over the diagnostic link."""

    def __init__(self, cfg: Settings) -> None:
        self._host = cfg.sim_ingress_host
        self._port = cfg.sim_ingress_port
        self._inbox: asyncio.Queue[bytes] = asyncio.Queue()
        self._socket: socket.socket | None = None
        # A single lock serialises request response exchanges so two callers
        # cannot interleave frames on the shared diagnostic link.
        self._lock = asyncio.Lock()

    def feed(self, can_id: int, data: bytes) -> None:
        """Offer a raw frame from the telemetry stream to the client.

        Only diagnostic responses on the response id are kept. Everything else
        is ignored so this can be called for every frame the backend ingests.
        """
        if can_id == RESPONSE_CAN_ID:
            self._inbox.put_nowait(bytes(data))

    def _ensure_socket(self) -> socket.socket:
        if self._socket is None:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setblocking(False)
            self._socket = sock
        return self._socket

    def _send_frame(self, data: bytes) -> None:
        """Send one 8 byte ISO-TP frame as a wire record to the ingress."""
        record = _WIRE_STRUCT.pack(REQUEST_CAN_ID, 8, _pad8(data), 0)
        self._ensure_socket().sendto(record, (self._host, self._port))

    def _drain(self) -> None:
        """Discard stale frames left over from a previous exchange."""
        while not self._inbox.empty():
            try:
                self._inbox.get_nowait()
            except asyncio.QueueEmpty:
                break

    async def _recv_full(self) -> bytes:
        """Reassemble a complete UDS payload from ISO-TP frames.

        On a FirstFrame a FlowControl clear to send goes back before the
        ConsecutiveFrames are collected.
        """
        loop = asyncio.get_running_loop()
        deadline = loop.time() + _TIMEOUT_S

        first = await self._next_frame(deadline)
        pci = first[0] >> 4

        if pci == 0x0:
            length = first[0] & 0x0F
            return bytes(first[1 : 1 + length])

        if pci == 0x1:
            length = ((first[0] & 0x0F) << 8) | first[1]
            # A FirstFrame may not declare more than the 12 bit length field can hold.
            # A larger value is a malformed or hostile frame and reassembling against it
            # would loop reading frames that never complete the message.
            if length > 0x0FFF:
                raise NegativeResponse(0, 0x13)
            payload = bytearray(first[2:8])
            # Tell the sender to keep going with no block limit and no separation
            # time. Without this clear to send the ECU stops after the first frame.
            self._send_frame(bytes([0x30, 0x00, 0x00]))
            # ConsecutiveFrames are numbered 1 through 15 wrapping back to 0. The count
            # is what lets a receiver notice a dropped or reordered frame. Accepting a
            # frame whose number is not the one expected would splice unrelated bytes
            # into the payload, so a mismatch aborts the whole reassembly.
            expected_seq = 1
            while len(payload) < length:
                frame = await self._next_frame(deadline)
                if (frame[0] >> 4) != 0x2:
                    # A stray non consecutive frame in the middle is not part of
                    # this message. Skip it and keep waiting for the sequence.
                    continue
                if (frame[0] & 0x0F) != expected_seq:
                    raise NegativeResponse(0, 0x13)
                payload.extend(frame[1:8])
                expected_seq = (expected_seq + 1) & 0x0F
            return bytes(payload[:length])

        raise UdsTimeout(f"unexpected ISO-TP PCI 0x{first[0]:02X}")

    async def _next_frame(self, deadline: float) -> bytes:
        loop = asyncio.get_running_loop()
        remaining = deadline - loop.time()
        if remaining <= 0.0:
            raise UdsTimeout("no diagnostic response within 2 seconds")
        try:
            return await asyncio.wait_for(self._inbox.get(), timeout=remaining)
        except asyncio.TimeoutError as exc:
            raise UdsTimeout("no diagnostic response within 2 seconds") from exc

    async def _request(self, payload: bytes) -> bytes:
        """Send a single frame request and return the assembled response."""
        if len(payload) > 7:
            raise ValueError("multi frame requests are not implemented")
        async with self._lock:
            self._drain()
            self._send_frame(bytes([len(payload)]) + payload)
            resp = await self._recv_full()
        if resp and resp[0] == 0x7F:
            # Layout is 0x7F <requested sid> <nrc>.
            req_sid = resp[1] if len(resp) > 1 else 0
            nrc = resp[2] if len(resp) > 2 else 0
            raise NegativeResponse(req_sid, nrc)
        return resp

    async def read_dtcs(self, mask: int = 0xFF) -> list[Dtc]:
        """Service 0x19 subfunction 0x02 reportDTCByStatusMask."""
        resp = await self._request(bytes([0x19, 0x02, mask & 0xFF]))
        # resp is 0x59 0x02 <availabilityMask> then four byte records.
        body = resp[3:]
        dtcs: list[Dtc] = []
        count = len(body) - (len(body) % 4)
        for i in range(0, count, 4):
            b0, b1, b2, status = body[i], body[i + 1], body[i + 2], body[i + 3]
            code_int = (b0 << 16) | (b1 << 8) | b2
            dtcs.append(
                Dtc(
                    code=format_dtc(code_int),
                    raw=code_int,
                    status=status,
                    description=_DTC_DESCRIPTIONS.get(code_int, ""),
                    test_failed=bool(status & 0x01),
                    confirmed=bool(status & 0x08),
                    test_failed_since_clear=bool(status & 0x20),
                )
            )
        return dtcs

    async def clear_dtcs(self) -> None:
        """Service 0x14 ClearDiagnosticInformation for group 0xFFFFFF."""
        await self._request(bytes([0x14, 0xFF, 0xFF, 0xFF]))

    async def read_did(self, did: int) -> bytes:
        """Service 0x22 ReadDataByIdentifier. Returns the raw data bytes."""
        resp = await self._request(bytes([0x22, (did >> 8) & 0xFF, did & 0xFF]))
        # resp is 0x62 <did hi> <did lo> then the data record.
        return bytes(resp[3:])

    async def session(self, sub: int) -> None:
        """Service 0x10 DiagnosticSessionControl."""
        await self._request(bytes([0x10, sub & 0xFF]))

    async def tester_present(self) -> None:
        """Service 0x3E TesterPresent."""
        await self._request(bytes([0x3E, 0x00]))

    def close(self) -> None:
        """Release the UDP socket."""
        if self._socket is not None:
            self._socket.close()
            self._socket = None
