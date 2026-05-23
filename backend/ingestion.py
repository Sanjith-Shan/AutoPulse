"""CAN frame ingestion from several transports.

Every source is normalised to an async iterator of (can_id, data, ts_us). The
hard part is the byte stream sources. A TCP or stdin stream splits records at
arbitrary boundaries, so a reassembly buffer emits only whole 21 byte records.
Getting that buffering right is the single most common bug in this kind of code.
"""

from __future__ import annotations

import asyncio
import logging
import struct
import sys
from collections.abc import AsyncIterator

from .config import Settings

logger = logging.getLogger("autopulse.ingestion")

WIRE_FRAME_SIZE = 21
_WIRE_STRUCT = struct.Struct("<IB8sQ")
assert _WIRE_STRUCT.size == WIRE_FRAME_SIZE, "wire record must be 21 bytes"


def _unpack(record: bytes) -> tuple[int, bytes, int]:
    """Turn one 21 byte record into (can_id, data, ts_us)."""
    can_id, dlc, payload, ts_us = _WIRE_STRUCT.unpack(record)
    return can_id, payload[:dlc], ts_us


class _RecordAssembler:
    """Accumulates a byte stream and hands back complete 21 byte records.

    A stream read can end in the middle of a record. Leftover bytes stay in the
    buffer until the rest of the record arrives, so no record is ever split.
    """

    def __init__(self) -> None:
        self._buffer = bytearray()

    def feed(self, chunk: bytes) -> list[tuple[int, bytes, int]]:
        self._buffer.extend(chunk)
        out: list[tuple[int, bytes, int]] = []
        while len(self._buffer) >= WIRE_FRAME_SIZE:
            record = bytes(self._buffer[:WIRE_FRAME_SIZE])
            del self._buffer[:WIRE_FRAME_SIZE]
            out.append(_unpack(record))
        return out


async def frames(cfg: Settings) -> AsyncIterator[tuple[int, bytes, int]]:
    """Yield (can_id, data, ts_us) tuples from the configured source."""
    source = cfg.can_source
    if source == "stdin":
        async for item in _stdin_frames():
            yield item
    elif source == "udp":
        async for item in _udp_frames(cfg):
            yield item
    elif source == "gateway":
        async for item in _gateway_frames(cfg):
            yield item
    elif source == "file":
        async for item in _file_frames(cfg):
            yield item
    else:
        raise ValueError(f"unknown CAN_SOURCE {source!r}")


async def _stdin_frames() -> AsyncIterator[tuple[int, bytes, int]]:
    """Read a raw record stream from standard input in a worker thread.

    The blocking read runs off the event loop so the reader thread never stalls
    the HTTP handlers.
    """
    loop = asyncio.get_running_loop()
    assembler = _RecordAssembler()
    stream = sys.stdin.buffer
    while True:
        chunk = await loop.run_in_executor(None, stream.read, 4096)
        if not chunk:
            # End of input. The producer closed the pipe.
            break
        for item in assembler.feed(chunk):
            yield item


class _UdpProtocol(asyncio.DatagramProtocol):
    """Pushes every datagram's records onto a queue for the iterator."""

    def __init__(self, queue: asyncio.Queue[tuple[int, bytes, int]]) -> None:
        self._queue = queue

    def datagram_received(self, data: bytes, addr: object) -> None:
        # Each datagram is a whole number of records by contract. Any trailing
        # partial bytes are ignored rather than corrupting the next datagram.
        offset = 0
        while offset + WIRE_FRAME_SIZE <= len(data):
            record = data[offset : offset + WIRE_FRAME_SIZE]
            offset += WIRE_FRAME_SIZE
            self._queue.put_nowait(_unpack(record))

    def error_received(self, exc: Exception) -> None:
        logger.warning("udp error received. %s", exc)


async def _udp_frames(cfg: Settings) -> AsyncIterator[tuple[int, bytes, int]]:
    """Listen for datagrams of packed records on the configured UDP port."""
    loop = asyncio.get_running_loop()
    queue: asyncio.Queue[tuple[int, bytes, int]] = asyncio.Queue()
    transport, _ = await loop.create_datagram_endpoint(
        lambda: _UdpProtocol(queue),
        local_addr=("0.0.0.0", cfg.can_udp_port),
    )
    logger.info("udp ingest listening on port %d", cfg.can_udp_port)
    try:
        while True:
            item = await queue.get()
            yield item
    finally:
        transport.close()


async def _gateway_frames(cfg: Settings) -> AsyncIterator[tuple[int, bytes, int]]:
    """Read a record stream from the gateway, reconnecting with backoff.

    The gateway can restart under the backend. An exponential backoff keeps the
    reconnect loop from hammering a socket that is not ready yet.
    """
    backoff = 0.5
    max_backoff = 10.0
    while True:
        try:
            reader, writer = await asyncio.open_connection(cfg.gateway_host, cfg.gateway_port)
        except OSError as exc:
            logger.warning("gateway connect failed. %s. retrying in %.1fs", exc, backoff)
            await asyncio.sleep(backoff)
            backoff = min(backoff * 2.0, max_backoff)
            continue

        logger.info("gateway connected at %s:%d", cfg.gateway_host, cfg.gateway_port)
        backoff = 0.5
        assembler = _RecordAssembler()
        try:
            while True:
                chunk = await reader.read(4096)
                if not chunk:
                    logger.warning("gateway closed the connection. reconnecting")
                    break
                for item in assembler.feed(chunk):
                    yield item
        except OSError as exc:
            logger.warning("gateway read error. %s. reconnecting", exc)
        finally:
            writer.close()
            try:
                await writer.wait_closed()
            except OSError:
                # The socket is already gone. Nothing left to wait on.
                pass
        await asyncio.sleep(backoff)


async def _file_frames(cfg: Settings) -> AsyncIterator[tuple[int, bytes, int]]:
    """Replay a recorded session honouring the original inter frame timing."""
    from .recorder import read_session

    if not cfg.replay_file:
        raise ValueError("CAN_SOURCE=file requires REPLAY_FILE to be set")

    speed = 1.0
    prev_ts_us: int | None = None
    for can_id, data, ts_us in read_session(cfg.replay_file):
        if prev_ts_us is not None:
            gap_s = (ts_us - prev_ts_us) / 1_000_000.0 / speed
            if gap_s > 0.0:
                await asyncio.sleep(gap_s)
        prev_ts_us = ts_us
        yield can_id, data, ts_us
