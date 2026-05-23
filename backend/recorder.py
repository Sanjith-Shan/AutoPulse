"""Session recording and playback of raw CAN records.

A session file is a small header followed by back to back 21 byte wire records.
The header carries a magic, a hash of the DBC in force, and the wall clock start
time so a replay can be tied back to the signal layout that produced it.
"""

from __future__ import annotations

import logging
import struct
import time
import zlib
from collections.abc import Iterator
from pathlib import Path
from typing import BinaryIO

logger = logging.getLogger("autopulse.recorder")

_MAGIC = b"APULSE01"
_HEADER_STRUCT = struct.Struct("<8sIQ")
_WIRE_STRUCT = struct.Struct("<IB8sQ")
WIRE_FRAME_SIZE = _WIRE_STRUCT.size
HEADER_SIZE = _HEADER_STRUCT.size


class RecorderError(RuntimeError):
    """Raised when a recording operation cannot proceed."""


def dbc_hash(dbc_path: str | Path) -> int:
    """Return a stable 32 bit hash of the DBC file contents."""
    try:
        data = Path(dbc_path).read_bytes()
    except OSError:
        # A missing DBC should not stop a recording from starting. Zero marks
        # the hash as unknown for anything reading the header later.
        return 0
    return zlib.crc32(data) & 0xFFFFFFFF


def _pad8(data: bytes) -> bytes:
    if len(data) >= 8:
        return bytes(data[:8])
    return bytes(data) + b"\x00" * (8 - len(data))


class Recorder:
    """Writes raw records to a session file between start and stop."""

    def __init__(self, record_dir: str | Path, dbc_path: str | Path) -> None:
        self._dir = Path(record_dir)
        self._dbc_path = dbc_path
        self._handle: BinaryIO | None = None
        self._path: Path | None = None
        self._count = 0

    @property
    def recording(self) -> bool:
        """True while a session file is open for writing."""
        return self._handle is not None

    @property
    def path(self) -> Path | None:
        """The path of the session being written or None."""
        return self._path

    @property
    def count(self) -> int:
        """Number of records written to the current session."""
        return self._count

    def start(self, name: str) -> Path:
        """Open data/<name>.apr and write the header."""
        if self.recording:
            raise RecorderError("a recording is already in progress")
        self._dir.mkdir(parents=True, exist_ok=True)
        safe = Path(name).name  # Strip any directory components from the name.
        path = self._dir / f"{safe}.apr"
        handle = path.open("wb")
        start_us = int(time.time() * 1_000_000)
        handle.write(_HEADER_STRUCT.pack(_MAGIC, dbc_hash(self._dbc_path), start_us))
        handle.flush()
        self._handle = handle
        self._path = path
        self._count = 0
        logger.info("recording started at %s", path)
        return path

    def write(self, can_id: int, data: bytes, ts_us: int) -> None:
        """Append one record. A no op when no recording is active."""
        if self._handle is None:
            return
        dlc = min(len(data), 8)
        record = _WIRE_STRUCT.pack(can_id, dlc, _pad8(data), ts_us)
        self._handle.write(record)
        self._count += 1

    def stop(self) -> Path | None:
        """Close the session file and return its path."""
        if self._handle is None:
            return None
        self._handle.flush()
        self._handle.close()
        path = self._path
        logger.info("recording stopped at %s after %d records", path, self._count)
        self._handle = None
        self._path = None
        return path


def read_session(path: str | Path) -> Iterator[tuple[int, bytes, int]]:
    """Yield (can_id, data, ts_us) for every record in a session file.

    The header is validated up front. A wrong magic raises rather than
    misreading unrelated bytes as records.
    """
    p = Path(path)
    with p.open("rb") as handle:
        header = handle.read(HEADER_SIZE)
        if len(header) != HEADER_SIZE:
            raise RecorderError(f"{p} is too short to hold a session header")
        magic, _hash, _start_us = _HEADER_STRUCT.unpack(header)
        if magic != _MAGIC:
            raise RecorderError(f"{p} is not an AutoPulse session file")
        while True:
            record = handle.read(WIRE_FRAME_SIZE)
            if len(record) < WIRE_FRAME_SIZE:
                # A trailing partial record is treated as end of session.
                break
            can_id, dlc, payload, ts_us = _WIRE_STRUCT.unpack(record)
            yield can_id, payload[:dlc], ts_us
