"""Replay a recorded AutoPulse session into the backend over UDP.

The session records are re packed into 21 byte wire frames and sent to the
backend UDP ingest port. Inter frame gaps from the original capture are honoured
and scaled by a speed multiplier so a two times replay plays back in half the
time.
"""

from __future__ import annotations

import argparse
import socket
import struct
import sys
import time
from pathlib import Path

# Allow running as a plain script from anywhere by making the project root
# importable for the recorder module.
_ROOT = Path(__file__).resolve().parent.parent
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))

from backend.recorder import read_session  # noqa: E402

_WIRE_STRUCT = struct.Struct("<IB8sQ")


def _pad8(data: bytes) -> bytes:
    if len(data) >= 8:
        return bytes(data[:8])
    return bytes(data) + b"\x00" * (8 - len(data))


def replay(path: str, host: str, port: int, speed: float) -> int:
    """Send every record in the session to host and port. Returns the count."""
    if speed <= 0.0:
        raise ValueError("speed must be positive")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sent = 0
    prev_ts_us: int | None = None
    wall_start = time.monotonic()
    first_ts_us: int | None = None
    try:
        for can_id, data, ts_us in read_session(path):
            if first_ts_us is None:
                first_ts_us = ts_us
            if prev_ts_us is not None:
                # Pace against the original capture clock rather than sleeping a
                # per frame delta so timing drift does not accumulate.
                target = (ts_us - first_ts_us) / 1_000_000.0 / speed
                now = time.monotonic() - wall_start
                gap = target - now
                if gap > 0.0:
                    time.sleep(gap)
            record = _WIRE_STRUCT.pack(can_id, min(len(data), 8), _pad8(data), ts_us)
            sock.sendto(record, (host, port))
            sent += 1
            prev_ts_us = ts_us
    finally:
        sock.close()
    return sent


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Replay an AutoPulse session over UDP.")
    parser.add_argument("session", help="Path to a .apr session file.")
    parser.add_argument("--host", default="127.0.0.1", help="Destination host.")
    parser.add_argument("--port", type=int, default=9000, help="Destination UDP port.")
    parser.add_argument("--speed", type=float, default=1.0, help="Playback speed multiplier.")
    args = parser.parse_args(argv)

    count = replay(args.session, args.host, args.port, args.speed)
    print(f"replayed {count} frames from {args.session} to {args.host}:{args.port} at {args.speed}x")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
