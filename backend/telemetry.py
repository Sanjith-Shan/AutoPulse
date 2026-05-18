"""Live telemetry state. Latest values plus a bounded rolling history.

THREADING INVARIANT. Every method here runs on the single asyncio event loop
that owns both the ingest task and the HTTP handlers. There is no lock because
there is no second thread. If a future change moves ingest onto a worker thread
this class must gain a lock first. Do not add a thread without revisiting this.
"""

from __future__ import annotations

import math
import time
from collections import deque
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from decoder import CANDatabase, DecodedFrame


# Publish rate per CAN id taken from the message inventory in CONTRACT.md. The
# history buffer length is sized from this so 300 seconds of a 100 Hz signal
# does not silently truncate.
_MESSAGE_RATES_HZ: dict[int, float] = {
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
}

_DEFAULT_RATE_HZ = 100.0

# Frames are counted over this wall clock window before the rate estimate is
# refreshed. Half a second is long enough to smooth burst arrival and short enough
# that the health endpoint reacts to a stalled ingest within a poll or two.
_RATE_WINDOW_S = 0.5


class TelemetryState:
    """Holds the newest sample and a time bounded history for every signal."""

    def __init__(self, database: CANDatabase, history_seconds: int) -> None:
        self._history_seconds = float(history_seconds)
        # Latest physical value and its timestamp in seconds per signal.
        self._latest: dict[str, tuple[float, float]] = {}
        self._series: dict[str, deque[tuple[float, float]]] = {}
        self._signal_rate: dict[str, float] = {}

        for message in database.messages:
            rate = _MESSAGE_RATES_HZ.get(message.frame_id, _DEFAULT_RATE_HZ)
            # A little headroom above the exact sample count absorbs jitter in
            # arrival timing so eviction stays driven by timestamp not capacity.
            maxlen = int(math.ceil(self._history_seconds * rate)) + 16
            for sig in message.signals:
                self._signal_rate[sig.name] = rate
                self._series[sig.name] = deque(maxlen=maxlen)

        # Exponentially weighted decoded frame rate for the health endpoint.
        self._frame_rate_hz = 0.0
        self._last_frame_ts_s: float | None = None
        self._window_frames = 0
        self._window_start_s = time.monotonic()

    def update(self, decoded: DecodedFrame) -> None:
        """Fold one decoded frame into the latest values and history."""
        t_s = decoded.timestamp_us / 1_000_000.0
        self._update_frame_rate(t_s)

        for name, value in decoded.signals.items():
            self._latest[name] = (t_s, value)
            series = self._series.get(name)
            if series is None:
                # A signal outside the DBC map still gets tracked, sized to the
                # default rate, so nothing decoded is ever dropped on the floor.
                rate = _DEFAULT_RATE_HZ
                self._signal_rate[name] = rate
                series = deque(maxlen=int(math.ceil(self._history_seconds * rate)) + 16)
                self._series[name] = series
            series.append((t_s, value))
            self._evict(series, t_s)

    def _evict(self, series: deque[tuple[float, float]], now_s: float) -> None:
        """Drop samples older than the history window from the left."""
        cutoff = now_s - self._history_seconds
        while series and series[0][0] < cutoff:
            series.popleft()

    def _update_frame_rate(self, t_s: float) -> None:
        """Track a smoothed frame arrival rate by counting frames per wall clock window."""
        self._last_frame_ts_s = t_s
        self._window_frames += 1

        # The rate is deliberately measured against a monotonic wall clock rather than
        # against the frame timestamps. Two reasons. Frames carry simulated time, so a
        # session replayed at ten times speed would report its original rate instead of
        # the rate the backend is actually sustaining. And every ECU advances its own
        # scheduler in floating point, so two units publishing on the same tick can stamp
        # timestamps a microsecond apart. Inverting that gap yields a nonsense megahertz
        # reading, and frames sharing a tick yield a gap of zero.
        now = time.monotonic()
        window = now - self._window_start_s
        if window < _RATE_WINDOW_S:
            return

        instant = self._window_frames / window
        if self._frame_rate_hz == 0.0:
            self._frame_rate_hz = instant
        else:
            self._frame_rate_hz = 0.7 * self._frame_rate_hz + 0.3 * instant
        self._window_frames = 0
        self._window_start_s = now

    def snapshot(self) -> dict[str, float]:
        """Return the latest value of every signal seen so far."""
        return {name: value for name, (_, value) in self._latest.items()}

    def latest(self, signal: str) -> tuple[float, float] | None:
        """Return (timestamp_s, value) for a signal or None if never seen."""
        return self._latest.get(signal)

    def history(self, signal: str, seconds: float) -> list[tuple[float, float]]:
        """Return (timestamp_s, value) samples within the last seconds."""
        series = self._series.get(signal)
        if not series:
            return []
        newest_t = series[-1][0]
        cutoff = newest_t - seconds

        # Walk backward from the newest sample and stop at the cutoff. The series is
        # ordered by time, so scanning the whole buffer to find a short window is wasted
        # work. A 100 Hz signal holds 30000 samples over the 300 second history, and the
        # rate detector asks for the last 3 seconds of it on every frame. Filtering the
        # full deque made that a thirty thousand element scan a hundred times a second.
        out: list[tuple[float, float]] = []
        for sample in reversed(series):
            if sample[0] < cutoff:
                break
            out.append(sample)
        out.reverse()
        return out

    def frame_rate_hz(self) -> float:
        """Return the exponentially weighted decoded frame rate."""
        return self._frame_rate_hz

    def signal_names(self) -> list[str]:
        """Return every signal name known to the state."""
        return list(self._series.keys())
