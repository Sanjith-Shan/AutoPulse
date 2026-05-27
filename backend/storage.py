"""Optional TimescaleDB persistence.

When DATABASE_URL is unset every method is a no op and the backend runs fully
without a database. When it is set, decoded samples and anomalies are batched and
flushed to a hypertable.

The write path is deliberately fire and forget. Ingest feeds a buffer and moves
on. A database stall or error must never slow or stop telemetry, which is the
actual product. A dropped row under a transient outage is an acceptable trade for
keeping the live stream flowing.
"""

from __future__ import annotations

import asyncio
import logging
from datetime import datetime, timezone
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from decoder import DecodedFrame

    from .config import Settings
    from .models import Anomaly

logger = logging.getLogger("autopulse.storage")

_FLUSH_INTERVAL_S = 1.0
_FLUSH_ROWS = 5000

_CREATE_SQL = (
    "CREATE TABLE IF NOT EXISTS telemetry "
    "(time TIMESTAMPTZ NOT NULL, signal TEXT NOT NULL, value DOUBLE PRECISION NOT NULL)",
    "SELECT create_hypertable('telemetry', 'time', if_not_exists => TRUE)",
    "CREATE TABLE IF NOT EXISTS anomalies "
    "(time TIMESTAMPTZ NOT NULL, id TEXT, kind TEXT, severity TEXT, "
    "signal TEXT, value DOUBLE PRECISION, threshold DOUBLE PRECISION, message TEXT)",
)


def _to_dt(ts_us: int) -> datetime:
    return datetime.fromtimestamp(ts_us / 1_000_000.0, tz=timezone.utc)


class Storage:
    """Batches telemetry and anomaly rows and flushes them to TimescaleDB."""

    def __init__(self, cfg: Settings) -> None:
        self._url = cfg.database_url
        self._pool: Any = None
        self._telemetry_rows: list[tuple[datetime, str, float]] = []
        self._anomaly_rows: list[tuple[Any, ...]] = []
        self._flush_task: asyncio.Task[None] | None = None
        self._stopping = False

    @property
    def enabled(self) -> bool:
        """True when a database is configured and the pool is live."""
        return self._pool is not None

    async def start(self) -> None:
        """Open the pool and create tables. A no op when no URL is set."""
        if not self._url:
            logger.info("storage disabled. no DATABASE_URL set")
            return
        try:
            import asyncpg
        except ImportError:
            logger.warning("asyncpg is not installed. storage stays disabled")
            return
        try:
            self._pool = await asyncpg.create_pool(self._url)
            async with self._pool.acquire() as conn:
                for statement in _CREATE_SQL:
                    try:
                        await conn.execute(statement)
                    except Exception as exc:  # noqa: BLE001
                        # A missing timescaledb extension leaves the plain tables
                        # usable, so a failed hypertable call is logged not fatal.
                        logger.warning("schema statement failed. %s", exc)
        except Exception as exc:  # noqa: BLE001
            logger.warning("storage init failed. running without persistence. %s", exc)
            self._pool = None
            return
        self._flush_task = asyncio.create_task(self._flush_loop())
        logger.info("storage enabled")

    def record(self, decoded: DecodedFrame, anomalies: list[Anomaly]) -> None:
        """Buffer a decoded frame's signals and any anomalies. Never blocks."""
        if self._pool is None:
            return
        when = _to_dt(decoded.timestamp_us)
        for name, value in decoded.signals.items():
            self._telemetry_rows.append((when, name, float(value)))
        for anomaly in anomalies:
            self._anomaly_rows.append(
                (
                    _to_dt(int(anomaly.ts * 1_000_000)),
                    anomaly.id,
                    anomaly.kind.value,
                    anomaly.severity.value,
                    anomaly.signal,
                    float(anomaly.value),
                    None if anomaly.threshold is None else float(anomaly.threshold),
                    anomaly.description,
                )
            )
        if len(self._telemetry_rows) >= _FLUSH_ROWS:
            # Kick a flush early when the buffer fills so a burst does not grow
            # memory without bound between the timed flushes.
            asyncio.create_task(self._flush())

    async def _flush_loop(self) -> None:
        while not self._stopping:
            await asyncio.sleep(_FLUSH_INTERVAL_S)
            await self._flush()

    async def _flush(self) -> None:
        if self._pool is None:
            return
        telemetry = self._telemetry_rows
        anomalies = self._anomaly_rows
        if not telemetry and not anomalies:
            return
        self._telemetry_rows = []
        self._anomaly_rows = []
        try:
            async with self._pool.acquire() as conn:
                if telemetry:
                    await conn.copy_records_to_table(
                        "telemetry", records=telemetry, columns=["time", "signal", "value"]
                    )
                if anomalies:
                    await conn.copy_records_to_table(
                        "anomalies",
                        records=anomalies,
                        columns=[
                            "time",
                            "id",
                            "kind",
                            "severity",
                            "signal",
                            "value",
                            "threshold",
                            "message",
                        ],
                    )
        except Exception as exc:  # noqa: BLE001
            # Drop this batch and keep serving. A database error must not reach
            # the ingest loop.
            dropped = len(telemetry) + len(anomalies)
            logger.warning("flush failed. dropped %d rows. %s", dropped, exc)

    async def stop(self) -> None:
        """Flush remaining rows and close the pool."""
        self._stopping = True
        if self._flush_task is not None:
            self._flush_task.cancel()
            try:
                await self._flush_task
            except asyncio.CancelledError:
                pass
        if self._pool is not None:
            await self._flush()
            await self._pool.close()
            self._pool = None
