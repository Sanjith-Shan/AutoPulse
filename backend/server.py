"""FastAPI application for AutoPulse.

The lifespan starts a single ingest task that reads frames, decodes them, feeds
the telemetry state and anomaly engine, and hands results to a broadcaster. A
separate 20 Hz task pushes batched telemetry to every WebSocket client.
"""

from __future__ import annotations

import asyncio
import logging
import sys
import time
from collections import deque
from collections.abc import AsyncIterator
from contextlib import asynccontextmanager
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import PlainTextResponse

from decoder import CANDatabase, DecodedFrame, FrameDecoder

from .anomaly import AnomalyEngine
from .config import Settings, get_settings
from .ingestion import frames
from .models import (
    Anomaly,
    DidResponse,
    HistoryPoint,
    HistoryResponse,
    MessageMeta,
    RecordRequest,
    ReplayRequest,
    SessionRequest,
    SignalMeta,
    VehicleStatus,
)
from .recorder import Recorder
from .storage import Storage
from .telemetry import TelemetryState
from .uds_client import NegativeResponse, UdsClient, UdsTimeout

logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")
logger = logging.getLogger("autopulse.server")

_WS_BATCH_HZ = 20.0
_WS_BATCH_INTERVAL_S = 1.0 / _WS_BATCH_HZ
_FRAMES_PER_BATCH_CAP = 100


class Broadcaster:
    """Accumulates telemetry between flushes.

    Batching matters. A raw stream can run past two hundred and fifty frames a
    second. Sending one WebSocket message per frame to every client would melt a
    browser. Collapsing a window into one message at 20 Hz keeps the stream
    smooth while still feeling live.
    """

    def __init__(self) -> None:
        self._changed: dict[str, float] = {}
        self._frames: deque[dict[str, Any]] = deque(maxlen=_FRAMES_PER_BATCH_CAP)
        self._anomalies: list[dict[str, Any]] = []
        self._last_t: float = 0.0

    @property
    def last_t(self) -> float:
        """Timestamp in seconds of the most recent frame folded in."""
        return self._last_t

    def add(self, decoded: DecodedFrame, anomalies: list[Anomaly]) -> None:
        self._last_t = decoded.timestamp_us / 1_000_000.0
        self._changed.update(decoded.signals)
        self._frames.append(
            {
                "id": decoded.frame_id,
                "dlc": len(decoded.raw),
                "data": decoded.raw.hex(),
                "t": self._last_t,
                "name": decoded.name,
                "signals": decoded.signals,
            }
        )
        for anomaly in anomalies:
            self._anomalies.append(anomaly.model_dump(mode="json"))

    def drain(self) -> dict[str, Any] | None:
        """Return a telemetry envelope and reset, or None when nothing changed."""
        if not self._changed and not self._frames and not self._anomalies:
            return None
        envelope = {
            "type": "telemetry",
            "t": self._last_t,
            "signals": self._changed,
            "frames": list(self._frames),
            "anomalies": self._anomalies,
        }
        self._changed = {}
        self._frames = deque(maxlen=_FRAMES_PER_BATCH_CAP)
        self._anomalies = []
        return envelope


class ConnectionManager:
    """Tracks WebSocket clients and broadcasts without head of line blocking."""

    def __init__(self) -> None:
        self._clients: set[WebSocket] = set()

    @property
    def count(self) -> int:
        return len(self._clients)

    async def connect(self, ws: WebSocket, hello: dict[str, Any]) -> None:
        await ws.accept()
        self._clients.add(ws)
        await ws.send_json(hello)

    def disconnect(self, ws: WebSocket) -> None:
        self._clients.discard(ws)

    async def broadcast(self, message: dict[str, Any]) -> None:
        if not self._clients:
            return
        dead: list[WebSocket] = []

        async def _send(ws: WebSocket) -> None:
            try:
                # A per client timeout means one stuck socket cannot hold up the
                # others. A client that cannot keep up is dropped, not waited on.
                await asyncio.wait_for(ws.send_json(message), timeout=1.0)
            except Exception as exc:  # noqa: BLE001
                logger.debug("dropping ws client. %s", exc)
                dead.append(ws)

        await asyncio.gather(*(_send(ws) for ws in list(self._clients)))
        for ws in dead:
            self._clients.discard(ws)


@dataclass
class AppState:
    """Everything the request handlers and the ingest task share."""

    cfg: Settings
    decoder: FrameDecoder
    database: CANDatabase
    state: TelemetryState
    engine: AnomalyEngine
    recorder: Recorder
    storage: Storage
    uds: UdsClient
    manager: ConnectionManager
    broadcaster: Broadcaster
    started_at: float
    frames_decoded: int = 0
    anomalies_total: int = 0
    ingest_task: asyncio.Task[None] | None = None
    flush_task: asyncio.Task[None] | None = None
    replay_tasks: list[Any] = field(default_factory=list)


def _build_state(cfg: Settings) -> AppState:
    decoder = FrameDecoder(cfg.dbc_path)
    database = CANDatabase(cfg.dbc_path)
    return AppState(
        cfg=cfg,
        decoder=decoder,
        database=database,
        state=TelemetryState(database, cfg.history_seconds),
        engine=AnomalyEngine(database),
        recorder=Recorder(cfg.record_dir, cfg.dbc_path),
        storage=Storage(cfg),
        uds=UdsClient(cfg),
        manager=ConnectionManager(),
        broadcaster=Broadcaster(),
        started_at=time.time(),
    )


async def _ingest_loop(ap: AppState) -> None:
    """Read frames forever, decode, detect, record, and buffer for the WS."""
    async for can_id, data, ts_us in frames(ap.cfg):
        try:
            # Diagnostic responses ride the telemetry stream. Offer every frame
            # to the UDS client, which keeps only the ones on the response id.
            ap.uds.feed(can_id, data)
            ap.recorder.write(can_id, data, ts_us)

            decoded = ap.decoder.decode(can_id, data, ts_us)
            if decoded is None:
                continue
            ap.frames_decoded += 1
            ap.state.update(decoded)
            anomalies = ap.engine.evaluate(ap.state, decoded)
            ap.anomalies_total += len(anomalies)
            ap.storage.record(decoded, anomalies)
            ap.broadcaster.add(decoded, anomalies)
        except Exception:  # noqa: BLE001
            # One malformed frame must never take down ingest. Log and carry on.
            logger.exception("error handling frame id 0x%X", can_id)


async def _flush_loop(ap: AppState) -> None:
    """Push a batched telemetry envelope to all clients at 20 Hz."""
    while True:
        await asyncio.sleep(_WS_BATCH_INTERVAL_S)
        envelope = ap.broadcaster.drain()
        if envelope is not None:
            await ap.manager.broadcast(envelope)


@asynccontextmanager
async def lifespan(app: FastAPI) -> AsyncIterator[None]:
    cfg = get_settings()
    ap = _build_state(cfg)
    app.state.ap = ap
    await ap.storage.start()
    ap.ingest_task = asyncio.create_task(_ingest_loop(ap))
    ap.flush_task = asyncio.create_task(_flush_loop(ap))
    logger.info("backend started. source %s", cfg.can_source)
    try:
        yield
    finally:
        for task in (ap.ingest_task, ap.flush_task):
            if task is not None:
                task.cancel()
                try:
                    await task
                except asyncio.CancelledError:
                    pass
        ap.recorder.stop()
        ap.uds.close()
        await ap.storage.stop()
        logger.info("backend stopped")


app = FastAPI(title="AutoPulse backend", version="1.0.0", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=list(get_settings().dashboard_origins),
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)


def _ap() -> AppState:
    return app.state.ap


def _hello_payload(ap: AppState) -> dict[str, Any]:
    return {
        "type": "hello",
        "signals": [s.model_dump(mode="json") for s in _signal_meta(ap)],
        "messages": [m.model_dump(mode="json") for m in _message_meta(ap)],
    }


def _signal_meta(ap: AppState) -> list[SignalMeta]:
    out: list[SignalMeta] = []
    for name in ap.database.signal_names():
        meta = ap.database.signal_metadata(name)
        out.append(
            SignalMeta(
                name=name,
                unit=meta["unit"],
                min=meta["min"],
                max=meta["max"],
                comment=meta["comment"],
                values=meta["values"],
                frame_id=meta["frame_id"],
                message=meta["message"],
            )
        )
    return out


def _message_meta(ap: AppState) -> list[MessageMeta]:
    return [
        MessageMeta(
            id=m.frame_id,
            name=m.name,
            dlc=m.dlc,
            sender=m.sender,
            signals=[s.name for s in m.signals],
            comment=m.comment,
        )
        for m in ap.database.messages
    ]


@app.get("/api/status", response_model=VehicleStatus)
async def get_status() -> VehicleStatus:
    ap = _ap()
    latest = ap.broadcaster.last_t
    return VehicleStatus(
        t=latest,
        frame_rate_hz=ap.state.frame_rate_hz(),
        signals=ap.state.snapshot(),
    )


@app.get("/api/signals", response_model=list[SignalMeta])
async def get_signals() -> list[SignalMeta]:
    return _signal_meta(_ap())


@app.get("/api/history/{signal}", response_model=HistoryResponse)
async def get_history(signal: str, seconds: float = 60.0) -> HistoryResponse:
    ap = _ap()
    if ap.database.signal(signal) is None:
        raise HTTPException(status_code=404, detail=f"unknown signal {signal}")
    unit = ap.database.signal_metadata(signal)["unit"]
    points = [HistoryPoint(t=t, value=v) for t, v in ap.state.history(signal, seconds)]
    return HistoryResponse(signal=signal, unit=unit, seconds=seconds, points=points)


@app.get("/api/anomalies", response_model=list[Anomaly])
async def get_anomalies() -> list[Anomaly]:
    return _ap().engine.recent()


@app.get("/api/messages", response_model=list[MessageMeta])
async def get_messages() -> list[MessageMeta]:
    return _message_meta(_ap())


@app.get("/api/health")
async def get_health() -> dict[str, Any]:
    ap = _ap()
    return {
        "frame_rate_hz": round(ap.state.frame_rate_hz(), 2),
        "uptime_s": round(time.time() - ap.started_at, 1),
        "ws_clients": ap.manager.count,
        "source": ap.cfg.can_source,
        "frames_decoded": ap.frames_decoded,
    }


@app.get("/metrics")
async def get_metrics() -> PlainTextResponse:
    ap = _ap()
    lines = [
        "# HELP frames_decoded_total Total CAN frames decoded since start.",
        "# TYPE frames_decoded_total counter",
        f"frames_decoded_total {ap.frames_decoded}",
        "# HELP ws_clients Current number of connected WebSocket clients.",
        "# TYPE ws_clients gauge",
        f"ws_clients {ap.manager.count}",
        "# HELP anomalies_total Total anomalies raised since start.",
        "# TYPE anomalies_total counter",
        f"anomalies_total {ap.anomalies_total}",
    ]
    return PlainTextResponse("\n".join(lines) + "\n")


@app.websocket("/ws/telemetry")
async def ws_telemetry(ws: WebSocket) -> None:
    ap = _ap()
    await ap.manager.connect(ws, _hello_payload(ap))
    try:
        while True:
            # The client is not required to send anything. This receive keeps the
            # socket open and unblocks the moment the browser disconnects.
            await ws.receive_text()
    except WebSocketDisconnect:
        ap.manager.disconnect(ws)
    except Exception:  # noqa: BLE001
        ap.manager.disconnect(ws)


@app.post("/api/record/start")
async def record_start(body: RecordRequest) -> dict[str, Any]:
    ap = _ap()
    try:
        path = ap.recorder.start(body.name)
    except Exception as exc:  # noqa: BLE001
        raise HTTPException(status_code=409, detail=str(exc)) from exc
    return {"status": "recording", "path": str(path)}


@app.post("/api/record/stop")
async def record_stop() -> dict[str, Any]:
    ap = _ap()
    path = ap.recorder.stop()
    return {"status": "stopped", "path": None if path is None else str(path)}


@app.post("/api/replay")
async def replay(body: ReplayRequest) -> dict[str, Any]:
    ap = _ap()
    session = Path(ap.cfg.record_dir) / f"{body.name}.apr"
    if not session.exists():
        raise HTTPException(status_code=404, detail=f"no session named {body.name}")
    script = Path(__file__).resolve().parent.parent / "scripts" / "replay.py"
    proc = await asyncio.create_subprocess_exec(
        sys.executable,
        str(script),
        str(session),
        "--speed",
        str(body.speed),
        "--host",
        "127.0.0.1",
        "--port",
        str(ap.cfg.can_udp_port),
    )
    ap.replay_tasks.append(proc)
    return {"status": "replaying", "session": str(session), "speed": body.speed}


def _diag_error(exc: Exception) -> HTTPException:
    if isinstance(exc, NegativeResponse):
        return HTTPException(
            status_code=409,
            detail={"nrc": exc.nrc, "nrc_name": exc.nrc_name, "detail": str(exc)},
        )
    if isinstance(exc, UdsTimeout):
        return HTTPException(status_code=504, detail=str(exc))
    return HTTPException(status_code=500, detail=str(exc))


@app.get("/api/diag/dtcs")
async def diag_dtcs() -> list[dict[str, Any]]:
    ap = _ap()
    try:
        dtcs = await ap.uds.read_dtcs()
    except (NegativeResponse, UdsTimeout) as exc:
        raise _diag_error(exc) from exc
    return [d.model_dump(mode="json") for d in dtcs]


@app.post("/api/diag/dtcs/clear")
async def diag_clear() -> dict[str, Any]:
    ap = _ap()
    try:
        await ap.uds.clear_dtcs()
    except (NegativeResponse, UdsTimeout) as exc:
        raise _diag_error(exc) from exc
    return {"status": "cleared"}


@app.get("/api/diag/did/{did_hex}", response_model=DidResponse)
async def diag_did(did_hex: str) -> DidResponse:
    ap = _ap()
    try:
        did = int(did_hex, 16)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=f"bad DID {did_hex}") from exc
    try:
        data = await ap.uds.read_did(did)
    except (NegativeResponse, UdsTimeout) as exc:
        raise _diag_error(exc) from exc
    try:
        ascii_text: str | None = data.decode("ascii")
        if ascii_text is not None and not ascii_text.isprintable():
            ascii_text = None
    except UnicodeDecodeError:
        ascii_text = None
    return DidResponse(
        did=did,
        did_hex=f"0x{did:04X}",
        data=data.hex(),
        length=len(data),
        ascii=ascii_text,
    )


@app.post("/api/diag/session")
async def diag_session(body: SessionRequest) -> dict[str, Any]:
    ap = _ap()
    try:
        await ap.uds.session(body.session)
    except (NegativeResponse, UdsTimeout) as exc:
        raise _diag_error(exc) from exc
    return {"status": "ok", "session": body.session}


def main() -> None:
    """Run the app under uvicorn. Only used when launched directly."""
    import uvicorn

    uvicorn.run("backend.server:app", host="0.0.0.0", port=8000, reload=False)


if __name__ == "__main__":
    main()
