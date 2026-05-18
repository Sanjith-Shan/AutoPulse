"""Pydantic v2 models for the HTTP and WebSocket surface.

These shapes are the contract the dashboard and any other client code against.
Field names match the wire envelope described in CONTRACT.md.
"""

from __future__ import annotations

from enum import Enum

from pydantic import BaseModel, Field


class Severity(str, Enum):
    """Alert severity ordered from informational to critical."""

    INFO = "INFO"
    WARNING = "WARNING"
    CRITICAL = "CRITICAL"


class AnomalyKind(str, Enum):
    """Which detector raised an anomaly."""

    THRESHOLD = "threshold"
    RATE_OF_CHANGE = "rate"
    ZSCORE = "zscore"


class SignalMeta(BaseModel):
    """Descriptive metadata for one decoded signal."""

    name: str
    unit: str = ""
    min: float | None = None
    max: float | None = None
    comment: str = ""
    values: dict[int, str] = Field(default_factory=dict)
    frame_id: int
    message: str


class MessageMeta(BaseModel):
    """One CAN message from the DBC inventory."""

    id: int
    name: str
    dlc: int
    sender: str
    signals: list[str] = Field(default_factory=list)
    comment: str = ""


class RawFrame(BaseModel):
    """A single decoded CAN frame as carried inside a telemetry batch."""

    id: int
    dlc: int
    data: str
    t: float
    name: str
    signals: dict[str, float] = Field(default_factory=dict)


class Anomaly(BaseModel):
    """A detected fault condition with a stable dedup identity."""

    id: str
    kind: AnomalyKind
    severity: Severity
    signal: str
    value: float
    threshold: float | None = None
    description: str
    ts: float


class VehicleStatus(BaseModel):
    """The latest value of every known signal at one instant."""

    t: float
    frame_rate_hz: float = 0.0
    signals: dict[str, float] = Field(default_factory=dict)


class HistoryPoint(BaseModel):
    """One timestamped sample of a single signal."""

    t: float
    value: float


class HistoryResponse(BaseModel):
    """A window of samples for one signal."""

    signal: str
    unit: str = ""
    seconds: float
    points: list[HistoryPoint] = Field(default_factory=list)


class Dtc(BaseModel):
    """A diagnostic trouble code read back over UDS."""

    code: str
    raw: int
    status: int
    description: str = ""
    test_failed: bool = False
    confirmed: bool = False
    test_failed_since_clear: bool = False


class DidResponse(BaseModel):
    """The raw payload of a ReadDataByIdentifier response."""

    did: int
    did_hex: str
    data: str
    length: int
    ascii: str | None = None


class SessionRequest(BaseModel):
    """Body for POST /api/diag/session."""

    session: int


class RecordRequest(BaseModel):
    """Body for POST /api/record/start."""

    name: str


class ReplayRequest(BaseModel):
    """Body for POST /api/replay."""

    name: str
    speed: float = 1.0
