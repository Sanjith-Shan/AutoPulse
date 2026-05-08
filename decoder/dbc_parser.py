"""Parser for the subset of the DBC format that AutoPulse relies on.

Only the constructs the project actually emits are decoded. Everything else is
skipped so an unfamiliar line can never abort a parse. The goal is a faithful,
dependency free reader that mirrors the layout the simulator writes.
"""

from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path


class ByteOrder(Enum):
    """Bit ordering of a signal inside its payload.

    LITTLE_ENDIAN is Intel ordering, written as @1 in a DBC file, where the
    start bit is the least significant bit. BIG_ENDIAN is Motorola ordering,
    written as @0, where the start bit is the most significant bit.
    """

    LITTLE_ENDIAN = 1
    BIG_ENDIAN = 0


class DBCParseError(ValueError):
    """Raised when a BO_ or SG_ line is structurally malformed.

    The offending source line number is carried so callers can point a user at
    the exact place the file went wrong.
    """

    def __init__(self, message: str, line_number: int) -> None:
        self.line_number = line_number
        super().__init__(f"line {line_number}. {message}")


@dataclass(frozen=True)
class SignalDef:
    """One signal packed into a message payload, described as a DBC file does."""

    name: str
    start_bit: int
    bit_length: int
    byte_order: ByteOrder
    is_signed: bool
    factor: float
    offset: float
    minimum: float
    maximum: float
    unit: str
    receivers: tuple[str, ...]
    comment: str = ""
    values: Mapping[int, str] = field(default_factory=dict)


@dataclass(frozen=True)
class MessageDef:
    """One CAN message and the signals it carries."""

    frame_id: int
    name: str
    dlc: int
    sender: str
    signals: tuple[SignalDef, ...]
    comment: str = ""

    def signal_by_name(self, name: str) -> SignalDef | None:
        """Return the contained signal with this name or None."""
        for sig in self.signals:
            if sig.name == name:
                return sig
        return None


@dataclass(frozen=True)
class DBCFile:
    """A parsed DBC file plus lookup helpers."""

    messages: tuple[MessageDef, ...]
    nodes: tuple[str, ...] = ()
    comment: str = ""

    def message_by_id(self, frame_id: int) -> MessageDef | None:
        """Return the message with this numeric CAN id or None."""
        for msg in self.messages:
            if msg.frame_id == frame_id:
                return msg
        return None

    def message_by_name(self, name: str) -> MessageDef | None:
        """Return the message with this name or None."""
        for msg in self.messages:
            if msg.name == name:
                return msg
        return None


# A message header such as `BO_ 256 MotorStatus: 8 MotorController`.
_BO_RE = re.compile(r"^BO_\s+(\d+)\s+([A-Za-z_][\w]*)\s*:\s*(\d+)\s+(\S+)\s*$")

# A signal line. The optional group after the name absorbs a multiplexer token
# so a multiplexed DBC still parses even though AutoPulse does not use one.
_SG_RE = re.compile(
    r"^SG_\s+([A-Za-z_][\w]*)\s*(?:[Mm]\d*)?\s*:\s*"
    r"(\d+)\|(\d+)@([01])([+-])\s*"
    r"\(\s*([^,]+?)\s*,\s*([^)]+?)\s*\)\s*"
    r"\[\s*([^|]*?)\s*\|\s*([^\]]*?)\s*\]\s*"
    r'"([^"]*)"\s*(.*)$'
)

_BU_RE = re.compile(r"^BU_\s*:\s*(.*)$")

_CM_FILE_RE = re.compile(r'^CM_\s+"(.*)"\s*;?\s*$', re.DOTALL)
_CM_BO_RE = re.compile(r'^CM_\s+BO_\s+(\d+)\s+"(.*)"\s*;?\s*$', re.DOTALL)
_CM_SG_RE = re.compile(r'^CM_\s+SG_\s+(\d+)\s+([A-Za-z_][\w]*)\s+"(.*)"\s*;?\s*$', re.DOTALL)

_VAL_RE = re.compile(r"^VAL_\s+(\d+)\s+([A-Za-z_][\w]*)\s+(.*?);\s*$", re.DOTALL)
_VAL_PAIR_RE = re.compile(r'(-?\d+)\s+"([^"]*)"')


@dataclass
class _MsgBuilder:
    """Mutable staging record used while a frozen MessageDef is assembled."""

    frame_id: int
    name: str
    dlc: int
    sender: str
    signals: list[SignalDef] = field(default_factory=list)
    comment: str = ""


def _split_receivers(raw: str) -> tuple[str, ...]:
    """Turn a trailing receiver clause into a tuple of node names.

    A lone Vector__XXX placeholder or an empty clause yields no receivers.
    """
    raw = raw.strip()
    if not raw or raw == "Vector__XXX":
        return ()
    parts = [p.strip() for p in raw.split(",")]
    return tuple(p for p in parts if p and p != "Vector__XXX")


def parse_dbc(path: str | Path) -> DBCFile:
    """Read a DBC file at path and return a DBCFile.

    Lines that are blank or belong to unsupported constructs are ignored. A
    structurally broken BO_ or SG_ line raises DBCParseError carrying its line
    number.
    """
    text = Path(path).read_text(encoding="utf-8")
    # Normalise CRLF and lone CR so line handling stays uniform.
    lines = text.replace("\r\n", "\n").replace("\r", "\n").split("\n")

    builders: list[_MsgBuilder] = []
    by_id: dict[int, _MsgBuilder] = {}
    nodes: tuple[str, ...] = ()
    file_comment = ""
    # Comments and value tables can appear after every message, so they are
    # collected first and applied once the messages exist.
    sig_comments: dict[tuple[int, str], str] = {}
    bo_comments: dict[int, str] = {}
    sig_values: dict[tuple[int, str], dict[int, str]] = {}

    current: _MsgBuilder | None = None

    for index, raw_line in enumerate(lines, start=1):
        line = raw_line.rstrip()
        stripped = line.strip()
        if not stripped:
            current = None
            continue

        if stripped.startswith("BO_ "):
            match = _BO_RE.match(stripped)
            if not match:
                raise DBCParseError(f"malformed BO_ message header. {stripped!r}", index)
            frame_id = int(match.group(1))
            builder = _MsgBuilder(
                frame_id=frame_id,
                name=match.group(2),
                dlc=int(match.group(3)),
                sender=match.group(4),
            )
            builders.append(builder)
            by_id[frame_id] = builder
            current = builder
            continue

        if stripped.startswith("SG_ "):
            match = _SG_RE.match(stripped)
            if not match:
                raise DBCParseError(f"malformed SG_ signal line. {stripped!r}", index)
            if current is None:
                raise DBCParseError("SG_ signal has no preceding BO_ message", index)
            signal = SignalDef(
                name=match.group(1),
                start_bit=int(match.group(2)),
                bit_length=int(match.group(3)),
                byte_order=ByteOrder(int(match.group(4))),
                is_signed=match.group(5) == "-",
                factor=float(match.group(6)),
                offset=float(match.group(7)),
                minimum=float(match.group(8)),
                maximum=float(match.group(9)),
                unit=match.group(10),
                receivers=_split_receivers(match.group(11)),
            )
            current.signals.append(signal)
            continue

        # Anything past this point is not part of a message body.
        current = None

        if stripped.startswith("BU_"):
            match = _BU_RE.match(stripped)
            if match:
                nodes = tuple(n for n in match.group(1).split() if n)
            continue

        if stripped.startswith("CM_"):
            sg_match = _CM_SG_RE.match(stripped)
            if sg_match:
                key = (int(sg_match.group(1)), sg_match.group(2))
                sig_comments[key] = sg_match.group(3)
                continue
            bo_match = _CM_BO_RE.match(stripped)
            if bo_match:
                bo_comments[int(bo_match.group(1))] = bo_match.group(2)
                continue
            file_match = _CM_FILE_RE.match(stripped)
            if file_match:
                file_comment = file_match.group(1)
            continue

        if stripped.startswith("VAL_ "):
            match = _VAL_RE.match(stripped)
            if match:
                key = (int(match.group(1)), match.group(2))
                table: dict[int, str] = {}
                for value, label in _VAL_PAIR_RE.findall(match.group(3)):
                    table[int(value)] = label
                sig_values[key] = table
            continue

        # Every other construct (NS_, BS_, VERSION, BA_DEF_, and so on) is
        # intentionally skipped without complaint.

    messages: list[MessageDef] = []
    for builder in builders:
        finished_signals: list[SignalDef] = []
        for sig in builder.signals:
            key = (builder.frame_id, sig.name)
            comment = sig_comments.get(key, "")
            values = sig_values.get(key, {})
            if comment or values:
                sig = SignalDef(
                    name=sig.name,
                    start_bit=sig.start_bit,
                    bit_length=sig.bit_length,
                    byte_order=sig.byte_order,
                    is_signed=sig.is_signed,
                    factor=sig.factor,
                    offset=sig.offset,
                    minimum=sig.minimum,
                    maximum=sig.maximum,
                    unit=sig.unit,
                    receivers=sig.receivers,
                    comment=comment,
                    values=dict(values),
                )
            finished_signals.append(sig)
        messages.append(
            MessageDef(
                frame_id=builder.frame_id,
                name=builder.name,
                dlc=builder.dlc,
                sender=builder.sender,
                signals=tuple(finished_signals),
                comment=bo_comments.get(builder.frame_id, ""),
            )
        )

    return DBCFile(messages=tuple(messages), nodes=nodes, comment=file_comment)
