"""In memory index over a DBC file for fast signal and message lookup."""

from __future__ import annotations

from pathlib import Path

from .dbc_parser import MessageDef, SignalDef, parse_dbc


class CANDatabase:
    """Signal lookup keyed by CAN id with a reverse lookup by signal name.

    Both indexes are built once at construction so repeated queries stay cheap.
    """

    def __init__(self, dbc_path: str | Path) -> None:
        self._dbc = parse_dbc(dbc_path)
        self._by_id: dict[int, MessageDef] = {}
        self._by_signal: dict[str, tuple[MessageDef, SignalDef]] = {}
        for message in self._dbc.messages:
            self._by_id[message.frame_id] = message
            for sig in message.signals:
                self._by_signal[sig.name] = (message, sig)

    @property
    def messages(self) -> tuple[MessageDef, ...]:
        """Every message in the database in file order."""
        return self._dbc.messages

    def message(self, frame_id: int) -> MessageDef | None:
        """Return the message with this CAN id or None."""
        return self._by_id.get(frame_id)

    def signal(self, name: str) -> tuple[MessageDef, SignalDef] | None:
        """Return the message and signal for a signal name or None."""
        return self._by_signal.get(name)

    def signal_names(self) -> list[str]:
        """Return every known signal name in message and definition order."""
        names: list[str] = []
        for message in self._dbc.messages:
            for sig in message.signals:
                names.append(sig.name)
        return names

    def signal_metadata(self, name: str) -> dict:
        """Return descriptive fields for a signal.

        Raises KeyError when the signal name is unknown so callers get a clear
        failure rather than a silently empty record.
        """
        message, sig = self._by_signal[name]
        return {
            "unit": sig.unit,
            "min": sig.minimum,
            "max": sig.maximum,
            "comment": sig.comment,
            "values": dict(sig.values),
            "frame_id": message.frame_id,
            "message": message.name,
        }
