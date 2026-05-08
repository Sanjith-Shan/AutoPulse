"""AutoPulse CAN decoder package.

Pure standard library tools for reading a DBC file and encoding or decoding CAN
frames whose bit layout matches the AutoPulse simulator.
"""

from __future__ import annotations

from .can_database import CANDatabase
from .dbc_parser import (
    ByteOrder,
    DBCFile,
    DBCParseError,
    MessageDef,
    SignalDef,
    parse_dbc,
)
from .frame_decoder import WIRE_FRAME_SIZE, DecodedFrame, FrameDecoder

__all__ = [
    "parse_dbc",
    "DBCFile",
    "MessageDef",
    "SignalDef",
    "ByteOrder",
    "DBCParseError",
    "FrameDecoder",
    "DecodedFrame",
    "CANDatabase",
    "WIRE_FRAME_SIZE",
]
