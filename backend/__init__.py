"""AutoPulse backend package.

FastAPI service that ingests decoded CAN telemetry, detects anomalies, streams
live state over a WebSocket, and drives UDS diagnostics against the simulator.
"""

from __future__ import annotations

__all__ = ["__version__"]

__version__ = "1.0.0"
