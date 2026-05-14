"""Shared fixtures for the AutoPulse Python test suites.

Every path is resolved relative to the repository root so the tests run from any
working directory. The repository root is also placed on sys.path so the decoder
and backend packages import cleanly under a bare pytest invocation.
"""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

# Repository root is one level above this tests directory.
_ROOT = Path(__file__).resolve().parents[1]
if str(_ROOT) not in sys.path:
    sys.path.insert(0, str(_ROOT))


@pytest.fixture(scope="session")
def repo_root() -> Path:
    """Absolute path to the repository root."""
    return _ROOT


@pytest.fixture(scope="session")
def dbc_path(repo_root: Path) -> Path:
    """Absolute path to the authoritative DBC file."""
    path = repo_root / "dbc" / "autopulse_ev.dbc"
    assert path.exists(), f"DBC file missing at {path}"
    return path


@pytest.fixture(scope="session")
def dbc(dbc_path: Path):
    """The parsed DBC file, shared across a whole test session."""
    from decoder import parse_dbc

    return parse_dbc(dbc_path)


@pytest.fixture(scope="session")
def decoder(dbc_path: Path):
    """A FrameDecoder bound to the authoritative DBC."""
    from decoder import FrameDecoder

    return FrameDecoder(dbc_path)


@pytest.fixture(scope="session")
def database(dbc_path: Path):
    """A CANDatabase index bound to the authoritative DBC."""
    from decoder import CANDatabase

    return CANDatabase(dbc_path)
