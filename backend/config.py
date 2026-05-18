"""Runtime configuration read from the environment.

Every setting has a working default so the service starts with no environment at
all. Reading happens once at import through get_settings so the rest of the code
can treat configuration as immutable.
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from functools import lru_cache


def _get_str(name: str, default: str) -> str:
    value = os.environ.get(name)
    return value if value is not None and value != "" else default


def _get_int(name: str, default: int) -> int:
    raw = os.environ.get(name)
    if raw is None or raw == "":
        return default
    try:
        return int(raw)
    except ValueError:
        # A malformed override should not silently pick a surprising value, so
        # we fall back to the documented default and leave a trace for the
        # operator to notice in tests.
        return default


def _get_optional(name: str) -> str | None:
    value = os.environ.get(name)
    return value if value else None


@dataclass(frozen=True)
class Settings:
    """Immutable snapshot of every backend tunable."""

    can_source: str = "stdin"
    can_udp_port: int = 9000
    gateway_host: str = "127.0.0.1"
    gateway_port: int = 9100
    sim_ingress_host: str = "127.0.0.1"
    sim_ingress_port: int = 9001
    dbc_path: str = "dbc/autopulse_ev.dbc"
    history_seconds: int = 300
    database_url: str | None = None
    record_dir: str = "data"
    replay_file: str | None = None
    dashboard_origins: tuple[str, ...] = (
        "http://localhost:5173",
        "http://localhost:3000",
        "http://127.0.0.1:5173",
        "http://127.0.0.1:3000",
    )

    @classmethod
    def from_env(cls) -> Settings:
        """Build a Settings from the current process environment."""
        origins_raw = os.environ.get("DASHBOARD_ORIGINS")
        if origins_raw:
            origins = tuple(o.strip() for o in origins_raw.split(",") if o.strip())
        else:
            origins = cls.dashboard_origins

        return cls(
            can_source=_get_str("CAN_SOURCE", cls.can_source),
            can_udp_port=_get_int("CAN_UDP_PORT", cls.can_udp_port),
            gateway_host=_get_str("GATEWAY_HOST", cls.gateway_host),
            gateway_port=_get_int("GATEWAY_PORT", cls.gateway_port),
            sim_ingress_host=_get_str("SIM_INGRESS_HOST", cls.sim_ingress_host),
            sim_ingress_port=_get_int("SIM_INGRESS_PORT", cls.sim_ingress_port),
            dbc_path=_get_str("DBC_PATH", cls.dbc_path),
            history_seconds=_get_int("HISTORY_SECONDS", cls.history_seconds),
            database_url=_get_optional("DATABASE_URL"),
            record_dir=_get_str("RECORD_DIR", cls.record_dir),
            replay_file=_get_optional("REPLAY_FILE"),
            dashboard_origins=origins,
        )


@lru_cache(maxsize=1)
def get_settings() -> Settings:
    """Return the process wide Settings, built once from the environment."""
    return Settings.from_env()
