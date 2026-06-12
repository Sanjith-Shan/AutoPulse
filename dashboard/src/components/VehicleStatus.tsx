import type { ConnectionStatus } from "../types";

interface VehicleStatusProps {
  speed: number;
  gear: number;
  soc: number;
  status: ConnectionStatus;
  scenario: string;
  recording: boolean;
  simTime: number;
}

// Gear order as it appears on a PRND selector. The index is the raw
// GearPosition value from the DBC (0 Park, 1 Reverse, 2 Neutral, 3 Drive).
const GEARS = [
  { value: 0, label: "P" },
  { value: 1, label: "R" },
  { value: 2, label: "N" },
  { value: 3, label: "D" },
];

function pad2(n: number): string {
  return Math.floor(n).toString().padStart(2, "0");
}

function formatClock(seconds: number): string {
  const s = Math.max(0, seconds);
  const hh = Math.floor(s / 3600);
  const mm = Math.floor((s % 3600) / 60);
  const ss = Math.floor(s % 60);
  return `${pad2(hh)}:${pad2(mm)}:${pad2(ss)}`;
}

function statusStyle(status: ConnectionStatus): {
  color: string;
  label: string;
} {
  switch (status) {
    case "open":
      return { color: "#22c55e", label: "Live" };
    case "connecting":
      return { color: "#f59e0b", label: "Connecting" };
    case "reconnecting":
      return { color: "#f59e0b", label: "Reconnecting" };
    case "closed":
      return { color: "#ef4444", label: "Offline" };
  }
}

export default function VehicleStatus({
  speed,
  gear,
  soc,
  status,
  scenario,
  recording,
  simTime,
}: VehicleStatusProps) {
  const conn = statusStyle(status);
  const activeGear = Math.round(gear);
  const socClamped = Math.max(0, Math.min(100, soc));

  return (
    <header className="flex flex-wrap items-center gap-x-8 gap-y-3 border-b border-hairline bg-panel px-5 py-3">
      <div className="flex items-baseline gap-2">
        <span className="num text-5xl font-semibold leading-none text-ink">
          {Math.round(speed)}
        </span>
        <span className="text-sm text-muted">km/h</span>
      </div>

      <div
        className="flex items-center gap-1"
        role="group"
        aria-label={`Gear ${GEARS[activeGear]?.label ?? "unknown"}`}
      >
        {GEARS.map((g) => {
          const isActive = g.value === activeGear;
          return (
            <span
              key={g.value}
              className={`num flex h-8 w-8 items-center justify-center rounded text-lg font-semibold ${
                isActive
                  ? "bg-info/20 text-info ring-1 ring-info"
                  : "text-muted"
              }`}
            >
              {g.label}
            </span>
          );
        })}
      </div>

      <div className="flex min-w-[160px] flex-col gap-1">
        <div className="flex items-baseline justify-between">
          <span className="text-xs uppercase tracking-wide text-muted">
            Charge
          </span>
          <span className="num text-sm text-ink">{socClamped.toFixed(1)} %</span>
        </div>
        <div
          className="h-1.5 w-full overflow-hidden rounded bg-hairline"
          role="img"
          aria-label={`State of charge ${socClamped.toFixed(0)} percent`}
        >
          <div
            className="h-full rounded"
            style={{
              width: `${socClamped}%`,
              backgroundColor:
                socClamped < 15
                  ? "#ef4444"
                  : socClamped < 30
                    ? "#f59e0b"
                    : "#22c55e",
            }}
          />
        </div>
      </div>

      <div className="ml-auto flex items-center gap-6">
        {recording && (
          <span className="flex items-center gap-1.5 text-xs text-critical">
            <span className="h-2 w-2 animate-pulse rounded-full bg-critical" />
            Recording
          </span>
        )}
        <div className="flex flex-col items-end">
          <span className="text-xs uppercase tracking-wide text-muted">
            Scenario
          </span>
          <span className="text-sm text-ink">{scenario || "none"}</span>
        </div>
        <div className="flex flex-col items-end">
          <span className="text-xs uppercase tracking-wide text-muted">
            Sim clock
          </span>
          <span className="num text-sm text-ink">{formatClock(simTime)}</span>
        </div>
        <div className="flex items-center gap-2">
          <span
            className="h-2.5 w-2.5 rounded-full"
            style={{
              backgroundColor: conn.color,
              boxShadow: `0 0 6px ${conn.color}`,
            }}
          />
          <span className="text-sm" style={{ color: conn.color }}>
            {conn.label}
          </span>
        </div>
      </div>
    </header>
  );
}
