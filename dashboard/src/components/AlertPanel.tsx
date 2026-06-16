import { useMemo } from "react";
import type { Anomaly } from "../types";

interface AlertPanelProps {
  anomalies: Anomaly[];
  simTime: number;
}

const SEVERITY = {
  CRITICAL: { color: "#ef4444", bg: "rgba(239,68,68,0.12)" },
  WARNING: { color: "#f59e0b", bg: "rgba(245,158,11,0.12)" },
  INFO: { color: "#3b82f6", bg: "rgba(59,130,246,0.12)" },
} as const;

function relativeTime(simTime: number, ts: number): string {
  const d = Math.max(0, simTime - ts);
  if (d < 1) return "now";
  if (d < 60) return `${Math.floor(d)}s ago`;
  if (d < 3600) return `${Math.floor(d / 60)}m ago`;
  return `${Math.floor(d / 3600)}h ago`;
}

function SeverityIcon({ severity }: { severity: Anomaly["severity"] }) {
  const color = SEVERITY[severity].color;
  if (severity === "CRITICAL") {
    return (
      <svg width="16" height="16" viewBox="0 0 24 24" aria-hidden="true">
        <path
          d="M7.86 2h8.28L22 7.86v8.28L16.14 22H7.86L2 16.14V7.86L7.86 2z"
          fill="none"
          stroke={color}
          strokeWidth="2"
          strokeLinejoin="round"
        />
        <line x1="12" y1="7.5" x2="12" y2="13" stroke={color} strokeWidth="2" strokeLinecap="round" />
        <circle cx="12" cy="16.5" r="1.1" fill={color} />
      </svg>
    );
  }
  if (severity === "WARNING") {
    return (
      <svg width="16" height="16" viewBox="0 0 24 24" aria-hidden="true">
        <path
          d="M12 3l9.5 16.5H2.5L12 3z"
          fill="none"
          stroke={color}
          strokeWidth="2"
          strokeLinejoin="round"
        />
        <line x1="12" y1="9" x2="12" y2="14" stroke={color} strokeWidth="2" strokeLinecap="round" />
        <circle cx="12" cy="17" r="1.1" fill={color} />
      </svg>
    );
  }
  return (
    <svg width="16" height="16" viewBox="0 0 24 24" aria-hidden="true">
      <circle cx="12" cy="12" r="9.5" fill="none" stroke={color} strokeWidth="2" />
      <circle cx="12" cy="7.8" r="1.1" fill={color} />
      <line x1="12" y1="11" x2="12" y2="16.5" stroke={color} strokeWidth="2" strokeLinecap="round" />
    </svg>
  );
}

export default function AlertPanel({ anomalies, simTime }: AlertPanelProps) {
  // Collapse consecutive anomalies that share a signal and kind into one row
  // with a count. A stuck sensor otherwise floods the list with identical rows.
  const groups = useMemo(() => {
    const newestFirst = [...anomalies].reverse();
    const out: { rep: Anomaly; count: number }[] = [];
    for (const a of newestFirst) {
      const last = out[out.length - 1];
      if (last && last.rep.signal === a.signal && last.rep.kind === a.kind) {
        last.count += 1;
      } else {
        out.push({ rep: a, count: 1 });
      }
    }
    return out;
  }, [anomalies]);

  return (
    <div className="flex flex-col rounded-lg border border-hairline bg-panel p-4">
      <h2 className="mb-3 text-xs font-semibold uppercase tracking-wide text-muted">
        Alerts
      </h2>
      {groups.length === 0 ? (
        <p className="text-xs text-muted">No anomalies reported.</p>
      ) : (
        <ul className="flex max-h-[280px] flex-col gap-1.5 overflow-y-auto">
          {groups.map(({ rep, count }) => {
            const sev = SEVERITY[rep.severity];
            return (
              <li
                key={rep.id}
                className="flex items-start gap-2 rounded border border-hairline bg-base px-2.5 py-2"
                style={{ borderLeft: `3px solid ${sev.color}` }}
              >
                <span className="mt-0.5 shrink-0">
                  <SeverityIcon severity={rep.severity} />
                </span>
                <div className="min-w-0 flex-1">
                  <div className="flex items-center gap-2">
                    <span className="truncate text-sm font-medium text-ink">
                      {rep.signal}
                    </span>
                    {count > 1 && (
                      <span
                        className="num shrink-0 rounded-full px-1.5 text-[10px]"
                        style={{ backgroundColor: sev.bg, color: sev.color }}
                      >
                        x{count}
                      </span>
                    )}
                    <span
                      className="shrink-0 rounded px-1.5 py-0.5 text-[10px] uppercase"
                      style={{ backgroundColor: "#23262b", color: "#8b9199" }}
                    >
                      {rep.kind}
                    </span>
                    <span className="num ml-auto shrink-0 text-[10px] text-muted">
                      {relativeTime(simTime, rep.ts)}
                    </span>
                  </div>
                  <div className="num mt-0.5 text-[11px] text-muted">
                    value {rep.value.toFixed(2)}
                    {rep.threshold !== null
                      ? ` vs limit ${rep.threshold.toFixed(2)}`
                      : ""}
                  </div>
                  {rep.description && (
                    <div className="mt-0.5 truncate text-[11px] text-muted">
                      {rep.description}
                    </div>
                  )}
                </div>
              </li>
            );
          })}
        </ul>
      )}
    </div>
  );
}
