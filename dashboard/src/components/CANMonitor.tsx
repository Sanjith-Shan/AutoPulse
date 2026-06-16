import { useEffect, useMemo, useRef, useState } from "react";
import type { RawFrame } from "../types";

interface CANMonitorProps {
  frames: RawFrame[];
}

// Fixed row height lets us window the list by arithmetic instead of measuring
// every row. With 500 buffered frames only the ~40 on screen are ever in the
// DOM, so scrolling stays cheap without pulling in a virtual list library.
const ROW_H = 30;
const VIEWPORT_H = 360;
const OVERSCAN = 8;

function idHex(id: number): string {
  return id.toString(16).toUpperCase().padStart(3, "0");
}

function toBytes(data: string, dlc: number): { hex: string; used: boolean }[] {
  const clean = data.replace(/[^0-9a-fA-F]/g, "");
  const out: { hex: string; used: boolean }[] = [];
  for (let i = 0; i < 8; i += 1) {
    const byte = clean.slice(i * 2, i * 2 + 2);
    out.push({
      hex: (byte || "00").toUpperCase().padStart(2, "0"),
      used: i < dlc,
    });
  }
  return out;
}

function fmtSignal(v: number): string {
  if (Number.isInteger(v)) {
    return v.toString();
  }
  return v.toFixed(2);
}

export default function CANMonitor({ frames }: CANMonitorProps) {
  const [filter, setFilter] = useState("");
  const [scrollTop, setScrollTop] = useState(0);
  const [follow, setFollow] = useState(true);
  const containerRef = useRef<HTMLDivElement>(null);

  const filtered = useMemo(() => {
    const term = filter.trim().toLowerCase();
    if (!term) {
      return frames;
    }
    const hexTerm = term.replace(/^0x/, "");
    const looksHex = /^[0-9a-f]+$/.test(hexTerm);
    return frames.filter((f) => {
      const nameMatch = f.name.toLowerCase().includes(term);
      const idMatch = looksHex && idHex(f.id).toLowerCase().includes(hexTerm);
      return nameMatch || idMatch;
    });
  }, [frames, filter]);

  const total = filtered.length;
  const startIndex = Math.max(0, Math.floor(scrollTop / ROW_H) - OVERSCAN);
  const visibleCount = Math.ceil(VIEWPORT_H / ROW_H) + OVERSCAN * 2;
  const endIndex = Math.min(total, startIndex + visibleCount);
  const topPad = startIndex * ROW_H;
  const bottomPad = Math.max(0, (total - endIndex) * ROW_H);
  const rows = filtered.slice(startIndex, endIndex);

  // Keep the newest row pinned unless the user has scrolled up to inspect
  // history. Snapping the viewport out from under them would be hostile.
  useEffect(() => {
    if (follow && containerRef.current) {
      const el = containerRef.current;
      el.scrollTop = el.scrollHeight;
    }
  }, [total, follow]);

  const onScroll = (e: React.UIEvent<HTMLDivElement>) => {
    const el = e.currentTarget;
    setScrollTop(el.scrollTop);
    const nearBottom =
      el.scrollHeight - el.scrollTop - el.clientHeight < ROW_H * 1.5;
    setFollow(nearBottom);
  };

  const jumpToLatest = () => {
    setFollow(true);
    if (containerRef.current) {
      containerRef.current.scrollTop = containerRef.current.scrollHeight;
    }
  };

  return (
    <div className="rounded-lg border border-hairline bg-panel p-4">
      <div className="mb-3 flex items-center justify-between gap-3">
        <h2 className="text-xs font-semibold uppercase tracking-wide text-muted">
          CAN monitor
        </h2>
        <div className="flex items-center gap-3">
          <span className="num text-[11px] text-muted">{total} frames</span>
          <input
            value={filter}
            onChange={(e) => setFilter(e.target.value)}
            placeholder="Filter by CAN id or name"
            aria-label="Filter frames by CAN id or message name"
            className="num w-56 rounded border border-hairline bg-base px-2 py-1 text-xs text-ink placeholder:text-muted"
          />
        </div>
      </div>

      <div className="num flex items-center border-b border-hairline pb-1 text-[10px] uppercase tracking-wide text-muted">
        <span className="w-20 shrink-0">Time</span>
        <span className="w-14 shrink-0">ID</span>
        <span className="w-40 shrink-0">Message</span>
        <span className="w-10 shrink-0">DLC</span>
        <span className="w-56 shrink-0">Data</span>
        <span className="flex-1">Signals</span>
      </div>

      <div className="relative">
        <div
          ref={containerRef}
          onScroll={onScroll}
          className="overflow-y-auto"
          style={{ height: VIEWPORT_H }}
        >
          <div style={{ height: topPad }} />
          {rows.map((f, i) => {
            const bytes = toBytes(f.data, f.dlc);
            const chips = Object.entries(f.signals);
            return (
              <div
                key={startIndex + i}
                className="num flex items-center border-b border-hairline/50 text-[11px] text-ink"
                style={{ height: ROW_H }}
              >
                <span className="w-20 shrink-0 text-muted">
                  {f.t.toFixed(2)}
                </span>
                <span className="w-14 shrink-0 text-info">{idHex(f.id)}</span>
                <span className="w-40 shrink-0 truncate">{f.name}</span>
                <span className="w-10 shrink-0 text-muted">{f.dlc}</span>
                <span className="flex w-56 shrink-0 gap-1">
                  {bytes.map((b, bi) => (
                    <span
                      key={bi}
                      className={b.used ? "text-ink" : "text-muted/50"}
                    >
                      {b.hex}
                    </span>
                  ))}
                </span>
                <span className="flex flex-1 gap-1 overflow-hidden">
                  {chips.map(([name, value]) => (
                    <span
                      key={name}
                      className="shrink-0 rounded bg-base px-1.5 py-0.5 text-[10px] text-muted"
                    >
                      {name}={fmtSignal(value)}
                    </span>
                  ))}
                </span>
              </div>
            );
          })}
          <div style={{ height: bottomPad }} />
        </div>

        {!follow && (
          <button
            type="button"
            onClick={jumpToLatest}
            className="absolute bottom-3 right-3 rounded-full border border-info bg-info/20 px-3 py-1 text-xs text-info shadow-lg"
          >
            Jump to latest
          </button>
        )}
      </div>
    </div>
  );
}
