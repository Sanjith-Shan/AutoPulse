import { useEffect, useRef, useState } from "react";
import {
  CartesianGrid,
  Label,
  Line,
  LineChart,
  ResponsiveContainer,
  Tooltip,
  XAxis,
  YAxis,
} from "recharts";
import type { SignalMeta } from "../types";

interface SignalChartProps {
  signals: Record<string, number>;
  simTime: number;
  meta: SignalMeta[];
}

interface Sample {
  t: number;
  v: number;
}

const WINDOW_SECONDS = 60;
const MAX_POINTS = 300;

function apiUrl(path: string): string {
  const base = (import.meta.env.VITE_API_BASE as string | undefined)?.replace(
    /\/$/,
    "",
  );
  return `${base ?? ""}${path}`;
}

// Even sampling keeps the rendered series at most MAX_POINTS. Drawing every raw
// sample from a 60 Hz stream costs CPU for no visible benefit at this width.
function downsample(data: Sample[], max: number): Sample[] {
  if (data.length <= max) {
    return data.slice();
  }
  const step = data.length / max;
  const out: Sample[] = [];
  for (let i = 0; i < max; i += 1) {
    out.push(data[Math.floor(i * step)]);
  }
  return out;
}

function OneChart({
  signals,
  simTime,
  options,
  initial,
}: {
  signals: Record<string, number>;
  simTime: number;
  options: SignalMeta[];
  initial: string;
}) {
  const [selected, setSelected] = useState(initial);
  const bufferRef = useRef<Sample[]>([]);
  const [series, setSeries] = useState<Sample[]>([]);

  // Switching signals starts a fresh window. Old samples belong to a different
  // scale and would mislead if left on screen.
  useEffect(() => {
    bufferRef.current = [];
    setSeries([]);
  }, [selected]);

  useEffect(() => {
    const raw = signals[selected];
    if (typeof raw !== "number" || Number.isNaN(raw)) {
      return;
    }
    const buffer = bufferRef.current;
    buffer.push({ t: simTime, v: raw });
    const cutoff = simTime - WINDOW_SECONDS;
    while (buffer.length > 0 && buffer[0].t < cutoff) {
      buffer.shift();
    }
    setSeries(downsample(buffer, MAX_POINTS));
  }, [simTime, signals, selected]);

  const unit = options.find((o) => o.name === selected)?.unit || "";
  const domainMax = simTime;
  const domainMin = simTime - WINDOW_SECONDS;

  return (
    <div className="flex flex-col">
      <select
        aria-label="Chart signal"
        value={selected}
        onChange={(e) => setSelected(e.target.value)}
        className="num mb-1 w-full rounded border border-hairline bg-base px-2 py-1 text-xs text-ink focus-visible:outline focus-visible:outline-2 focus-visible:outline-info"
      >
        {options.map((o) => (
          <option key={o.name} value={o.name}>
            {o.name} {o.unit ? `(${o.unit})` : ""}
          </option>
        ))}
      </select>
      <div className="h-[150px] w-full">
        <ResponsiveContainer width="100%" height="100%">
          <LineChart
            data={series}
            margin={{ top: 6, right: 10, bottom: 4, left: 0 }}
          >
            <CartesianGrid stroke="#23262b" strokeDasharray="2 4" />
            <XAxis
              dataKey="t"
              type="number"
              domain={[domainMin, domainMax]}
              stroke="#8b9199"
              tick={{ fontSize: 10, fill: "#8b9199" }}
              tickFormatter={(v: number) => `${Math.round(v)}`}
              allowDecimals={false}
            />
            <YAxis
              stroke="#8b9199"
              tick={{ fontSize: 10, fill: "#8b9199" }}
              width={44}
              domain={["auto", "auto"]}
            >
              <Label
                value={unit}
                angle={-90}
                position="insideLeft"
                style={{ fill: "#8b9199", fontSize: 10 }}
              />
            </YAxis>
            <Tooltip
              isAnimationActive={false}
              contentStyle={{
                backgroundColor: "#141619",
                border: "1px solid #23262b",
                borderRadius: 6,
                fontSize: 11,
              }}
              labelStyle={{ color: "#8b9199" }}
              labelFormatter={(v: number) => `t ${Math.round(v)} s`}
              formatter={(v: number) => [`${v.toFixed(2)} ${unit}`, selected]}
            />
            <Line
              type="monotone"
              dataKey="v"
              stroke="#60a5fa"
              strokeWidth={1.5}
              dot={false}
              // Animation on a live 20 Hz stream looks like jelly and wastes
              // CPU redrawing tweens that are already stale on the next frame.
              isAnimationActive={false}
            />
          </LineChart>
        </ResponsiveContainer>
      </div>
    </div>
  );
}

export default function SignalChart({
  signals,
  simTime,
  meta,
}: SignalChartProps) {
  const [options, setOptions] = useState<SignalMeta[]>(meta);

  // Prefer the authoritative /api/signals inventory. Fall back to the metadata
  // delivered in the WS hello frame when the REST call is unavailable.
  useEffect(() => {
    let cancelled = false;
    fetch(apiUrl("/api/signals"))
      .then((r) => (r.ok ? (r.json() as Promise<SignalMeta[]>) : null))
      .then((data) => {
        if (!cancelled && data && data.length > 0) {
          setOptions(data);
        }
      })
      .catch(() => {
        // Offline is fine. The hello metadata already seeds the selects.
      });
    return () => {
      cancelled = true;
    };
  }, []);

  useEffect(() => {
    if (options.length === 0 && meta.length > 0) {
      setOptions(meta);
    }
  }, [meta, options.length]);

  const sorted = [...options].sort((a, b) => a.name.localeCompare(b.name));

  return (
    <div className="rounded-lg border border-hairline bg-panel p-4">
      <h2 className="mb-3 text-xs font-semibold uppercase tracking-wide text-muted">
        Signals
      </h2>
      <div className="flex flex-col gap-4">
        <OneChart
          signals={signals}
          simTime={simTime}
          options={sorted}
          initial="MotorTemp"
        />
        <OneChart
          signals={signals}
          simTime={simTime}
          options={sorted}
          initial="PackCurrent"
        />
      </div>
    </div>
  );
}
