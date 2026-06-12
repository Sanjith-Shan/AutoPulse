import { useEffect, useRef, useState } from "react";

interface GaugeClusterProps {
  speed: number;
  rpm: number;
  soc: number;
}

// The arc sweeps 270 degrees, from lower left to lower right, passing through
// the top at mid scale. Angles are measured in the SVG frame where y grows
// downward, so increasing angle runs clockwise.
const START_ANGLE = 135;
const SWEEP = 270;
const SIZE = 160;
const CENTER = SIZE / 2;
const ARC_RADIUS = 64;
const NEEDLE_RADIUS = 54;

function usePrefersReducedMotion(): boolean {
  const [reduced, setReduced] = useState(
    () =>
      typeof window !== "undefined" &&
      window.matchMedia("(prefers-reduced-motion: reduce)").matches,
  );
  useEffect(() => {
    const mq = window.matchMedia("(prefers-reduced-motion: reduce)");
    const onChange = () => setReduced(mq.matches);
    mq.addEventListener("change", onChange);
    return () => mq.removeEventListener("change", onChange);
  }, []);
  return reduced;
}

// Damp the needle toward its target with a lerp inside requestAnimationFrame
// so it settles like a real instrument instead of snapping. A CSS transition
// cannot express this because the target moves every telemetry tick and we
// want continuous critically damped motion, not a fixed duration ease.
function useDampedValue(target: number, snap: boolean): number {
  const [value, setValue] = useState(target);
  const targetRef = useRef(target);
  const valueRef = useRef(target);
  targetRef.current = target;

  useEffect(() => {
    if (snap) {
      valueRef.current = target;
      setValue(target);
      return;
    }
    let raf = 0;
    const tick = () => {
      const t = targetRef.current;
      const cur = valueRef.current;
      if (cur !== t) {
        // Move a fraction of the remaining distance each frame. Once within a
        // hair of the target, land exactly so the loop can go idle.
        const next = Math.abs(t - cur) < 0.25 ? t : cur + (t - cur) * 0.18;
        valueRef.current = next;
        setValue(next);
      }
      raf = window.requestAnimationFrame(tick);
    };
    raf = window.requestAnimationFrame(tick);
    return () => window.cancelAnimationFrame(raf);
  }, [snap, target]);

  return snap ? target : value;
}

function pointOnArc(radius: number, angleDeg: number): { x: number; y: number } {
  const rad = (Math.PI / 180) * angleDeg;
  return {
    x: CENTER + radius * Math.cos(rad),
    y: CENTER + radius * Math.sin(rad),
  };
}

function trackPath(radius: number): string {
  const start = pointOnArc(radius, START_ANGLE);
  const end = pointOnArc(radius, START_ANGLE + SWEEP);
  const largeArc = SWEEP > 180 ? 1 : 0;
  return `M ${start.x} ${start.y} A ${radius} ${radius} 0 ${largeArc} 1 ${end.x} ${end.y}`;
}

interface GaugeProps {
  label: string;
  value: number;
  min: number;
  max: number;
  unit: string;
  accent: string;
  ticks: number;
  snap: boolean;
  digits?: number;
}

function Gauge({
  label,
  value,
  min,
  max,
  unit,
  accent,
  ticks,
  snap,
  digits = 0,
}: GaugeProps) {
  const clamped = Math.max(min, Math.min(max, value));
  const fraction = (clamped - min) / (max - min || 1);
  const shown = useDampedValue(fraction, snap);
  const needleAngle = START_ANGLE + shown * SWEEP;
  const needleEnd = pointOnArc(NEEDLE_RADIUS, needleAngle);

  // pathLength normalises the dash math so the filled portion is simply the
  // fraction of a fixed unit length regardless of the real arc geometry.
  const dashUnit = 1000;

  const tickMarks = Array.from({ length: ticks + 1 }, (_, i) => {
    const angle = START_ANGLE + (i / ticks) * SWEEP;
    const outer = pointOnArc(ARC_RADIUS + 6, angle);
    const inner = pointOnArc(ARC_RADIUS - 2, angle);
    return { outer, inner, key: i };
  });

  return (
    <div className="flex flex-col items-center">
      <svg
        viewBox={`0 0 ${SIZE} ${SIZE}`}
        className="w-full max-w-[160px]"
        role="img"
        aria-label={`${label} ${value.toFixed(digits)} ${unit}`}
      >
        {tickMarks.map((t) => (
          <line
            key={t.key}
            x1={t.inner.x}
            y1={t.inner.y}
            x2={t.outer.x}
            y2={t.outer.y}
            stroke="#3a3f47"
            strokeWidth={1.5}
          />
        ))}
        <path
          d={trackPath(ARC_RADIUS)}
          fill="none"
          stroke="#23262b"
          strokeWidth={8}
          strokeLinecap="round"
        />
        <path
          d={trackPath(ARC_RADIUS)}
          fill="none"
          stroke={accent}
          strokeWidth={8}
          strokeLinecap="round"
          pathLength={dashUnit}
          strokeDasharray={`${shown * dashUnit} ${dashUnit}`}
        />
        <line
          x1={CENTER}
          y1={CENTER}
          x2={needleEnd.x}
          y2={needleEnd.y}
          stroke={accent}
          strokeWidth={2.5}
          strokeLinecap="round"
        />
        <circle cx={CENTER} cy={CENTER} r={5} fill="#e7e9ea" />
      </svg>
      <div className="-mt-6 flex flex-col items-center">
        <span className="num text-2xl font-semibold text-ink">
          {value.toFixed(digits)}
        </span>
        <span className="text-[11px] uppercase tracking-wide text-muted">
          {label} {unit}
        </span>
      </div>
    </div>
  );
}

export default function GaugeCluster({ speed, rpm, soc }: GaugeClusterProps) {
  const snap = usePrefersReducedMotion();

  return (
    <div className="rounded-lg border border-hairline bg-panel p-4">
      <h2 className="mb-3 text-xs font-semibold uppercase tracking-wide text-muted">
        Instruments
      </h2>
      <div className="grid grid-cols-1 gap-2 sm:grid-cols-3 lg:grid-cols-1 xl:grid-cols-3">
        <Gauge
          label="Speed"
          value={speed}
          min={0}
          max={300}
          unit="km/h"
          accent="#60a5fa"
          ticks={12}
          snap={snap}
        />
        <Gauge
          label="Motor"
          value={rpm}
          min={0}
          max={18000}
          unit="rpm"
          accent="#f59e0b"
          ticks={9}
          snap={snap}
        />
        <Gauge
          label="Charge"
          value={soc}
          min={0}
          max={100}
          unit="%"
          accent="#22c55e"
          ticks={10}
          snap={snap}
          digits={1}
        />
      </div>
    </div>
  );
}
