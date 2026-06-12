interface BatteryPanelProps {
  signals: Record<string, number>;
}

function read(signals: Record<string, number>, key: string): number {
  const v = signals[key];
  return typeof v === "number" && !Number.isNaN(v) ? v : 0;
}

// VAL_ table for ChargeState from the DBC.
const CHARGE_STATE = [
  "Idle",
  "Discharging",
  "Charging",
  "Balancing",
  "Fault",
];

function cellTempColor(temp: number): string {
  if (temp > 45) return "#ef4444";
  if (temp >= 35) return "#f59e0b";
  return "#22c55e";
}

function ReadOut({
  label,
  value,
  unit,
  color = "#e7e9ea",
}: {
  label: string;
  value: string;
  unit?: string;
  color?: string;
}) {
  return (
    <div className="flex flex-col rounded border border-hairline bg-base px-2.5 py-1.5">
      <span className="text-[10px] uppercase tracking-wide text-muted">
        {label}
      </span>
      <span className="num text-sm font-medium" style={{ color }}>
        {value}
        {unit ? <span className="ml-1 text-[11px] text-muted">{unit}</span> : null}
      </span>
    </div>
  );
}

function FaultPill({
  label,
  active,
  activeIsBad = true,
}: {
  label: string;
  active: boolean;
  activeIsBad?: boolean;
}) {
  const bad = activeIsBad ? active : !active;
  return (
    <span
      className="flex items-center gap-1.5 rounded-full px-2.5 py-1 text-[11px] font-medium"
      style={{
        backgroundColor: bad ? "rgba(239,68,68,0.15)" : "rgba(34,197,94,0.12)",
        color: bad ? "#ef4444" : "#22c55e",
      }}
    >
      <span
        className="h-1.5 w-1.5 rounded-full"
        style={{ backgroundColor: bad ? "#ef4444" : "#22c55e" }}
      />
      {label}
    </span>
  );
}

export default function BatteryPanel({ signals }: BatteryPanelProps) {
  const voltage = read(signals, "PackVoltage");
  const current = read(signals, "PackCurrent");
  const power = read(signals, "PackPower");
  const cellMin = read(signals, "CellVoltageMin");
  const cellMax = read(signals, "CellVoltageMax");
  const cellDelta = read(signals, "CellVoltageDelta");
  const tempMin = read(signals, "CellTempMin");
  const tempMax = read(signals, "CellTempMax");
  const tempAvg = read(signals, "CellTempAvg");
  const soh = read(signals, "PackHealthSOH");
  const energy = read(signals, "PackEnergyRemaining");
  const chargeState = Math.round(read(signals, "ChargeState"));

  // PackCurrent is positive when discharging and negative when charging per the
  // DBC comment. A small deadband keeps the label from flickering near zero.
  const currentFlow =
    current > 1 ? "Discharging" : current < -1 ? "Charging" : "Idle";

  // A rising cell voltage delta is the earliest sign of pack imbalance, so it
  // gets its own prominent tile and a colour that escalates with the spread.
  const deltaColor =
    cellDelta > 0.1 ? "#ef4444" : cellDelta > 0.05 ? "#f59e0b" : "#22c55e";

  return (
    <div className="rounded-lg border border-hairline bg-panel p-4">
      <h2 className="mb-3 text-xs font-semibold uppercase tracking-wide text-muted">
        Battery
      </h2>

      <div className="mb-3 flex items-center justify-between rounded border border-hairline bg-base px-3 py-2">
        <div className="flex flex-col">
          <span className="text-[10px] uppercase tracking-wide text-muted">
            Cell voltage delta
          </span>
          <span className="num text-2xl font-semibold" style={{ color: deltaColor }}>
            {cellDelta.toFixed(3)}
            <span className="ml-1 text-xs text-muted">V</span>
          </span>
        </div>
        <div className="flex flex-col items-end">
          <span className="text-[10px] uppercase tracking-wide text-muted">
            Charge state
          </span>
          <span className="text-sm text-ink">
            {CHARGE_STATE[chargeState] ?? "unknown"}
          </span>
        </div>
      </div>

      <div className="grid grid-cols-2 gap-2 sm:grid-cols-3">
        <ReadOut label="Pack voltage" value={voltage.toFixed(1)} unit="V" />
        <ReadOut
          label={`Current ${currentFlow}`}
          value={current.toFixed(1)}
          unit="A"
          color={current < -1 ? "#3b82f6" : "#e7e9ea"}
        />
        <ReadOut label="Pack power" value={power.toFixed(1)} unit="kW" />
        <ReadOut label="Cell min" value={cellMin.toFixed(3)} unit="V" />
        <ReadOut label="Cell max" value={cellMax.toFixed(3)} unit="V" />
        <ReadOut label="State of health" value={soh.toFixed(1)} unit="%" />
        <ReadOut
          label="Cell temp min"
          value={tempMin.toFixed(1)}
          unit="degC"
          color={cellTempColor(tempMin)}
        />
        <ReadOut
          label="Cell temp max"
          value={tempMax.toFixed(1)}
          unit="degC"
          color={cellTempColor(tempMax)}
        />
        <ReadOut
          label="Cell temp avg"
          value={tempAvg.toFixed(1)}
          unit="degC"
          color={cellTempColor(tempAvg)}
        />
        <ReadOut
          label="Energy remaining"
          value={energy.toFixed(1)}
          unit="kWh"
        />
      </div>

      <div className="mt-3 flex flex-wrap gap-2">
        <FaultPill label="Isolation" active={read(signals, "IsolationFault") > 0.5} />
        <FaultPill label="Over temp" active={read(signals, "OverTempFault") > 0.5} />
        <FaultPill
          label="Over current"
          active={read(signals, "OverCurrentFault") > 0.5}
        />
        <FaultPill
          label="Contactor"
          active={read(signals, "ContactorClosed") > 0.5}
          activeIsBad={false}
        />
      </div>
    </div>
  );
}
