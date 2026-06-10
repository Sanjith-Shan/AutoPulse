import { useWebSocket } from "./hooks/useWebSocket";
import VehicleStatus from "./components/VehicleStatus";
import GaugeCluster from "./components/GaugeCluster";
import BatteryPanel from "./components/BatteryPanel";
import SignalChart from "./components/SignalChart";
import CANMonitor from "./components/CANMonitor";
import AlertPanel from "./components/AlertPanel";
import DiagnosticsPanel from "./components/DiagnosticsPanel";

function read(signals: Record<string, number>, key: string): number {
  const v = signals[key];
  return typeof v === "number" && !Number.isNaN(v) ? v : 0;
}

export default function App() {
  const { status, signals, frames, anomalies, meta, state, simTime } =
    useWebSocket();

  const live = status === "open";

  return (
    <div className="min-h-screen bg-base text-ink">
      <VehicleStatus
        speed={read(signals, "VehicleSpeed")}
        gear={read(signals, "GearPosition")}
        soc={read(signals, "PackSOC")}
        status={status}
        scenario={state?.scenario ?? ""}
        recording={state?.recording ?? false}
        simTime={simTime}
      />

      {!live && (
        <div
          role="alert"
          className="flex items-center justify-center gap-2 bg-warn/15 px-4 py-2 text-sm text-warn"
        >
          <span className="h-2 w-2 animate-pulse rounded-full bg-warn" />
          {status === "reconnecting" || status === "connecting"
            ? "Reconnecting to the telemetry stream. Showing the last known values."
            : "Telemetry stream offline. Values are stale."}
        </div>
      )}

      <main className="p-3">
        {/* When the stream is down we dim the live panels so their frozen
            numbers are not mistaken for current readings. */}
        <div
          className={`grid grid-cols-1 gap-3 transition-opacity lg:grid-cols-12 ${
            live ? "opacity-100" : "opacity-40"
          }`}
        >
          <div className="lg:col-span-3">
            <GaugeCluster
              speed={read(signals, "VehicleSpeed")}
              rpm={read(signals, "MotorRPM")}
              soc={read(signals, "PackSOC")}
            />
          </div>
          <div className="lg:col-span-3">
            <BatteryPanel signals={signals} />
          </div>
          <div className="lg:col-span-3">
            <SignalChart signals={signals} simTime={simTime} meta={meta} />
          </div>
          <div className="flex flex-col gap-3 lg:col-span-3">
            <AlertPanel anomalies={anomalies} simTime={simTime} />
            <DiagnosticsPanel />
          </div>
          <div className="lg:col-span-12">
            <CANMonitor frames={frames} />
          </div>
        </div>
      </main>
    </div>
  );
}
