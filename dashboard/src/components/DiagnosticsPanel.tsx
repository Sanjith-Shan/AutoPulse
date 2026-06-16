import { useCallback, useEffect, useState } from "react";
import type { Dtc, UdsNegativeResponse } from "../types";

function apiUrl(path: string): string {
  const base = (import.meta.env.VITE_API_BASE as string | undefined)?.replace(
    /\/$/,
    "",
  );
  return `${base ?? ""}${path}`;
}

type Tone = "success" | "warn" | "error";

interface Notice {
  tone: Tone;
  text: string;
}

const TONE_COLOR: Record<Tone, string> = {
  success: "#22c55e",
  warn: "#f59e0b",
  error: "#ef4444",
};

function hex2(n: number): string {
  return `0x${n.toString(16).toUpperCase().padStart(2, "0")}`;
}

function isNegativeResponse(body: unknown): body is UdsNegativeResponse {
  return (
    typeof body === "object" &&
    body !== null &&
    typeof (body as Record<string, unknown>).nrc === "number" &&
    typeof (body as Record<string, unknown>).nrc_name === "string"
  );
}

function extractVin(body: unknown): string {
  if (typeof body === "string") {
    return body;
  }
  if (typeof body === "object" && body !== null) {
    const o = body as Record<string, unknown>;
    for (const key of ["value", "vin", "data"]) {
      if (typeof o[key] === "string") {
        return o[key] as string;
      }
    }
  }
  return "unknown";
}

function StatusPill({ label, on }: { label: string; on: boolean }) {
  return (
    <span
      className="rounded-full px-2 py-0.5 text-[10px] font-medium"
      style={{
        backgroundColor: on ? "rgba(239,68,68,0.15)" : "#23262b",
        color: on ? "#ef4444" : "#8b9199",
      }}
    >
      {label}
    </span>
  );
}

export default function DiagnosticsPanel() {
  const [dtcs, setDtcs] = useState<Dtc[]>([]);
  const [dtcError, setDtcError] = useState<string | null>(null);
  const [loading, setLoading] = useState(false);
  const [clearing, setClearing] = useState(false);
  const [clearNotice, setClearNotice] = useState<Notice | null>(null);
  const [vin, setVin] = useState<string | null>(null);
  const [vinError, setVinError] = useState<string | null>(null);
  const [vinLoading, setVinLoading] = useState(false);

  const loadDtcs = useCallback(async () => {
    setLoading(true);
    setDtcError(null);
    try {
      const res = await fetch(apiUrl("/api/diag/dtcs"));
      if (!res.ok) {
        setDtcError(`Read failed with status ${res.status}`);
        return;
      }
      const body = (await res.json()) as Dtc[];
      setDtcs(body);
    } catch {
      setDtcError("Could not reach the vehicle");
    } finally {
      setLoading(false);
    }
  }, []);

  useEffect(() => {
    void loadDtcs();
  }, [loadDtcs]);

  const clearDtcs = useCallback(async () => {
    setClearing(true);
    setClearNotice(null);
    try {
      const res = await fetch(apiUrl("/api/diag/dtcs/clear"), {
        method: "POST",
      });
      // The backend answers 409 with a UDS negative response when conditions
      // are not correct, for example while the vehicle is moving. Surface the
      // reason rather than pretending the clear succeeded.
      if (res.status === 409) {
        const body = (await res.json()) as unknown;
        if (isNegativeResponse(body)) {
          setClearNotice({
            tone: "warn",
            text: `Clear rejected. ${body.nrc_name} NRC ${hex2(body.nrc)}`,
          });
        } else {
          setClearNotice({ tone: "warn", text: "Clear rejected by the ECU" });
        }
        return;
      }
      if (!res.ok) {
        setClearNotice({
          tone: "error",
          text: `Clear failed with status ${res.status}`,
        });
        return;
      }
      setClearNotice({ tone: "success", text: "Diagnostic codes cleared" });
      await loadDtcs();
    } catch {
      setClearNotice({
        tone: "error",
        text: "Clear request could not reach the vehicle",
      });
    } finally {
      setClearing(false);
    }
  }, [loadDtcs]);

  const readVin = useCallback(async () => {
    setVinLoading(true);
    setVinError(null);
    try {
      // DID F190 is the VIN. It spans 17 bytes so the ECU answers over several
      // ISO-TP frames, which exercises the multi frame reassembly path.
      const res = await fetch(apiUrl("/api/diag/did/F190"));
      if (!res.ok) {
        setVinError(`VIN read failed with status ${res.status}`);
        return;
      }
      const body = (await res.json()) as unknown;
      setVin(extractVin(body));
    } catch {
      setVinError("VIN read could not reach the vehicle");
    } finally {
      setVinLoading(false);
    }
  }, []);

  return (
    <div className="flex flex-col rounded-lg border border-hairline bg-panel p-4">
      <div className="mb-3 flex items-center justify-between">
        <h2 className="text-xs font-semibold uppercase tracking-wide text-muted">
          Diagnostics
        </h2>
        <button
          type="button"
          onClick={() => void loadDtcs()}
          aria-label="Refresh diagnostic trouble codes"
          className="rounded border border-hairline px-2 py-1 text-[11px] text-muted hover:text-ink"
        >
          Refresh
        </button>
      </div>

      <div className="flex flex-col gap-1.5">
        {loading && <p className="text-xs text-muted">Reading codes.</p>}
        {dtcError && <p className="text-xs text-critical">{dtcError}</p>}
        {!loading && !dtcError && dtcs.length === 0 && (
          <p className="text-xs text-muted">No stored trouble codes.</p>
        )}
        {dtcs.map((d) => (
          <div
            key={d.code}
            className="rounded border border-hairline bg-base px-2.5 py-2"
          >
            <div className="flex items-center gap-2">
              <span className="num text-sm font-semibold text-warn">
                {d.code}
              </span>
              <div className="ml-auto flex gap-1.5">
                <StatusPill label="confirmed" on={d.confirmed} />
                <StatusPill label="test failed" on={d.test_failed} />
              </div>
            </div>
            <p className="mt-0.5 text-[11px] text-muted">{d.description}</p>
          </div>
        ))}
      </div>

      <div className="mt-3 flex flex-wrap items-center gap-2">
        <button
          type="button"
          onClick={() => void clearDtcs()}
          disabled={clearing}
          aria-label="Clear stored diagnostic trouble codes"
          className="rounded border border-hairline bg-base px-3 py-1.5 text-xs text-ink hover:border-info disabled:opacity-50"
        >
          {clearing ? "Clearing." : "Clear DTCs"}
        </button>
        <button
          type="button"
          onClick={() => void readVin()}
          disabled={vinLoading}
          aria-label="Read vehicle identification number"
          className="rounded border border-hairline bg-base px-3 py-1.5 text-xs text-ink hover:border-info disabled:opacity-50"
        >
          {vinLoading ? "Reading." : "Read VIN"}
        </button>
      </div>

      {clearNotice && (
        <p
          className="mt-2 text-[11px]"
          style={{ color: TONE_COLOR[clearNotice.tone] }}
          role="status"
        >
          {clearNotice.text}
        </p>
      )}

      {vin && (
        <p className="num mt-2 text-[11px] text-ink">
          <span className="text-muted">VIN </span>
          {vin}
        </p>
      )}
      {vinError && <p className="mt-2 text-[11px] text-critical">{vinError}</p>}
    </div>
  );
}
