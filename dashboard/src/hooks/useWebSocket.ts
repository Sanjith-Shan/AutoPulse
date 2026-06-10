import { useCallback, useEffect, useRef, useState } from "react";
import type {
  Anomaly,
  ConnectionStatus,
  RawFrame,
  SignalMeta,
  WsMessage,
} from "../types";

// Ring buffer caps. Telemetry streams at up to 60 Hz, so over a long session an
// unbounded frame log would grow without limit, exhaust memory, and slow React
// reconciliation to a crawl. We keep only the most recent slice of each.
const FRAME_CAP = 500;
const ANOMALY_CAP = 200;

// Reconnect backoff. Start gentle so a brief backend blip recovers fast, then
// back off so a long outage does not hammer the server.
const BACKOFF_START_MS = 500;
const BACKOFF_MAX_MS = 10_000;

export interface VehicleState {
  connected: boolean;
  scenario: string;
  recording: boolean;
}

export interface UseWebSocketResult {
  status: ConnectionStatus;
  lastMessage: WsMessage | null;
  signals: Record<string, number>;
  frames: RawFrame[];
  anomalies: Anomaly[];
  meta: SignalMeta[];
  state: VehicleState | null;
  simTime: number;
  send: (data: string) => void;
}

function resolveWsUrl(): string {
  // VITE_API_BASE lets a build point at a remote backend. Otherwise we derive
  // the host from the current page and use the backend port from the contract.
  const base = import.meta.env.VITE_API_BASE as string | undefined;
  if (base) {
    const u = new URL(base);
    const proto = u.protocol === "https:" ? "wss:" : "ws:";
    return `${proto}//${u.host}/ws/telemetry`;
  }
  const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
  return `${proto}//${window.location.hostname}:8000/ws/telemetry`;
}

export function useWebSocket(): UseWebSocketResult {
  const [status, setStatus] = useState<ConnectionStatus>("connecting");
  const [lastMessage, setLastMessage] = useState<WsMessage | null>(null);
  const [signals, setSignals] = useState<Record<string, number>>({});
  const [frames, setFrames] = useState<RawFrame[]>([]);
  const [anomalies, setAnomalies] = useState<Anomaly[]>([]);
  const [meta, setMeta] = useState<SignalMeta[]>([]);
  const [state, setState] = useState<VehicleState | null>(null);
  const [simTime, setSimTime] = useState<number>(0);

  const socketRef = useRef<WebSocket | null>(null);
  const inbox = useRef<WsMessage[]>([]);
  const rafId = useRef<number | null>(null);

  // send is stable so children can depend on it without re-subscribing.
  const send = useCallback((data: string) => {
    const sock = socketRef.current;
    if (sock && sock.readyState === WebSocket.OPEN) {
      sock.send(data);
    }
  }, []);

  useEffect(() => {
    // didUnmount gates every reconnect. Once the component tears down we must
    // never open another socket, which also neutralises StrictMode remount
    // churn because cleanup runs fully before the next mount reconnects.
    let didUnmount = false;
    let attempt = 0;
    let reconnectTimer: number | null = null;

    const flush = () => {
      rafId.current = null;
      const batch = inbox.current;
      if (batch.length === 0) {
        return;
      }
      inbox.current = [];

      // Merge the whole batch, then commit React state exactly once per frame.
      // Calling setState per message at 60 Hz would thrash rendering.
      let signalDelta: Record<string, number> | null = null;
      let newFrames: RawFrame[] | null = null;
      let newAnoms: Anomaly[] | null = null;
      let nextState: VehicleState | null = null;
      let nextMeta: SignalMeta[] | null = null;
      let nextSimTime: number | null = null;

      for (const msg of batch) {
        switch (msg.type) {
          case "telemetry": {
            signalDelta = { ...(signalDelta ?? {}), ...msg.signals };
            if (msg.frames.length > 0) {
              newFrames = (newFrames ?? ([] as RawFrame[])).concat(msg.frames);
            }
            if (msg.anomalies.length > 0) {
              newAnoms = (newAnoms ?? ([] as Anomaly[])).concat(msg.anomalies);
            }
            nextSimTime = msg.t;
            break;
          }
          case "state": {
            nextState = {
              connected: msg.connected,
              scenario: msg.scenario,
              recording: msg.recording,
            };
            break;
          }
          case "hello": {
            nextMeta = msg.signals;
            break;
          }
        }
      }

      setLastMessage(batch[batch.length - 1]);
      if (signalDelta) {
        // Functional update so the merge builds on the latest committed map,
        // not a value captured when this effect first ran.
        const delta = signalDelta;
        setSignals((prev) => ({ ...prev, ...delta }));
      }
      if (nextSimTime !== null) {
        setSimTime(nextSimTime);
      }
      if (newFrames) {
        // Keep only the newest FRAME_CAP so memory stays flat over hours.
        setFrames((prev) => {
          const merged = prev.concat(newFrames as RawFrame[]);
          return merged.length > FRAME_CAP
            ? merged.slice(merged.length - FRAME_CAP)
            : merged;
        });
      }
      if (newAnoms) {
        setAnomalies((prev) => {
          const merged = prev.concat(newAnoms as Anomaly[]);
          return merged.length > ANOMALY_CAP
            ? merged.slice(merged.length - ANOMALY_CAP)
            : merged;
        });
      }
      if (nextState) {
        setState(nextState);
      }
      if (nextMeta) {
        setMeta(nextMeta);
      }
    };

    const scheduleFlush = () => {
      if (rafId.current === null) {
        rafId.current = window.requestAnimationFrame(flush);
      }
    };

    const scheduleReconnect = () => {
      if (didUnmount) {
        return;
      }
      const backoff = Math.min(
        BACKOFF_START_MS * 2 ** attempt,
        BACKOFF_MAX_MS,
      );
      // Jitter spreads reconnects so many clients do not stampede the backend
      // at the same instant after a shared outage.
      const jitter = Math.random() * backoff * 0.3;
      attempt += 1;
      setStatus("reconnecting");
      reconnectTimer = window.setTimeout(connect, backoff + jitter);
    };

    const connect = () => {
      if (didUnmount) {
        return;
      }
      const url = resolveWsUrl();
      const sock = new WebSocket(url);
      socketRef.current = sock;

      sock.onopen = () => {
        attempt = 0;
        setStatus("open");
      };

      sock.onmessage = (ev) => {
        try {
          const parsed = JSON.parse(ev.data as string) as WsMessage;
          inbox.current.push(parsed);
          scheduleFlush();
        } catch {
          // A malformed frame should never take down the stream.
        }
      };

      sock.onerror = () => {
        // onclose follows an error, so reconnect is handled there.
      };

      sock.onclose = () => {
        socketRef.current = null;
        if (!didUnmount) {
          scheduleReconnect();
        }
      };
    };

    connect();

    return () => {
      didUnmount = true;
      if (reconnectTimer !== null) {
        window.clearTimeout(reconnectTimer);
      }
      if (rafId.current !== null) {
        window.cancelAnimationFrame(rafId.current);
        rafId.current = null;
      }
      const sock = socketRef.current;
      if (sock) {
        // Detach handlers first so the pending onclose cannot schedule a
        // reconnect after we have decided to unmount.
        sock.onopen = null;
        sock.onmessage = null;
        sock.onerror = null;
        sock.onclose = null;
        sock.close();
        socketRef.current = null;
      }
      setStatus("closed");
    };
    // The socket is opened exactly once for the lifetime of the component. All
    // reactive updates flow through functional setState calls, so this effect
    // has no dependencies to track.
  }, []);

  return {
    status,
    lastMessage,
    signals,
    frames,
    anomalies,
    meta,
    state,
    simTime,
    send,
  };
}
