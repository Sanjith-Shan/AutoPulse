// Wire types mirror the WS envelope and REST shapes defined in CONTRACT.md.
// The WS stream tags every frame with a discriminant on `type` so consumers
// can switch exhaustively.

export type WsMessage =
  | { type: "hello"; signals: SignalMeta[]; messages: MessageMeta[] }
  | {
      type: "telemetry";
      t: number;
      signals: Record<string, number>;
      frames: RawFrame[];
      anomalies: Anomaly[];
    }
  | { type: "state"; connected: boolean; scenario: string; recording: boolean };

export interface Anomaly {
  id: string;
  ts: number;
  signal: string;
  value: number;
  threshold: number | null;
  severity: "INFO" | "WARNING" | "CRITICAL";
  kind: "threshold" | "rate" | "zscore";
  description: string;
}

export interface RawFrame {
  id: number;
  dlc: number;
  data: string;
  t: number;
  name: string;
  signals: Record<string, number>;
}

export interface SignalMeta {
  name: string;
  unit: string;
  min: number;
  max: number;
  frame_id: number;
  message: string;
  comment: string;
  values: Record<string, string>;
}

export interface MessageMeta {
  id: number;
  name: string;
  dlc: number;
  senders: string[];
  signals: string[];
}

export interface Dtc {
  code: string;
  raw: number;
  status: number;
  description: string;
  confirmed: boolean;
  test_failed: boolean;
}

// Shape returned by GET /api/diag/dtcs/clear on the negative response path.
// The backend answers HTTP 409 with this body when the vehicle is moving.
export interface UdsNegativeResponse {
  nrc: number;
  nrc_name: string;
}

// Shape returned by GET /api/diag/did/{did} for the VIN read.
export interface DidResponse {
  did: string;
  value: string;
}

export type ConnectionStatus =
  | "connecting"
  | "open"
  | "closed"
  | "reconnecting";
