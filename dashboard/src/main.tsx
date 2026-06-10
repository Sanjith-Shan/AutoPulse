import React from "react";
import ReactDOM from "react-dom/client";
import App from "./App";
import "./index.css";

const rootEl = document.getElementById("root");
if (!rootEl) {
  throw new Error("Root element missing");
}

// StrictMode double invokes effects in development to surface unsafe patterns.
// The WebSocket hook is written to survive that double mount without leaking a
// second socket, so leaving StrictMode on is safe and worthwhile here.
ReactDOM.createRoot(rootEl).render(
  <React.StrictMode>
    <App />
  </React.StrictMode>,
);
