import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";

// The backend serves HTTP and WS on port 8000. In dev we proxy /api and /ws
// through Vite so the dashboard can use same-origin relative URLs and avoid
// CORS setup. VITE_API_BASE can override the target for a remote backend.
const target = process.env.VITE_API_BASE ?? "http://localhost:8000";

export default defineConfig({
  plugins: [react()],
  server: {
    port: 5173,
    proxy: {
      "/api": { target, changeOrigin: true },
      "/ws": { target, ws: true, changeOrigin: true },
    },
  },
  preview: {
    port: 3000,
  },
});
