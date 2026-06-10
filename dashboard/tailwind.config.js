/** @type {import('tailwindcss').Config} */
export default {
  content: ["./index.html", "./src/**/*.{ts,tsx}"],
  theme: {
    extend: {
      colors: {
        base: "#0a0b0d",
        panel: "#141619",
        hairline: "#23262b",
        ink: "#e7e9ea",
        muted: "#8b9199",
        normal: "#22c55e",
        warn: "#f59e0b",
        critical: "#ef4444",
        info: "#3b82f6",
        chart: "#60a5fa",
      },
      fontFamily: {
        mono: [
          "ui-monospace",
          "SFMono-Regular",
          "Menlo",
          "Consolas",
          "monospace",
        ],
      },
    },
  },
  plugins: [],
};
