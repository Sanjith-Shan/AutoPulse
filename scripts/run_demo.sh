#!/usr/bin/env bash
#
# Runs the AutoPulse stack locally without Docker.
#
# It starts the gateway, the backend, the simulator, and the dashboard dev server
# in an order that respects their dependencies, waits for each one to become
# healthy by polling its health endpoint rather than sleeping blindly, and prints
# the dashboard URL. On exit it tears down every process it started.
#
# It targets macOS and Linux. It avoids the coreutils timeout command and any GNU
# only flags so it runs on a stock mac.

set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

# Kill the whole process group on the way out so background children and their
# grandchildren all stop. This runs on a normal exit and on an interrupt.
cleanup() {
  trap - EXIT INT TERM
  echo
  echo "shutting down the demo"
  kill 0 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# wait_http polls a URL until it answers or a budget of tries runs out. It uses a
# short curl per attempt instead of one blocking timeout so no coreutils is
# needed.
wait_http() {
  name="$1"
  url="$2"
  tries="${3:-60}"
  echo "waiting for $name at $url"
  i=0
  while [ "$i" -lt "$tries" ]; do
    if curl -fsS "$url" >/dev/null 2>&1; then
      echo "$name is ready"
      return 0
    fi
    i=$((i + 1))
    sleep 0.5
  done
  echo "$name did not become healthy in time" >&2
  return 1
}

# wait_proc polls until a named process is running. The simulator has no health
# endpoint, so aliveness is the best signal we have.
wait_proc() {
  name="$1"
  pattern="$2"
  tries="${3:-40}"
  echo "waiting for $name process"
  i=0
  while [ "$i" -lt "$tries" ]; do
    if pgrep -f "$pattern" >/dev/null 2>&1; then
      echo "$name is running"
      return 0
    fi
    i=$((i + 1))
    sleep 0.25
  done
  echo "$name did not start" >&2
  return 1
}

echo "AutoPulse local demo"
echo "root $ROOT"
echo

# ---------------------------------------------------------------------------
# Gateway. It must be up first so the simulator has somewhere to send frames and
# the backend has a fanout to subscribe to.
# ---------------------------------------------------------------------------
command -v go >/dev/null 2>&1 || { echo "go is required for the gateway" >&2; exit 1; }
echo "starting the gateway"
( cd "$ROOT/gateway" && exec go run . --udp-port 9000 --fanout-port 9100 --metrics-port 9090 ) &
wait_http "gateway" "http://127.0.0.1:9090/healthz"

# ---------------------------------------------------------------------------
# Backend. It subscribes to the gateway fanout and serves the API and WebSocket.
# ---------------------------------------------------------------------------
command -v uvicorn >/dev/null 2>&1 || command -v python3 >/dev/null 2>&1 || {
  echo "python3 with uvicorn is required for the backend" >&2
  exit 1
}
echo "starting the backend"
(
  cd "$ROOT/backend"
  export PYTHONPATH="$ROOT"
  export DBC_PATH="$ROOT/dbc/autopulse_ev.dbc"
  export CAN_SOURCE="gateway"
  export GATEWAY_HOST="127.0.0.1"
  export GATEWAY_FANOUT_PORT="9100"
  exec python3 -m uvicorn server:app --host 127.0.0.1 --port 8000
) &
wait_http "backend" "http://127.0.0.1:8000/api/health"

# ---------------------------------------------------------------------------
# Simulator. It emits UDP frames aimed at the local gateway. Prefer a prebuilt
# binary and fall back to a CMake build if none is present.
# ---------------------------------------------------------------------------
SIM_BIN=""
for candidate in \
  "$ROOT/simulator/build/can_simulator" \
  "$ROOT/build/can_simulator" \
  "$ROOT/simulator/build/simulator/can_simulator"; do
  if [ -x "$candidate" ]; then
    SIM_BIN="$candidate"
    break
  fi
done

if [ -z "$SIM_BIN" ]; then
  echo "no simulator binary found, attempting a build"
  if command -v cmake >/dev/null 2>&1 && [ -f "$ROOT/simulator/CMakeLists.txt" ]; then
    cmake -S "$ROOT/simulator" -B "$ROOT/simulator/build" -DCMAKE_BUILD_TYPE=Release >/dev/null
    cmake --build "$ROOT/simulator/build" --parallel >/dev/null
    SIM_BIN="$(find "$ROOT/simulator/build" -type f -name can_simulator | head -n1)"
  fi
fi

if [ -n "$SIM_BIN" ] && [ -x "$SIM_BIN" ]; then
  echo "starting the simulator"
  AUTOPULSE_UDP_HOST=127.0.0.1 "$SIM_BIN" \
    --duration 0 --output udp --port 9000 --scenario drive_cycle &
  wait_proc "simulator" "can_simulator"
else
  echo "simulator binary is not available, the stack will run without live frames" >&2
fi

# ---------------------------------------------------------------------------
# Dashboard dev server on 5173. It proxies the backend during development.
# ---------------------------------------------------------------------------
command -v npm >/dev/null 2>&1 || { echo "npm is required for the dashboard" >&2; exit 1; }
if [ ! -d "$ROOT/dashboard/node_modules" ]; then
  echo "installing dashboard dependencies"
  ( cd "$ROOT/dashboard" && npm ci )
fi
echo "starting the dashboard dev server"
( cd "$ROOT/dashboard" && exec npm run dev -- --host 127.0.0.1 --port 5173 ) &
wait_http "dashboard" "http://127.0.0.1:5173/"

echo
echo "AutoPulse is up"
echo "dashboard   http://localhost:5173"
echo "backend api http://localhost:8000/api/health"
echo "gateway     http://localhost:9090/metrics"
echo
echo "press control c to stop everything"

# Block until a child exits or the user interrupts. The trap handles teardown.
wait
