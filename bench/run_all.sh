#!/usr/bin/env bash
#
# Runs the AutoPulse benchmarks and writes bench/results.md.
#
# It runs the decoder benchmark and the gateway benchmark, captures the real
# numbers each one measures, and records the machine spec so the results are
# reproducible. It never invents a number. If a component is not built yet the
# script says which one and exits non zero rather than writing a fake result.
#
# Every number here is a single host loopback measurement. It is a floor on what
# the code can do, not a prediction of behaviour over a real network.

set -euo pipefail

BENCH_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$BENCH_DIR/.." && pwd)"
RESULTS="$BENCH_DIR/results.md"

fail() {
  echo "run_all stopped. $1" >&2
  exit 1
}

echo "AutoPulse benchmark runner"
echo "working from $ROOT"
echo

# ---------------------------------------------------------------------------
# Machine spec. This lands in results.md so a reader can judge the numbers.
# ---------------------------------------------------------------------------
UNAME_ALL="$(uname -a)"
if command -v sysctl >/dev/null 2>&1 && sysctl -n machdep.cpu.brand_string >/dev/null 2>&1; then
  CPU_BRAND="$(sysctl -n machdep.cpu.brand_string)"
  CORES="$(sysctl -n hw.ncpu)"
elif [ -r /proc/cpuinfo ]; then
  CPU_BRAND="$(grep -m1 'model name' /proc/cpuinfo | cut -d: -f2 | sed 's/^ *//')"
  CORES="$(grep -c '^processor' /proc/cpuinfo)"
else
  CPU_BRAND="unknown"
  CORES="unknown"
fi

# ---------------------------------------------------------------------------
# Decoder benchmark. Pure Python, so it runs whenever the decoder is present.
# ---------------------------------------------------------------------------
echo "running the decoder benchmark"
command -v python3 >/dev/null 2>&1 || fail "python3 is not installed, cannot run the decoder benchmark"

set +e
DECODE_OUT="$(python3 "$BENCH_DIR/bench_decode.py" 2>&1)"
DECODE_RC=$?
set -e
echo "$DECODE_OUT"
echo
[ $DECODE_RC -eq 0 ] || fail "the decoder benchmark failed. The decoder package may not be built yet"

DECODE_LINE="$(printf '%s\n' "$DECODE_OUT" | grep '^RESULT_DECODE' || true)"
[ -n "$DECODE_LINE" ] || fail "the decoder benchmark produced no result line"

get() { printf '%s\n' "$1" | tr ' ' '\n' | grep "^$2=" | cut -d= -f2; }

D_FPS="$(get "$DECODE_LINE" throughput_fps)"
D_NSPF="$(get "$DECODE_LINE" bulk_ns_per_frame)"
D_P50="$(get "$DECODE_LINE" percall_p50_ns)"
D_P95="$(get "$DECODE_LINE" percall_p95_ns)"
D_P99="$(get "$DECODE_LINE" percall_p99_ns)"

# ---------------------------------------------------------------------------
# Gateway benchmark. Needs Go and a running gateway. We start one if none is up.
# ---------------------------------------------------------------------------
echo "running the gateway benchmark"
command -v go >/dev/null 2>&1 || fail "go is not installed, cannot run the gateway benchmark"

METRICS_HOST="127.0.0.1:9090"
STARTED_GATEWAY=""
GATEWAY_PID=""

cleanup() {
  if [ -n "$GATEWAY_PID" ] && kill -0 "$GATEWAY_PID" 2>/dev/null; then
    kill "$GATEWAY_PID" 2>/dev/null || true
    wait "$GATEWAY_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT

# Reuse a gateway that is already answering, otherwise build and start one.
if curl -fsS "http://$METRICS_HOST/healthz" >/dev/null 2>&1; then
  echo "found a gateway already answering on $METRICS_HOST"
else
  echo "no gateway is up, building and starting one from $ROOT/gateway"
  [ -f "$ROOT/gateway/go.mod" ] || fail "gateway source is not present at $ROOT/gateway, it may still be in progress"

  TMP="$(mktemp -d)"
  if ! ( cd "$ROOT/gateway" && go build -o "$TMP/gateway" . ) 2>"$TMP/build.log"; then
    cat "$TMP/build.log" >&2
    fail "the gateway did not build, it may still be in progress"
  fi

  "$TMP/gateway" --udp-port 9000 --fanout-port 9100 --metrics-port 9090 >"$TMP/gateway.log" 2>&1 &
  GATEWAY_PID=$!
  STARTED_GATEWAY="yes"

  # Poll for health rather than sleeping blindly.
  ready=""
  for _ in $(seq 1 50); do
    if curl -fsS "http://$METRICS_HOST/healthz" >/dev/null 2>&1; then
      ready="yes"
      break
    fi
    if ! kill -0 "$GATEWAY_PID" 2>/dev/null; then
      cat "$TMP/gateway.log" >&2
      fail "the gateway exited during startup"
    fi
    sleep 0.2
  done
  [ -n "$ready" ] || fail "the gateway did not become healthy in time"
  echo "gateway is up with pid $GATEWAY_PID"
fi

# Build and run the gateway benchmark.
GTMP="$(mktemp -d)"
if ! ( cd "$BENCH_DIR" && go build -o "$GTMP/bench_gateway" . ) 2>"$GTMP/build.log"; then
  cat "$GTMP/build.log" >&2
  fail "the gateway benchmark did not build"
fi

set +e
GATEWAY_OUT="$("$GTMP/bench_gateway" -metrics "$METRICS_HOST" 2>&1)"
GATEWAY_RC=$?
set -e
echo "$GATEWAY_OUT"
echo
[ $GATEWAY_RC -eq 0 ] || fail "the gateway benchmark failed to complete"

GATEWAY_LINE="$(printf '%s\n' "$GATEWAY_OUT" | grep '^RESULT_GATEWAY' || true)"
[ -n "$GATEWAY_LINE" ] || fail "the gateway benchmark produced no result line"

G_P50="$(get "$GATEWAY_LINE" p50_us)"
G_P95="$(get "$GATEWAY_LINE" p95_us)"
G_P99="$(get "$GATEWAY_LINE" p99_us)"
G_MAX="$(get "$GATEWAY_LINE" max_us)"
G_DROP="$(get "$GATEWAY_LINE" dropped)"

# ---------------------------------------------------------------------------
# Write results.md. Every value here came from a measured run above.
# ---------------------------------------------------------------------------
NOW="$(date -u '+%Y-%m-%d %H:%M:%S UTC')"

{
  echo "# AutoPulse benchmark results"
  echo
  echo "Generated $NOW."
  echo
  echo "These are single host loopback numbers. Both benchmarks run on one"
  echo "machine over the local interface, so they measure the floor of what the"
  echo "code can do rather than behaviour across a real network."
  echo
  echo "## Machine"
  echo
  echo "| field | value |"
  echo "| --- | --- |"
  echo "| cpu | $CPU_BRAND |"
  echo "| cores | $CORES |"
  echo "| uname | $UNAME_ALL |"
  echo
  echo "## Decoder throughput"
  echo
  echo "Bulk throughput times the whole batch in one loop, so it carries almost"
  echo "no measurement overhead. Prefer the per frame figure as the true cost of"
  echo "a decode."
  echo
  echo "| metric | value |"
  echo "| --- | --- |"
  echo "| throughput | $D_FPS frames per second |"
  echo "| per frame, bulk | $D_NSPF ns |"
  echo
  echo "The per call percentiles below time each decode separately. Each sample"
  echo "pays a clock read of tens of nanoseconds, so these run high. They are"
  echo "reported for honesty about measurement bias, not as the real decode cost."
  echo
  echo "| percentile | per call latency |"
  echo "| --- | --- |"
  echo "| p50 | $D_P50 ns |"
  echo "| p95 | $D_P95 ns |"
  echo "| p99 | $D_P99 ns |"
  echo
  echo "## Gateway end to end latency"
  echo
  echo "Time from a UDP datagram entering the gateway to the same record leaving"
  echo "the TCP fanout, measured with one monotonic clock on one host. Warmup"
  echo "records are excluded. The drop count is read from the gateway metrics."
  echo
  echo "| metric | value |"
  echo "| --- | --- |"
  echo "| p50 | $G_P50 us |"
  echo "| p95 | $G_P95 us |"
  echo "| p99 | $G_P99 us |"
  echo "| max | $G_MAX us |"
  echo "| dropped | $G_DROP |"
} > "$RESULTS"

echo "wrote $RESULTS"
