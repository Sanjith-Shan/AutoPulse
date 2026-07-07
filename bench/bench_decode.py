#!/usr/bin/env python3
"""Decode throughput and latency benchmark for decoder.FrameDecoder.

This decodes a batch of pre generated 21 byte wire records and reports two very
different kinds of number.

The bulk throughput number times the decode of the whole batch in one tight loop
and divides. It carries almost no per iteration measurement overhead, so it is
the honest figure for how fast the decoder actually runs.

The per call latency percentiles time each decode individually with
perf_counter_ns. At this granularity the clock read itself costs on the order of
tens of nanoseconds, which is a real fraction of a single decode. Those p50, p95,
and p99 numbers therefore run high and skewed by the measurement, and we say so
in the output. We report them anyway because being explicit about measurement
bias is more useful than hiding it.

No result is hardcoded. Everything printed is measured on the machine that runs
this script.
"""

from __future__ import annotations

import argparse
import os
import random
import statistics
import struct
import sys
import time
from pathlib import Path

import numpy as np

# Make the repository root importable so the decoder package resolves whether the
# script runs from bench or from the repo root.
REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT))

try:
    from decoder import FrameDecoder, parse_dbc
except Exception as exc:  # pragma: no cover - surfaced to the runner
    print(f"ERROR could not import the decoder package. {exc}", file=sys.stderr)
    sys.exit(2)

# Wire record layout from the interface contract. A little endian uint32 id, one
# dlc byte, eight payload bytes, then a little endian uint64 timestamp. This is
# the same 21 byte layout the decoder parses, defined here so the benchmark does
# not depend on a private symbol from the decoder package.
WIRE_STRUCT = struct.Struct("<IB8sQ")
assert WIRE_STRUCT.size == 21, "wire record must be 21 bytes"


def default_dbc() -> Path:
    """Return the DBC path from the environment or the contract default."""
    env = os.environ.get("DBC_PATH")
    if env:
        return Path(env)
    return REPO_ROOT / "dbc" / "autopulse_ev.dbc"


def build_records(dbc_path: Path, count: int, seed: int) -> list[bytes]:
    """Create count wire records that cycle through the real message ids.

    Payload bytes are pseudo random but deterministic for a given seed. The
    decoder walks every signal in a message regardless of payload content, so
    random bytes exercise the full bit extraction path for each of the twelve
    messages.
    """
    rng = random.Random(seed)
    dbc = parse_dbc(dbc_path)
    ids = [m.frame_id for m in dbc.messages]
    if not ids:
        raise RuntimeError("the DBC defines no messages to benchmark")

    records: list[bytes] = []
    for i in range(count):
        can_id = ids[i % len(ids)]
        payload = bytes(rng.getrandbits(8) for _ in range(8))
        timestamp_us = i * 1000
        records.append(WIRE_STRUCT.pack(can_id, 8, payload, timestamp_us))
    return records


def bulk_trial(decoder: FrameDecoder, records: list[bytes]) -> int:
    """Decode the whole batch once and return the elapsed nanoseconds."""
    decode = decoder.decode_wire
    start = time.perf_counter_ns()
    for record in records:
        decode(record)
    return time.perf_counter_ns() - start


def per_call_timings(decoder: FrameDecoder, records: list[bytes]) -> np.ndarray:
    """Time each decode individually and return an array of nanosecond samples."""
    decode = decoder.decode_wire
    perf = time.perf_counter_ns
    samples = np.empty(len(records), dtype=np.int64)
    for i, record in enumerate(records):
        t0 = perf()
        decode(record)
        samples[i] = perf() - t0
    return samples


def main() -> int:
    parser = argparse.ArgumentParser(description="decoder throughput and latency benchmark")
    parser.add_argument("--count", type=int, default=200_000, help="records per trial")
    parser.add_argument("--trials", type=int, default=5, help="measured bulk trials")
    parser.add_argument("--latency-samples", type=int, default=50_000,
                        help="records timed individually for percentiles")
    parser.add_argument("--seed", type=int, default=1234, help="payload generator seed")
    parser.add_argument("--dbc", type=Path, default=None, help="path to the DBC file")
    args = parser.parse_args()

    dbc_path = args.dbc or default_dbc()
    if not dbc_path.exists():
        print(f"ERROR DBC file not found at {dbc_path}", file=sys.stderr)
        return 2

    decoder = FrameDecoder(dbc_path)
    records = build_records(dbc_path, args.count, args.seed)

    # Sanity check that decoding actually produces frames before we time anything.
    decoded = decoder.decode_wire(records[0])
    if decoded is None:
        print("ERROR the first record decoded to None, ids may not match the DBC", file=sys.stderr)
        return 2

    # One warmup trial that we discard. It pays the import, allocation, and cache
    # warming costs so the measured trials see a steady state.
    bulk_trial(decoder, records)

    trial_ns = [bulk_trial(decoder, records) for _ in range(args.trials)]
    median_ns = statistics.median(trial_ns)
    ns_per_frame = median_ns / args.count
    frames_per_sec = args.count / (median_ns / 1e9)

    # Per call latency on a subset. A smaller subset keeps the timing array small
    # while still giving stable percentiles.
    lat_count = min(args.latency_samples, args.count)
    samples = per_call_timings(decoder, records[:lat_count])
    p50 = float(np.percentile(samples, 50))
    p95 = float(np.percentile(samples, 95))
    p99 = float(np.percentile(samples, 99))

    print("decoder decode benchmark")
    print(f"  dbc file            {dbc_path}")
    print(f"  records per trial   {args.count}")
    print(f"  measured trials     {args.trials} plus one discarded warmup")
    print()
    print("bulk throughput, the honest number with negligible timing overhead")
    print(f"  median trial time   {median_ns / 1e6:.3f} ms")
    print(f"  throughput          {frames_per_sec:,.0f} frames per second")
    print(f"  per frame           {ns_per_frame:.1f} ns per frame")
    print()
    print("per call latency, biased high because each sample pays a clock read")
    print(f"  samples timed       {lat_count}")
    print(f"  p50                 {p50:.1f} ns")
    print(f"  p95                 {p95:.1f} ns")
    print(f"  p99                 {p99:.1f} ns")
    print("  note the per call figures include perf_counter_ns overhead of tens")
    print("  of nanoseconds per call. Prefer the bulk per frame number above for")
    print("  a true cost of decode.")
    print()

    # A single machine readable line the runner parses to build the results table.
    print(
        "RESULT_DECODE "
        f"throughput_fps={frames_per_sec:.0f} "
        f"bulk_ns_per_frame={ns_per_frame:.2f} "
        f"percall_p50_ns={p50:.1f} "
        f"percall_p95_ns={p95:.1f} "
        f"percall_p99_ns={p99:.1f}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
