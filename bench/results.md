# Benchmark results

These are single host loopback measurements. The simulator, the gateway, and the benchmark
client all run on the same machine, so the network path is the loopback interface and the numbers
reflect software cost rather than a real network. They are meant to show that the pipeline sustains
its target load with headroom, not to model production latency across hosts.

## Machine

- CPU Apple M3 Pro
- Cores 12
- Memory 18 GB
- OS macOS 26.5.1

## Frame decode (bench/bench_decode.py)

The Python decoder parsing 21 byte wire records against the DBC and producing physical signal values.

| Metric | Value |
|---|---|
| Bulk throughput | 118,005 frames per second |
| Bulk cost per frame | 8474 ns |
| Per call p50 | 8500 ns |
| Per call p99 | 16209 ns |

The bulk number is the honest one. The per call figures pay a clock read on every sample and so
read high at this granularity.

## Gateway fanout (bench/bench_gateway.go)

The Go gateway terminating UDP, ring buffering, and fanning out to a TCP subscriber. End to end is
the time from datagram send to receipt on the fanout, measured with one monotonic clock.

| Metric | Value |
|---|---|
| Target rate | 40,000 datagrams per second |
| Achieved rate | 38,046 datagrams per second |
| Frames sent | 100,000 |
| Frames received | 100,000 |
| Dropped | 0 |
| p50 | 846 us |
| p95 | 1592 us |
| p99 | 1705 us |
| max | 5569 us |

At more than 38000 frames per second the gateway dropped nothing. The live simulator produces about
550 frames per second across all ECUs, so the gateway runs at well under one percent of the load at
which it was measured here.
