# AutoPulse benchmarks

Two benchmarks measure the parts of AutoPulse where speed matters. The Python
benchmark measures how fast the decoder turns wire bytes into named signals. The
Go benchmark measures how long a frame spends inside the gateway. Both write real
measured numbers. Nothing here is hardcoded.

Everything is a single host loopback measurement. Each benchmark runs on one
machine over the local interface. Read the numbers as a floor on what the code
can do, not as a prediction of behaviour over a real network.

## Run everything

```
bash bench/run_all.sh
```

The runner measures the machine spec, runs both benchmarks, and writes
bench/results.md with a table. If a component is not built yet it reports which
one and exits non zero instead of writing a fake result. It reuses a gateway that
is already running on the default ports, otherwise it builds and starts one for
the duration of the run and stops it afterward.

## Decoder benchmark

```
python3 bench/bench_decode.py
```

It builds a batch of 21 byte wire records that cycle through the twelve real
message ids, then decodes them through decoder.FrameDecoder.

It reports two kinds of number.

Bulk throughput times the decode of the whole batch in one tight loop, then
divides. This carries almost no per iteration measurement overhead, so the frames
per second and the per frame nanosecond figure are the honest cost of a decode.
It runs five measured trials plus one discarded warmup and reports the median.

Per call latency times each decode separately with perf_counter_ns and reports
p50, p95, and p99 from a numpy percentile over the per call samples. At this
granularity a single clock read costs tens of nanoseconds, which is a real
fraction of one decode, so these percentiles run high and skewed by the
measurement. They are reported to be explicit about that bias. For the true cost
of a decode use the bulk per frame number.

Useful flags are --count, --trials, --latency-samples, and --dbc.

## Gateway benchmark

```
go run bench/bench_gateway.go
```

It subscribes to the gateway TCP fanout, then sends UDP datagrams at a target
rate. Each datagram carries its own send time in the record timestamp field, so
when the record returns over the fanout the latency is the current monotonic
clock minus that field. Because send and receive share one clock on one host the
subtraction needs no clock synchronisation.

It reports p50, p95, p99, and max end to end latency, and the drop count read
from the gateway /metrics endpoint. Leading records are treated as warmup and
excluded so setup does not pollute the tail.

Useful flags are -count, -rate, -warmup, -udp, -fanout, and -metrics. The gateway
must be running. The run_all script starts one for you if none is up.

## What the numbers mean

Decoder throughput tells you how many frames per second one core can decode. At
the platform frame rate of a few thousand frames per second the decoder has a
wide margin.

Gateway latency tells you the added delay from passing a frame through the
gateway ring buffer and fanout. The drop count tells you whether any subscriber
fell behind and shed frames, which is the backpressure path working as designed.
