# AutoPulse ingest gateway

## What it does

The gateway sits between the C++ CAN simulator and the Python backend. It terminates
the simulator UDP frame stream, timestamps arrival, buffers records into a fixed
capacity ring, and fans the 21 byte records out to N TCP subscribers.

## Why it exists

The simulator produces bursty traffic and the backend can be slow or can stall. The
gateway exists to absorb those bursts and to guarantee that one slow subscriber can
never stall ingest or block the other subscribers. That isolation property is the
reason this service is its own process rather than a library call inside the backend.

Isolation is real in the code, not just asserted in prose. Each subscriber owns a
bounded channel. Publishing does a non blocking send. When a subscriber channel is
full the record is dropped for that subscriber and counted, and the publisher moves
on. The ingest goroutine never waits on a subscriber. See fanout_test.go for the
test that proves it.

## Wire format

Every record is 21 bytes, packed little endian, matching the project contract.

```
offset 0   uint32  can_id        (LE)
offset 4   uint8   dlc           (0..8)
offset 5   uint8   data[8]
offset 13  uint64  timestamp_us  (LE)
```

The gateway decodes the CAN id and timestamp only for metrics. It forwards the raw
21 bytes untouched so the simulator timestamps survive the relay.

## How to run

```
export PATH=/opt/homebrew/bin:$PATH
cd gateway
go run . -udp-port 9000 -fanout-port 9100 -metrics-port 9090 -ring-size 65536 -sub-queue 8192 -log-level info
```

Flags and their defaults.

```
-udp-port      9000    listen for simulator frames
-fanout-port   9100    TCP listen for backend subscribers
-metrics-port  9090    HTTP metrics and health
-ring-size     65536   ring capacity in frames
-sub-queue     8192    per subscriber queue depth in frames
-log-level     info    debug, info, warn, or error
```

Send SIGINT or SIGTERM to shut down. The gateway cancels its shared context, closes
listeners, drains, and exits within two seconds.

## Data flow

Ingest reads UDP datagrams up to 64 KiB. Each datagram must be a multiple of 21
bytes. A datagram whose length is not a multiple of 21 is rejected and counted as
malformed rather than causing a panic. Valid datagrams are split into records,
staged in the single producer ring, and drained to the fanout. When a burst is
larger than the ring the oldest records are overwritten and counted as ring drops.

Each subscriber has its own writer goroutine that does buffered writes. It flushes
every 5 ms or once 64 records accumulate, whichever comes first. This amortises
syscalls without adding meaningful latency. A write error deregisters the
subscriber cleanly.

## Metrics

The metrics page is served on the metrics port at /metrics in Prometheus text
format, written by hand with no external dependencies. A liveness endpoint is served
at /healthz.

```
autopulse_gateway_frames_received_total
autopulse_gateway_frames_forwarded_total
autopulse_gateway_frames_dropped_total     (labelled by reason, ring or subscriber)
autopulse_gateway_malformed_datagrams_total
autopulse_gateway_subscribers
autopulse_gateway_ring_depth
autopulse_gateway_ingest_latency_seconds   (histogram)
```

The latency histogram measures the in process time from datagram read to fanout
publish. Arrival minus frame timestamp is not meaningful across clocks, so that
cross clock difference is deliberately not measured.

## Design notes

Counters use sync/atomic so the hot path takes no lock. The only lock is the
subscriber registry, guarded by an RWMutex that publishers hold in read mode. This
lets many publishes proceed together while only registration and removal take the
write lock.

## Style rules

This package uses standard library only, with zero external dependencies. All prose
in comments, doc comments, and this README avoids em dashes, colons, and semicolons.
Comments explain why a thing is done rather than narrating the next line.

## Tests

```
export PATH=/opt/homebrew/bin:$PATH
cd gateway
gofmt -l . && go vet ./... && go test ./... -race -count=1
```

frame_test.go round trips records and rejects short buffers. ring_test.go covers
wraparound and the overwrite drop counter. fanout_test.go proves a slow subscriber
does not block a fast one.
