package main

import (
	"context"
	"errors"
	"fmt"
	"net"
	"net/http"
	"strconv"
	"strings"
	"sync/atomic"
	"time"
)

// histogramBounds are the upper bounds in seconds for the ingest latency
// histogram. They span sub microsecond to a few milliseconds because the measured
// interval is the in process time from datagram read to fanout publish, which is
// expected to be very small. The final +Inf bucket is implicit.
var histogramBounds = [9]float64{
	0.000001, 0.000005, 0.00001, 0.00005,
	0.0001, 0.0005, 0.001, 0.005, 0.01,
}

// Metrics holds all gateway counters and gauges. Counters use sync/atomic so the
// ingest and writer goroutines can update them without a lock. The registry lock
// lives in the Fanout, not here.
type Metrics struct {
	framesReceived  atomic.Uint64
	framesForwarded atomic.Uint64
	droppedRing     atomic.Uint64
	droppedSub      atomic.Uint64
	malformed       atomic.Uint64
	subscribers     atomic.Int64
	ringDepth       atomic.Int64

	// latency histogram, one atomic counter per bucket plus a sum in microseconds
	// kept as an integer so it stays lock free. We convert to seconds at scrape.
	latBuckets [len(histogramBounds)]atomic.Uint64
	latInf     atomic.Uint64
	latCount   atomic.Uint64
	latSumUS   atomic.Uint64
}

// NewMetrics returns a zeroed metric set.
func NewMetrics() *Metrics {
	return &Metrics{}
}

// ObserveLatency records one ingest latency sample. The sample is the duration
// from datagram read to fanout publish, which is why we take a time.Duration.
func (m *Metrics) ObserveLatency(d time.Duration) {
	s := d.Seconds()
	placed := false
	for i, b := range histogramBounds {
		if s <= b {
			m.latBuckets[i].Add(1)
			placed = true
			break
		}
	}
	if !placed {
		m.latInf.Add(1)
	}
	m.latCount.Add(1)
	if d > 0 {
		m.latSumUS.Add(uint64(d.Microseconds()))
	}
}

// write renders the full metric set in Prometheus text exposition format. We
// build it by hand to keep the gateway free of external dependencies.
func (m *Metrics) write(sb *strings.Builder) {
	writeCounter(sb, "autopulse_gateway_frames_received_total",
		"Total UDP frames accepted from the simulator.", m.framesReceived.Load())
	writeCounter(sb, "autopulse_gateway_frames_forwarded_total",
		"Total frames handed to at least one subscriber queue.", m.framesForwarded.Load())

	sb.WriteString("# HELP autopulse_gateway_frames_dropped_total Frames dropped, labelled by reason.\n")
	sb.WriteString("# TYPE autopulse_gateway_frames_dropped_total counter\n")
	fmt.Fprintf(sb, "autopulse_gateway_frames_dropped_total{reason=\"ring\"} %d\n", m.droppedRing.Load())
	fmt.Fprintf(sb, "autopulse_gateway_frames_dropped_total{reason=\"subscriber\"} %d\n", m.droppedSub.Load())

	writeCounter(sb, "autopulse_gateway_malformed_datagrams_total",
		"Datagrams whose length was not a multiple of the frame size.", m.malformed.Load())

	writeGauge(sb, "autopulse_gateway_subscribers",
		"Currently registered TCP subscribers.", float64(m.subscribers.Load()))
	writeGauge(sb, "autopulse_gateway_ring_depth",
		"Records currently buffered in the ingest ring.", float64(m.ringDepth.Load()))

	sb.WriteString("# HELP autopulse_gateway_ingest_latency_seconds Seconds from datagram read to fanout publish.\n")
	sb.WriteString("# TYPE autopulse_gateway_ingest_latency_seconds histogram\n")
	var cumulative uint64
	for i, b := range histogramBounds {
		cumulative += m.latBuckets[i].Load()
		fmt.Fprintf(sb, "autopulse_gateway_ingest_latency_seconds_bucket{le=\"%s\"} %d\n",
			strconv.FormatFloat(b, 'g', -1, 64), cumulative)
	}
	cumulative += m.latInf.Load()
	fmt.Fprintf(sb, "autopulse_gateway_ingest_latency_seconds_bucket{le=\"+Inf\"} %d\n", cumulative)
	sumSeconds := float64(m.latSumUS.Load()) / 1e6
	fmt.Fprintf(sb, "autopulse_gateway_ingest_latency_seconds_sum %s\n",
		strconv.FormatFloat(sumSeconds, 'g', -1, 64))
	fmt.Fprintf(sb, "autopulse_gateway_ingest_latency_seconds_count %d\n", m.latCount.Load())
}

func writeCounter(sb *strings.Builder, name, help string, v uint64) {
	fmt.Fprintf(sb, "# HELP %s %s\n", name, help)
	fmt.Fprintf(sb, "# TYPE %s counter\n", name)
	fmt.Fprintf(sb, "%s %d\n", name, v)
}

func writeGauge(sb *strings.Builder, name, help string, v float64) {
	fmt.Fprintf(sb, "# HELP %s %s\n", name, help)
	fmt.Fprintf(sb, "# TYPE %s gauge\n", name)
	fmt.Fprintf(sb, "%s %s\n", name, strconv.FormatFloat(v, 'g', -1, 64))
}

// Render returns the metric set as a Prometheus text page.
func (m *Metrics) Render() string {
	var sb strings.Builder
	m.write(&sb)
	return sb.String()
}

// ServeMetrics starts the metrics and health HTTP server and blocks until the
// context is cancelled. It returns an error wrapping the underlying cause unless
// the shutdown was clean.
func ServeMetrics(ctx context.Context, addr string, m *Metrics) error {
	mux := http.NewServeMux()
	mux.HandleFunc("/metrics", func(w http.ResponseWriter, _ *http.Request) {
		w.Header().Set("Content-Type", "text/plain; version=0.0.4; charset=utf-8")
		_, _ = w.Write([]byte(m.Render()))
	})
	mux.HandleFunc("/healthz", func(w http.ResponseWriter, _ *http.Request) {
		w.WriteHeader(http.StatusOK)
		_, _ = w.Write([]byte("ok\n"))
	})

	srv := &http.Server{
		Addr:              addr,
		Handler:           mux,
		ReadHeaderTimeout: 5 * time.Second,
	}

	// A dedicated listener lets us fail fast on a bound port instead of inside
	// the goroutine where the error would be hard to surface.
	ln, err := net.Listen("tcp", addr)
	if err != nil {
		return fmt.Errorf("metrics listen on %s: %w", addr, err)
	}

	errc := make(chan error, 1)
	go func() {
		errc <- srv.Serve(ln)
	}()

	select {
	case <-ctx.Done():
		shutCtx, cancel := context.WithTimeout(context.Background(), 2*time.Second)
		defer cancel()
		if err := srv.Shutdown(shutCtx); err != nil {
			return fmt.Errorf("metrics shutdown: %w", err)
		}
		return nil
	case err := <-errc:
		if errors.Is(err, http.ErrServerClosed) {
			return nil
		}
		return fmt.Errorf("metrics serve: %w", err)
	}
}
