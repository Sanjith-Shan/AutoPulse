package main

import (
	"context"
	"errors"
	"fmt"
	"log/slog"
	"net"
	"time"
)

// maxDatagram bounds a single UDP read. The simulator packs one or more 21 byte
// records per datagram so 64 KiB comfortably holds the largest expected burst.
const maxDatagram = 64 * 1024

// Ingest terminates the simulator UDP stream. It is the single producer for the
// ring. It reads a datagram, splits it into records, stages them in the ring, and
// then drains the ring to the fanout. Keeping the ring owned by this one goroutine
// makes it a genuine single producer structure with no cross goroutine sharing, so
// the overwrite path stays correct without locks.
type Ingest struct {
	ring    *Ring
	fanout  *Fanout
	metrics *Metrics
	log     *slog.Logger
}

// NewIngest wires the listener to its ring, fanout, and metrics.
func NewIngest(ring *Ring, fanout *Fanout, m *Metrics, log *slog.Logger) *Ingest {
	return &Ingest{ring: ring, fanout: fanout, metrics: m, log: log}
}

// Serve listens for UDP datagrams until the context is cancelled. Read errors that
// are not caused by shutdown are returned wrapped. Malformed datagrams are counted
// and skipped rather than fatal because a bad sender must not take down ingest.
func (in *Ingest) Serve(ctx context.Context, addr string) error {
	var lc net.ListenConfig
	pc, err := lc.ListenPacket(ctx, "udp", addr)
	if err != nil {
		return fmt.Errorf("udp listen on %s: %w", addr, err)
	}

	// Closing the socket on cancellation unblocks ReadFrom so shutdown is prompt.
	go func() {
		<-ctx.Done()
		_ = pc.Close()
	}()

	buf := make([]byte, maxDatagram)
	for {
		n, _, err := pc.ReadFrom(buf)
		if err != nil {
			if ctx.Err() != nil {
				return nil
			}
			if errors.Is(err, net.ErrClosed) {
				return nil
			}
			return fmt.Errorf("udp read: %w", err)
		}
		// Timestamp arrival now so the latency histogram measures the in process
		// path from read to fanout publish, which is comparable across clocks.
		readAt := time.Now()
		in.handleDatagram(buf[:n], readAt)
	}
}

// handleDatagram splits one datagram into records and forwards them. A length that
// is not a multiple of the frame size means a framing error at the sender, so the
// whole datagram is rejected and counted.
func (in *Ingest) handleDatagram(data []byte, readAt time.Time) {
	if len(data) == 0 || len(data)%FrameSize != 0 {
		in.metrics.malformed.Add(1)
		return
	}

	for off := 0; off < len(data); off += FrameSize {
		var rec [FrameSize]byte
		copy(rec[:], data[off:off+FrameSize])

		// Decode only for metrics. The raw bytes are forwarded untouched so the
		// simulator timestamps survive the relay intact.
		if f, err := Decode(rec[:]); err == nil {
			_ = f.CANID
			_ = f.TimestampUS
		}
		in.metrics.framesReceived.Add(1)
		in.ring.Push(&rec)
	}

	// Drain everything staged into the ring and publish it. The ring drop counter
	// captures any records overwritten by a burst larger than the ring before we
	// got here.
	in.metrics.droppedRing.Store(in.ring.Dropped())
	for {
		rec, ok := in.ring.Pop()
		if !ok {
			break
		}
		in.fanout.Publish(&rec)
		in.metrics.ObserveLatency(time.Since(readAt))
	}
	in.metrics.ringDepth.Store(int64(in.ring.Len()))
}
