package main

import (
	"bufio"
	"context"
	"errors"
	"fmt"
	"io"
	"log/slog"
	"net"
	"sync"
	"sync/atomic"
	"time"
)

// flushEvery bounds how long a record can wait in a subscriber write buffer. A
// small value keeps latency low while still letting us batch syscalls.
const flushEvery = 5 * time.Millisecond

// flushRecords forces a flush once this many records have accumulated so a busy
// subscriber does not wait the full flush interval.
const flushRecords = 64

// subscriber is one connected backend. Each has its own bounded queue and its own
// writer goroutine. The queue is the isolation boundary. A publisher never blocks
// on it because sends are non blocking, so a stalled subscriber only fills its own
// queue and then loses frames it counts, without touching ingest or its peers.
type subscriber struct {
	id      uint64
	w       io.WriteCloser
	ch      chan [FrameSize]byte
	dropped atomic.Uint64
	closer  sync.Once
}

// Fanout owns the subscriber registry and the per subscriber queues. The registry
// is guarded by an RWMutex that publishers hold in read mode, which lets many
// publishes proceed while only registration and removal take the write lock.
type Fanout struct {
	mu       sync.RWMutex
	subs     map[uint64]*subscriber
	nextID   uint64
	subQueue int
	metrics  *Metrics
	log      *slog.Logger
}

// NewFanout builds an empty registry. subQueue is the per subscriber queue depth
// in frames.
func NewFanout(subQueue int, m *Metrics, log *slog.Logger) *Fanout {
	if subQueue < 1 {
		subQueue = 1
	}
	return &Fanout{
		subs:     make(map[uint64]*subscriber),
		subQueue: subQueue,
		metrics:  m,
		log:      log,
	}
}

// Publish hands one record to every subscriber using a non blocking send. It must
// stay off any blocking path. When a subscriber queue is full the record is
// dropped for that subscriber and counted, and the loop continues so one slow
// consumer cannot delay delivery to the others or stall the caller. It returns
// true when at least one subscriber accepted the record.
func (f *Fanout) Publish(rec *[FrameSize]byte) bool {
	f.mu.RLock()
	defer f.mu.RUnlock()
	delivered := false
	for _, s := range f.subs {
		select {
		case s.ch <- *rec:
			delivered = true
		default:
			s.dropped.Add(1)
			f.metrics.droppedSub.Add(1)
		}
	}
	if delivered {
		f.metrics.framesForwarded.Add(1)
	}
	return delivered
}

// addSubscriber registers a writer and starts its writer goroutine. It is used by
// both the TCP accept path and tests. Taking an io.WriteCloser keeps the queue and
// isolation logic independent of the network.
func (f *Fanout) addSubscriber(ctx context.Context, w io.WriteCloser) *subscriber {
	f.mu.Lock()
	f.nextID++
	s := &subscriber{
		id: f.nextID,
		w:  w,
		ch: make(chan [FrameSize]byte, f.subQueue),
	}
	f.subs[s.id] = s
	f.mu.Unlock()

	f.metrics.subscribers.Add(1)
	go f.writeLoop(ctx, s)
	return s
}

// deregister removes a subscriber and closes its writer exactly once. Removal
// takes the write lock so no publisher can hold a reference to the queue while it
// is being retired. The queue is never closed because publishers may still hold a
// read lock and a send on a closed channel would panic. Dropping the reference
// lets the runtime reclaim it instead.
func (f *Fanout) deregister(s *subscriber) {
	f.mu.Lock()
	if _, ok := f.subs[s.id]; ok {
		delete(f.subs, s.id)
		f.metrics.subscribers.Add(-1)
	}
	f.mu.Unlock()

	s.closer.Do(func() {
		if err := s.w.Close(); err != nil {
			f.log.Debug("subscriber close", "id", s.id, "err", err)
		}
	})
}

// writeLoop drains one subscriber queue into its writer with buffered, batched
// writes. It flushes when flushRecords records accumulate or every flushEvery,
// whichever comes first. Any write error retires the subscriber cleanly. This
// goroutine is the only reader of the queue.
func (f *Fanout) writeLoop(ctx context.Context, s *subscriber) {
	defer f.deregister(s)

	bw := bufio.NewWriterSize(s.w, FrameSize*flushRecords)
	ticker := time.NewTicker(flushEvery)
	defer ticker.Stop()

	pending := 0
	flush := func() error {
		if pending == 0 {
			return nil
		}
		if err := bw.Flush(); err != nil {
			return fmt.Errorf("flush subscriber %d: %w", s.id, err)
		}
		pending = 0
		return nil
	}

	for {
		select {
		case <-ctx.Done():
			_ = flush()
			return
		case rec := <-s.ch:
			if _, err := bw.Write(rec[:]); err != nil {
				f.log.Debug("subscriber write", "id", s.id, "err", err)
				return
			}
			pending++
			if pending >= flushRecords {
				if err := flush(); err != nil {
					f.log.Debug("subscriber flush", "id", s.id, "err", err)
					return
				}
			}
		case <-ticker.C:
			if err := flush(); err != nil {
				f.log.Debug("subscriber flush", "id", s.id, "err", err)
				return
			}
		}
	}
}

// Serve accepts TCP subscribers until the context is cancelled. Each accepted
// connection becomes a subscriber with its own queue and writer goroutine.
func (f *Fanout) Serve(ctx context.Context, addr string) error {
	var lc net.ListenConfig
	ln, err := lc.Listen(ctx, "tcp", addr)
	if err != nil {
		return fmt.Errorf("fanout listen on %s: %w", addr, err)
	}

	// Closing the listener on cancellation unblocks Accept so shutdown returns
	// promptly instead of waiting for the next connection.
	go func() {
		<-ctx.Done()
		_ = ln.Close()
	}()

	for {
		conn, err := ln.Accept()
		if err != nil {
			if ctx.Err() != nil {
				return nil
			}
			if errors.Is(err, net.ErrClosed) {
				return nil
			}
			return fmt.Errorf("fanout accept: %w", err)
		}
		f.log.Info("subscriber connected", "remote", conn.RemoteAddr().String())
		f.addSubscriber(ctx, conn)
	}
}
