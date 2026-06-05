package main

import (
	"context"
	"io"
	"log/slog"
	"sync"
	"sync/atomic"
	"testing"
	"time"
)

// countingWriter is a fast, never blocking sink. It records how many bytes it has
// been handed so a test can confirm a subscriber received every frame.
type countingWriter struct {
	bytes atomic.Int64
}

func (c *countingWriter) Write(p []byte) (int, error) {
	c.bytes.Add(int64(len(p)))
	return len(p), nil
}

func (c *countingWriter) Close() error { return nil }

func (c *countingWriter) records() int64 { return c.bytes.Load() / FrameSize }

// blockedWriter models a stalled backend. Every Write blocks until the gate is
// released, which is how a slow consumer is simulated. Releasing lets the writer
// goroutine drain and exit so the test leaves nothing wedged.
type blockedWriter struct {
	gate chan struct{}
	once sync.Once
}

func newBlockedWriter() *blockedWriter {
	return &blockedWriter{gate: make(chan struct{})}
}

func (b *blockedWriter) Write(p []byte) (int, error) {
	<-b.gate
	return len(p), nil
}

func (b *blockedWriter) Close() error {
	b.release()
	return nil
}

func (b *blockedWriter) release() {
	b.once.Do(func() { close(b.gate) })
}

func testLogger() *slog.Logger {
	return slog.New(slog.NewTextHandler(io.Discard, nil))
}

// TestSlowSubscriberDoesNotBlockFast is the core isolation proof. A fast subscriber
// and a deliberately blocked subscriber share one fanout. We publish far more than
// the queue depth. The fast subscriber must receive every frame, the slow one must
// have dropped frames, and every Publish call must return promptly.
func TestSlowSubscriberDoesNotBlockFast(t *testing.T) {
	const subQueue = 1024
	const total = 4096 // well above subQueue plus the writer batch size

	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()

	m := NewMetrics()
	f := NewFanout(subQueue, m, testLogger())

	fast := &countingWriter{}
	slow := newBlockedWriter()

	fastSub := f.addSubscriber(ctx, fast)
	slowSub := f.addSubscriber(ctx, slow)

	// Publish the burst. The property under test is that the stalled subscriber never
	// stalls a Publish and never causes the healthy subscriber to lose frames. It is
	// not that a producer can never outrun a consumer, which is a separate and
	// unavoidable truth for any bounded queue. To keep those two concerns apart the
	// producer paces itself to the fast subscriber so the fast bounded queue never
	// overflows for reasons unrelated to the stalled peer. The pacing waits only on the
	// fast subscriber and never on the stalled one, and it is bounded by a deadline so a
	// genuinely stuck fast writer would fail the test rather than hang it. Per Publish
	// latency is measured separately so the pacing sleeps do not mask a blocking send.
	var rec [FrameSize]byte
	var maxPublish time.Duration
	for i := 0; i < total; i++ {
		rec[0] = byte(i)
		rec[1] = byte(i >> 8)
		t0 := time.Now()
		f.Publish(&rec)
		if d := time.Since(t0); d > maxPublish {
			maxPublish = d
		}
		// Every half queue depth, let the fast writer drain back below the buffer bound
		// so its backlog stays well under subQueue. The stalled subscriber is never
		// waited on, so its queue still overflows and drops.
		if i%(subQueue/2) == subQueue/2-1 {
			target := int64(i + 1 - subQueue/2)
			drainBy := time.Now().Add(500 * time.Millisecond)
			for fast.records() < target && time.Now().Before(drainBy) {
				time.Sleep(time.Millisecond)
			}
		}
	}

	// Assertion 1. No single Publish blocked on the stalled subscriber. A non blocking
	// send returns in microseconds, so a generous millisecond scale bound still fails
	// hard if a publish ever waited on the blocked writer.
	if maxPublish > 50*time.Millisecond {
		t.Fatalf("slowest publish took %v, expected a non blocking send to return promptly", maxPublish)
	}

	// Assertion 2. The fast subscriber received every frame. The writer flushes the
	// tail on its ticker so we poll briefly for the count to settle.
	deadline := time.Now().Add(2 * time.Second)
	for fast.records() < total && time.Now().Before(deadline) {
		time.Sleep(2 * time.Millisecond)
	}
	if got := fast.records(); got != total {
		t.Fatalf("fast subscriber received %d frames, want %d", got, total)
	}

	// Assertion 3. The blocked subscriber lost frames it could not absorb, and the
	// loss was counted rather than allowed to stall ingest.
	if d := slowSub.dropped.Load(); d == 0 {
		t.Fatalf("slow subscriber dropped counter is 0, expected drops since it was stalled")
	}
	if m.droppedSub.Load() == 0 {
		t.Fatal("global subscriber drop metric is 0, expected drops")
	}

	// Assertion 4. Drops landed only on the stalled subscriber, proving isolation.
	if d := fastSub.dropped.Load(); d != 0 {
		t.Fatalf("fast subscriber dropped %d frames, expected 0", d)
	}

	// Release the stalled writer so its goroutine can drain and exit cleanly.
	slow.release()
	cancel()
}

// TestPublishNoSubscribers confirms a publish with an empty registry is a safe no
// op that reports nothing delivered.
func TestPublishNoSubscribers(t *testing.T) {
	m := NewMetrics()
	f := NewFanout(8, m, testLogger())
	var rec [FrameSize]byte
	if f.Publish(&rec) {
		t.Fatal("publish with no subscribers should report not delivered")
	}
	if m.framesForwarded.Load() != 0 {
		t.Fatalf("forwarded counter want 0 got %d", m.framesForwarded.Load())
	}
}

// TestDeregisterRemovesSubscriber checks the registry shrinks and the gauge tracks
// it when a subscriber leaves.
func TestDeregisterRemovesSubscriber(t *testing.T) {
	ctx, cancel := context.WithCancel(context.Background())
	defer cancel()

	m := NewMetrics()
	f := NewFanout(8, m, testLogger())

	w := &countingWriter{}
	s := f.addSubscriber(ctx, w)
	if got := m.subscribers.Load(); got != 1 {
		t.Fatalf("subscribers gauge want 1 got %d", got)
	}
	f.deregister(s)
	if got := m.subscribers.Load(); got != 0 {
		t.Fatalf("subscribers gauge want 0 got %d", got)
	}
	// Deregister must be idempotent.
	f.deregister(s)
	if got := m.subscribers.Load(); got != 0 {
		t.Fatalf("subscribers gauge after double deregister want 0 got %d", got)
	}
}
