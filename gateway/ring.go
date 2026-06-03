package main

import "sync/atomic"

// Ring is a fixed capacity ring buffer sized for a single producer. The ingest
// goroutine is the only writer so Push needs no lock. When the buffer is full the
// oldest record is overwritten and a drop is counted. We overwrite rather than
// block because stalling ingest to protect stale frames would defeat the purpose
// of a burst absorbing buffer.
type Ring struct {
	buf     [][FrameSize]byte
	mask    uint64
	head    uint64 // next write index, monotonic
	tail    uint64 // next read index, monotonic
	dropped atomic.Uint64
}

// NewRing builds a ring whose capacity is rounded up to the next power of two so
// index wrap can use a cheap mask instead of a modulo.
func NewRing(capacity int) *Ring {
	c := nextPow2(capacity)
	return &Ring{
		buf:  make([][FrameSize]byte, c),
		mask: uint64(c - 1),
	}
}

// Push stores one record. It must only be called by the single producer. When
// the ring is full it advances the tail to discard the oldest record and bumps
// the drop counter so metrics can report lost frames.
func (r *Ring) Push(rec *[FrameSize]byte) {
	if r.head-r.tail == uint64(len(r.buf)) {
		r.tail++
		r.dropped.Add(1)
	}
	r.buf[r.head&r.mask] = *rec
	r.head++
}

// Pop returns the oldest record and true, or false when the ring is empty. Only
// the consumer side calls this. In this gateway the producer forwards directly so
// Pop exists mainly for tests and drain semantics.
func (r *Ring) Pop() ([FrameSize]byte, bool) {
	if r.head == r.tail {
		return [FrameSize]byte{}, false
	}
	rec := r.buf[r.tail&r.mask]
	r.tail++
	return rec, true
}

// Len reports the number of buffered records.
func (r *Ring) Len() int {
	return int(r.head - r.tail)
}

// Dropped reports how many records were overwritten before being read.
func (r *Ring) Dropped() uint64 {
	return r.dropped.Load()
}

// nextPow2 rounds up to the next power of two. A capacity below one becomes one
// so the mask arithmetic stays valid.
func nextPow2(n int) int {
	if n < 1 {
		return 1
	}
	p := 1
	for p < n {
		p <<= 1
	}
	return p
}
