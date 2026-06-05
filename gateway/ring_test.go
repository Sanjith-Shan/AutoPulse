package main

import "testing"

// recWithByte builds a record whose first byte encodes a sequence number so tests
// can assert ordering after a wrap.
func recWithByte(v byte) [FrameSize]byte {
	var r [FrameSize]byte
	r[0] = v
	return r
}

func TestRingCapacityRoundsToPow2(t *testing.T) {
	r := NewRing(1000)
	if len(r.buf) != 1024 {
		t.Fatalf("capacity want 1024 got %d", len(r.buf))
	}
}

func TestRingPushPopOrder(t *testing.T) {
	r := NewRing(4)
	for i := byte(0); i < 4; i++ {
		rec := recWithByte(i)
		r.Push(&rec)
	}
	if r.Len() != 4 {
		t.Fatalf("len want 4 got %d", r.Len())
	}
	for i := byte(0); i < 4; i++ {
		got, ok := r.Pop()
		if !ok {
			t.Fatalf("pop %d not ok", i)
		}
		if got[0] != i {
			t.Fatalf("pop %d want %d got %d", i, i, got[0])
		}
	}
	if _, ok := r.Pop(); ok {
		t.Fatal("pop on empty ring should be false")
	}
}

func TestRingWraparound(t *testing.T) {
	r := NewRing(4)
	// Fill, drain two, push two more to force the write index past the end.
	for i := byte(0); i < 4; i++ {
		rec := recWithByte(i)
		r.Push(&rec)
	}
	for i := byte(0); i < 2; i++ {
		if _, ok := r.Pop(); !ok {
			t.Fatalf("drain pop %d not ok", i)
		}
	}
	for i := byte(4); i < 6; i++ {
		rec := recWithByte(i)
		r.Push(&rec)
	}
	// Expect the remaining records in order 2, 3, 4, 5 with no drops.
	want := []byte{2, 3, 4, 5}
	for _, w := range want {
		got, ok := r.Pop()
		if !ok {
			t.Fatalf("wrap pop want %d not ok", w)
		}
		if got[0] != w {
			t.Fatalf("wrap order want %d got %d", w, got[0])
		}
	}
	if r.Dropped() != 0 {
		t.Fatalf("no drops expected, got %d", r.Dropped())
	}
}

func TestRingOverwriteDropCounter(t *testing.T) {
	r := NewRing(4)
	// Push 6 into a capacity 4 ring. The two oldest are overwritten.
	for i := byte(0); i < 6; i++ {
		rec := recWithByte(i)
		r.Push(&rec)
	}
	if r.Dropped() != 2 {
		t.Fatalf("dropped want 2 got %d", r.Dropped())
	}
	if r.Len() != 4 {
		t.Fatalf("len want 4 got %d", r.Len())
	}
	// The surviving records are the four newest, 2..5, still in order.
	want := []byte{2, 3, 4, 5}
	for _, w := range want {
		got, ok := r.Pop()
		if !ok {
			t.Fatalf("overwrite pop want %d not ok", w)
		}
		if got[0] != w {
			t.Fatalf("overwrite order want %d got %d", w, got[0])
		}
	}
}
