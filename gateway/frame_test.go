package main

import (
	"bytes"
	"testing"
)

func TestFrameRoundTrip(t *testing.T) {
	cases := []struct {
		name string
		f    Frame
	}{
		{
			name: "motor status",
			f: Frame{
				CANID:       0x100,
				DLC:         8,
				Data:        [8]byte{0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08},
				TimestampUS: 1_234_567,
			},
		},
		{
			name: "big endian cell temp",
			f: Frame{
				CANID:       0x202,
				DLC:         4,
				Data:        [8]byte{0xAB, 0xCD, 0x00, 0x00, 0, 0, 0, 0},
				TimestampUS: 9_999_999_999,
			},
		},
		{
			name: "zero dlc",
			f: Frame{
				CANID:       0x7DF,
				DLC:         0,
				Data:        [8]byte{},
				TimestampUS: 0,
			},
		},
		{
			name: "max fields",
			f: Frame{
				CANID:       0xFFFFFFFF,
				DLC:         8,
				Data:        [8]byte{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF},
				TimestampUS: 0xFFFFFFFFFFFFFFFF,
			},
		},
	}

	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			enc := tc.f.Encode()
			if len(enc) != FrameSize {
				t.Fatalf("encoded length want %d got %d", FrameSize, len(enc))
			}
			got, err := Decode(enc)
			if err != nil {
				t.Fatalf("decode returned error %v", err)
			}
			if got != tc.f {
				t.Fatalf("round trip mismatch want %+v got %+v", tc.f, got)
			}
		})
	}
}

func TestDecodeRejectsWrongLength(t *testing.T) {
	cases := []struct {
		name string
		buf  []byte
	}{
		{name: "empty", buf: nil},
		{name: "one short", buf: make([]byte, FrameSize-1)},
		{name: "one long", buf: make([]byte, FrameSize+1)},
		{name: "double", buf: make([]byte, FrameSize*2)},
	}
	for _, tc := range cases {
		t.Run(tc.name, func(t *testing.T) {
			if _, err := Decode(tc.buf); err == nil {
				t.Fatalf("expected error for length %d, got nil", len(tc.buf))
			}
		})
	}
}

func TestDecodeFieldOffsets(t *testing.T) {
	// Hand build a record to lock the little endian byte offsets from CONTRACT.md.
	b := make([]byte, FrameSize)
	// can_id 0x04030201 LE.
	b[0], b[1], b[2], b[3] = 0x01, 0x02, 0x03, 0x04
	b[4] = 6 // dlc
	copy(b[5:13], []byte{0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0, 0})
	// timestamp 0x0000000000ABCDEF LE.
	b[13], b[14], b[15] = 0xEF, 0xCD, 0xAB

	f, err := Decode(b)
	if err != nil {
		t.Fatalf("decode error %v", err)
	}
	if f.CANID != 0x04030201 {
		t.Fatalf("can id want 0x04030201 got %#x", f.CANID)
	}
	if f.DLC != 6 {
		t.Fatalf("dlc want 6 got %d", f.DLC)
	}
	if !bytes.Equal(f.Data[:6], []byte{0x10, 0x20, 0x30, 0x40, 0x50, 0x60}) {
		t.Fatalf("data mismatch got % x", f.Data)
	}
	if f.TimestampUS != 0xABCDEF {
		t.Fatalf("timestamp want 0xABCDEF got %#x", f.TimestampUS)
	}
}
