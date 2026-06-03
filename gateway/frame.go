package main

import (
	"encoding/binary"
	"fmt"
)

// FrameSize is the fixed wire size of one CAN record in bytes. The layout is
// packed little endian and shared with the C++ simulator and the Python backend.
// See CONTRACT.md. Keeping it a constant lets the ingest path split datagrams
// without allocating.
const FrameSize = 21

// Frame is the decoded view of a single 21 byte wire record. The gateway forwards
// the raw bytes untouched so it only decodes the fields it needs for metrics.
type Frame struct {
	CANID       uint32
	DLC         uint8
	Data        [8]byte
	TimestampUS uint64
}

// Decode parses one 21 byte record. It returns an error for any buffer that is
// not exactly FrameSize so callers can count malformed input instead of panicking
// on a slice out of range.
func Decode(b []byte) (Frame, error) {
	if len(b) != FrameSize {
		return Frame{}, fmt.Errorf("decode frame want %d bytes got %d", FrameSize, len(b))
	}
	var f Frame
	f.CANID = binary.LittleEndian.Uint32(b[0:4])
	f.DLC = b[4]
	copy(f.Data[:], b[5:13])
	f.TimestampUS = binary.LittleEndian.Uint64(b[13:21])
	return f, nil
}

// Encode writes the frame into a fresh 21 byte slice using the packed little
// endian layout. It exists mainly for tests and tooling because the hot path
// relays raw bytes rather than re encoding them.
func (f Frame) Encode() []byte {
	b := make([]byte, FrameSize)
	binary.LittleEndian.PutUint32(b[0:4], f.CANID)
	b[4] = f.DLC
	copy(b[5:13], f.Data[:])
	binary.LittleEndian.PutUint64(b[13:21], f.TimestampUS)
	return b
}
