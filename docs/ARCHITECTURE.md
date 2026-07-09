# Architecture

AutoPulse is a pipeline. A C++ simulator produces CAN frames, a Go gateway relays them with
backpressure isolation, a Python backend decodes and analyses them, and a React dashboard renders
the result. This page explains each hop, the wire format that ties them together, the design
choices behind the shape of the pipeline, and how each stage fails.

## Data flow

```
  +------------------+        UDP 9000         +------------------+
  |   C++ simulator  |  21 byte frames  ---->  |    Go gateway    |
  |  six ECU models  |                         |  ring + fanout   |
  |  plant model     |  <----  UDP 9001        |                  |
  +------------------+   UDS tester requests   +------------------+
         |                                              |
         | SocketCAN (Linux only, optional)             | TCP 9100
         v                                              v
      vcan0                                    +------------------+
                                               | Python backend   |
                                               | decode, anomaly, |
                                               | UDS client, REST |
                                               +------------------+
                                                        |
                                                        | WebSocket, 20 Hz batches
                                                        v
                                               +------------------+
                                               | React dashboard  |
                                               | gauges, charts,  |
                                               | CAN monitor      |
                                               +------------------+
```

The UDS request path runs backward through the same pipeline. The dashboard asks the backend for a
diagnostic read, the backend sends the UDS request as CAN frames to the simulator on UDP port 9001,
and the simulator's ECU answers over the normal egress path.

## The 21 byte wire format

Every frame crosses every hop as the same 21 byte record, little endian, with no padding. The C++
side writes it, the Go side relays it untouched, and the Python side parses it. The layout is fixed
by the interface contract and is defined in `simulator/include/can_frame.hpp`.

| Offset | Size | Type | Field | Meaning |
|---|---|---|---|---|
| 0 | 4 | uint32 | can_id | CAN arbitration ID, 11 or 29 bit |
| 4 | 1 | uint8 | dlc | Data Length Code, 0 to 8 valid bytes |
| 5 | 8 | uint8[8] | data | Raw payload, unused bytes are zero |
| 13 | 8 | uint64 | timestamp_us | Microseconds since simulation start |

Total size is 21 bytes. The Python struct format is `<IB8sQ` and it must calculate to 21. Writing
the integer fields byte by byte rather than copying the struct means the record does not depend on
compiler padding or host endianness, so the three languages agree exactly.

## Component responsibilities

### Simulator

The simulator holds one plant model, the physical state of the vehicle, and integrates it forward
in time. Six ECU models each read the fields they would have sensors for and publish them onto a
virtual bus as CAN frames at their own rates, from 5 Hz for the thermal system up to 100 Hz for the
motor controller. Five of them derive their signals directly from the plant state. The sixth, the
steer by wire ECU, runs real control firmware and is described below. A transport serialises each
frame to 21 bytes and sends it to stdout, to UDP, or to a Linux SocketCAN interface. The same
process runs a UDS server on the powertrain ECU that answers diagnostic requests arriving on the
ingress port.

### The steering ECU

The steer by wire ECU is unusual among the six ECUs. The other five publish signals derived from the
plant kinematics, but the steering ECU runs the real embedded C control firmware from `firmware/`,
the same code that would ship on the steering microcontroller. The simulator does not fake its
outputs. Each physics tick it feeds the firmware the hand wheel angle, the vehicle speed, and the
measured rack position and current, steps the fixed point control law at 1 kHz, and closes a rack
actuator plant loop around it. That plant is a second order model of the rack, where a motor voltage
drives a current, the current makes a force, and the force accelerates the rack against inertia,
damping, and a self centering load. The firmware's telemetry, meaning its road wheel angle, rack
force, hand wheel torque, state, and fault code, is written into the plant state and encoded onto
messages 0x310 and 0x311. From there it crosses the gateway, the decoder, and the WebSocket to the
dashboard over the same path as every other message, so nothing downstream treats steering as a
special case.

### Gateway

The gateway terminates the UDP stream from the simulator, timestamps and buffers frames in a ring,
and fans them out to one or more TCP subscribers. Its whole reason to exist is isolation, covered
below. It exposes Prometheus metrics and a health endpoint on its metrics port.

### Backend

The backend reads the 21 byte records, decodes each one against the DBC, maintains current vehicle
state and a rolling history per signal, runs anomaly detection, and serves a REST and WebSocket API
on port 8000. It also acts as a UDS client, turning a dashboard diagnostic request into ISO-TP
frames aimed at the simulator. The REST and WebSocket surface is fixed by the interface contract.

### Dashboard

The dashboard connects to the backend WebSocket, renders live gauges, time series charts, a raw
CAN monitor, and an anomaly alert panel, and reconnects with exponential backoff if the socket
drops.

## Why there is a Go gateway at all

A naive pipeline would let the backend read UDP directly. The gateway earns its place for two
reasons.

The first is backpressure isolation. Decoding, anomaly detection, and serving WebSocket clients all
happen in the Python backend, and any of them can stall for a moment. If the backend read the
socket directly, a stall would back up the kernel receive buffer and eventually drop frames in a
way nobody counts. The gateway absorbs bursts in a fixed ring buffer and fans out to each
subscriber through its own bounded queue. A slow subscriber only fills its own queue, at which
point frames are dropped for that subscriber and counted in a metric, and the ingest path and every
other subscriber keep running untouched. One slow consumer can never stall ingest.

The second is thread separation. Keeping the socket read off the same thread as the decode work
means a long decode cannot delay the next socket read. The gateway's ingest goroutine does almost
nothing but read and forward, so the hot path stays short and predictable.

## Why telemetry is batched to 20 Hz

The bus produces on the order of a few hundred frames per second across all ECUs. Sending each
decoded frame to the browser as its own WebSocket message would flood the socket with tiny messages
and force the React tree to re render far faster than a display can show or an eye can follow.
Instead the backend coalesces updates and emits one telemetry batch every 50 milliseconds, which is
20 Hz. That rate is smooth to the eye, keeps the latest value of every signal, and collapses
hundreds of frames per second into twenty compact messages. The raw CAN monitor still receives the
individual frames inside each batch, so no information is lost, it is just delivered in groups.

## Threading and event loop model

Each stage uses the concurrency model that fits it.

The simulator is single threaded. It steps the plant, lets every ECU publish, drains inbound tester
requests, and repeats. Running the UDS server and ISO-TP transport a frame at a time inside that
one loop means there is no locking and no blocking anywhere in the simulator.

The gateway is a handful of goroutines coordinated by a context. One ingest goroutine owns the ring
and is its only writer, so the ring needs no lock. One accept loop turns each TCP connection into a
subscriber, and each subscriber has its own writer goroutine that is the only reader of its queue.
Publishers hold a read lock over the subscriber registry so many publishes proceed in parallel
while only registration and removal take the write lock. A shutdown signal cancels the shared
context and every server drains within a bounded budget.

The backend runs on an asyncio event loop. Ingest, decode, anomaly detection, and the WebSocket and
REST handlers are coroutines on that loop, so the batching timer and the socket reads interleave
without blocking threads.

## Failure modes

Each hop degrades in a defined way rather than failing silently.

| Hop | Failure | What happens |
|---|---|---|
| Simulator to gateway | Gateway is down | UDP datagrams are dropped by the kernel. The simulator keeps running and frames resume when the gateway returns. |
| Gateway ingest | Frame burst exceeds the ring | The ring overwrites its oldest frames and counts each drop in a metric, so ingest never blocks. |
| Gateway fanout | A subscriber reads too slowly | That subscriber's bounded queue fills, its frames are dropped and counted, and other subscribers are unaffected. |
| Gateway to backend | Backend disconnects | The gateway retires the subscriber, closes the connection, and accepts it again on reconnect. |
| Backend decode | Unknown CAN ID | The decoder returns nothing for that frame rather than raising, so an unmapped ID cannot crash ingest. |
| Backend to dashboard | WebSocket drops | The dashboard reconnects with exponential backoff and resumes from the next batch. |
| UDS path | Tester request cannot run | The ECU returns a UDS negative response with a reason code, which the backend surfaces rather than hanging. |

## Sequence diagram, a UDS VIN read

This is the request path in full for a ReadDataByIdentifier of the VIN, the case that exercises
multi frame ISO-TP. The dashboard triggers it, the backend acts as the ISO-TP client, and the
simulator's ECU answers. See [DIAGNOSTICS.md](DIAGNOSTICS.md) for the byte level detail.

```
 Dashboard        Backend (UDS client)        Simulator ECU (UDS server)
     |                    |                            |
     |  GET /api/diag/    |                            |
     |  did/F190          |                            |
     |------------------->|                            |
     |                    |  Single Frame              |
     |                    |  03 22 F1 90               |
     |                    |  on 0x7E0 (UDP 9001)       |
     |                    |--------------------------->|
     |                    |                            |  read VIN, 20 byte
     |                    |                            |  response, segment it
     |                    |  First Frame               |
     |                    |  10 14 62 F1 90 41 55 54   |
     |                    |  on 0x7E8                   |
     |                    |<---------------------------|
     |                    |  Flow Control              |
     |                    |  30 00 00 (ContinueToSend) |
     |                    |--------------------------->|
     |                    |  Consecutive Frame 1       |
     |                    |  21 4F 50 55 4C 53 45 30   |
     |                    |<---------------------------|
     |                    |  Consecutive Frame 2       |
     |                    |  22 53 49 4D 30 30 30 31   |
     |                    |<---------------------------|
     |                    |  reassemble 20 bytes,      |
     |                    |  strip SID and DID         |
     |  200 OK            |                            |
     |  {"vin":           |                            |
     |   "AUTOPULSE0SIM   |                            |
     |    0001"}          |                            |
     |<-------------------|                            |
     |                    |                            |
```

The Flow Control frame from the backend is what makes this a real ISO-TP exchange rather than a
single large frame. The ECU sends the First Frame and then waits until the client permits the rest,
exactly as a workshop tester and a real ECU would negotiate.
