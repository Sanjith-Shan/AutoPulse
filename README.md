# AutoPulse

### Vehicle CAN Bus Telemetry, Diagnostics, and Analytics Platform

[![CI](https://github.com/Sanjith-Shan/AutoPulse/actions/workflows/ci.yml/badge.svg)](https://github.com/Sanjith-Shan/AutoPulse/actions)
[![License MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)](simulator/)
[![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB.svg)](backend/)
[![Go 1.26](https://img.shields.io/badge/Go-1.26-00ADD8.svg)](gateway/)
[![React 18](https://img.shields.io/badge/React-18-61DAFB.svg)](dashboard/)

AutoPulse is a full vehicle telemetry and diagnostics stack built around a real automotive protocol
chain. A C++ simulator generates realistic CAN frames from six electric vehicle ECUs. The sixth is a
steer by wire steering controller written in freestanding embedded C that runs a real time fixed
point control loop as a live ECU inside the simulator. A Go gateway
terminates the UDP stream and fans it out to subscribers with backpressure isolation. A Python
backend decodes each frame against a DBC signal database, detects anomalies in the time series, and
speaks UDS diagnostics over ISO-TP back to the vehicle. A React dashboard renders the whole thing
live with gauges, charts, a raw CAN monitor, and an anomaly panel.

## Demo

![AutoPulse dashboard during a drive cycle](docs/images/dashboard.png)

The dashboard above is live during a drive cycle scenario. The gauges track speed, motor rpm, and
state of charge. The battery panel shows pack and cell state. The two charts plot the motor
temperature and pack current over the last minute, where the current trace shows the spike of a
full throttle burst. The alerts panel lists statistical anomalies. The diagnostics panel has read
two real trouble codes back from the vehicle over UDS, and the CAN monitor at the bottom shows the
decoded frame stream. Every value on the page came from the C simulator through the gateway and the
decoder in real time.

The fastest way to see it running is `scripts/run_demo.sh`, which starts the simulator, gateway,
backend, and dashboard together and opens the dashboard in your browser. See [Quick Start](#quick-start).

## Why this project exists

CAN is the nervous system of every modern vehicle. Every ECU from the motor inverter to the battery
management system to the brake controller talks over it, so reading and decoding CAN is the baseline
skill for automotive software. AutoPulse implements the real protocol stack, from bit exact signal
packing through ISO-TP transport and UDS services, rather than mocking it, because the point is to
show the protocol working end to end.

## Architecture

```
  +------------------+      UDP 9000       +---------------+      TCP 9100      +----------------+      WebSocket 20 Hz      +----------------+
  |  C++ simulator   |  21 byte frames -->  |  Go gateway   |  fanout        --> | Python backend |  telemetry batches   --> | React dashboard|
  |  6 ECUs + plant  |                      |  ring + queue |                    | decode+anomaly |                          | gauges, charts |
  +------------------+  <-- UDP 9001        +---------------+                    +----------------+                          +----------------+
          |               UDS requests
          v
    vcan0 (Linux SocketCAN, optional)
```

The UDS request path runs backward. The dashboard asks the backend for a diagnostic read, the
backend sends UDS frames to the simulator on port 9001, and the ECU answers on the normal egress
path. Full detail is in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Quick Start

The whole stack runs under Docker.

```bash
docker compose up --build
# then open http://localhost:3000
```

To run without Docker, use the demo script, which launches every component natively and cleans them
up on exit.

```bash
./scripts/run_demo.sh
```

Every common task is wrapped in the Makefile.

```bash
make help
```

## What is implemented

Every row below is working code, and the last column says where it lives.

| Capability | Detail | Where it lives |
|---|---|---|
| DBC parsing | Reads BO_, SG_, CM_, and VAL_ and skips the rest safely | `decoder/dbc_parser.py` |
| Bit exact signal packing | Little and big endian, signed two's complement, factor and offset, round trips within one quantisation step | `simulator/include/signal.hpp`, `decoder/frame_decoder.py` |
| Big endian decode path | Message 0x202 is Motorola order on purpose to exercise it | `dbc/autopulse_ev.dbc`, `signal.hpp` |
| Five powertrain ECU models | Motor, battery, vehicle control, brakes, thermal, each at its own rate | `simulator/src/ecus/` |
| Steer by wire firmware | Freestanding C11 with a Q16.16 fixed point 1 kHz control loop, no dynamic allocation and no float in the hot path | `firmware/` |
| Cascaded rack controller | Outer position PID and inner velocity PID with slew limiting and anti windup drive the rack motor voltage | `firmware/` |
| Hand wheel force feedback | Return to centre, damping, and road feel terms synthesise the torque the driver feels at the wheel | `firmware/` |
| Steering safety monitors and state machine | Five debounced monitors latch fault bits and an INIT SELFTEST NORMAL DEGRADED FAILSAFE machine degrades authority rather than cutting steering off | `firmware/` |
| Steering firmware as a live ECU | The firmware runs every physics tick at 1 kHz against a rack actuator plant and publishes telemetry on 0x310 and 0x311 | `simulator/src/vehicle.cpp` |
| Longitudinal vehicle dynamics | Drag, rolling resistance, gear ratio, torque and speed integration | `simulator/src/vehicle.cpp` |
| Non linear battery model | Open circuit voltage interpolated over a state of charge curve, internal resistance, coulomb counting | `simulator/src/vehicle.cpp` |
| Three anomaly detectors | Threshold with hysteresis, rate of change slope, rolling z score | `backend/anomaly.py` |
| ISO-TP transport | ISO 15765-2 single, first, consecutive, and flow control frames | `simulator/src/diag/isotp.cpp` |
| UDS services | ISO 14229 services 0x10, 0x22, 0x19, 0x14, 0x3E | `simulator/src/diag/uds_server.cpp` |
| DTC storage with debounce | statusOfDTC bitfield, three sample debounce before confirm | `simulator/src/diag/dtc.cpp` |
| SocketCAN output | Drives a Linux virtual or real CAN interface | `simulator/src/transport.cpp` |
| Go gateway fanout | UDP ingest, ring buffer, per subscriber bounded queues, drop counting | `gateway/` |
| WebSocket streaming | Decoded telemetry batched to the browser | `backend/server.py` |
| Session record and replay | Capture a run to disk and play it back | `backend/recorder.py` |

## Scenarios

The simulator ships three scenarios selectable with `--scenario`. Each drives the plant model
differently and each is designed to surface specific behaviour.

| Scenario | Length | What it demonstrates | Anomalies and DTCs it is expected to raise |
|---|---|---|---|
| drive_cycle | 90 s | Launch, cruise near 70 km/h, a two second full throttle burst, a long regen coast, and a braked stop | Statistical z score anomalies across the powertrain during the burst, and a CRITICAL IsolationFault alert plus DTC P0A0B Battery isolation fault from a fault injected between 70 and 80 seconds |
| highway | 600 s | Repeated full throttle pulls from 110 to 185 km/h with regen coasts, loading the drivetrain the way an unrestricted autobahn stint does | Inverter over temperature latches DTC P0C73 near 300 seconds and motor over temperature latches DTC P0C15 near 600 seconds, with the controller derating to protect the drivetrain |
| charge | 600 s | Parked and charging from 20 percent with a constant current constant voltage taper above 80 percent | Negative pack current, rising state of charge, and mild cell heating. No fault under a normal charge. The motor stays at ambient because it is de energised |

## Anomaly Detection

The backend runs three detectors over the decoded signal time series. Each raises alerts tagged with
a severity, a timestamp, the signal, the current value, and a human readable reason.

**Threshold with hysteresis.** A signal that crosses a limit raises an alert, and the alert clears
only after the signal falls back past a second, lower threshold. The gap between the two thresholds
is the hysteresis. It exists to stop alert chatter. A signal sitting right on a single threshold and
dithering by sensor noise would otherwise flip the alert on and off many times a second. With
hysteresis the signal has to genuinely recover before the alert clears, so one physical event
produces one alert rather than a burst.

**Rate of change via a least squares slope.** Rather than differencing two samples, which amplifies
noise, the detector fits a least squares line to a short rolling window and uses the slope. This
gives a stable estimate of how fast a signal is moving, so it catches a motor temperature climbing
too quickly or a state of charge falling faster than it should without firing on single noisy
samples.

**Rolling z score.** For each continuous signal the detector keeps a rolling mean and standard
deviation and flags any sample that sits more than a set number of standard deviations away. This
catches a value that is abnormal relative to that signal's own recent behaviour even when it never
crosses a fixed threshold. Categorical signals such as gear position, HVAC mode, and charge state
are excluded from the z score. A z score assumes a value drawn from a roughly continuous
distribution, and the mean and standard deviation of an enumerated code like gear position are
meaningless. A gear change from Drive to Park is a normal discrete event, not a three sigma outlier,
so scoring it statistically would only produce false alarms.

## Diagnostics

AutoPulse implements a working diagnostic stack. ISO 15765-2, the ISO-TP transport, segments and
reassembles diagnostic messages that do not fit in one CAN frame. ISO 14229, the UDS protocol, is
the request and response language a workshop tester speaks to an ECU. The implemented services are
0x10 DiagnosticSessionControl, 0x22 ReadDataByIdentifier, 0x19 ReadDTCInformation, 0x14
ClearDiagnosticInformation, and 0x3E TesterPresent. A multi frame VIN read is the canonical proof
that the transport works. The full byte level walkthrough is in [docs/DIAGNOSTICS.md](docs/DIAGNOSTICS.md).

## Steer by wire firmware

Steer by wire removes the mechanical column between the hand wheel and the rack. The driver's input
is a sensor reading, the road wheels move under software control through a rack actuator, and the
torque the driver feels is manufactured by a second motor. Nothing couples the two ends except the
ECU, so the firmware is safety critical in the literal sense.

The firmware in `firmware/` is written the way production motor control firmware is written. It is
freestanding C11 with no dynamic allocation, no global mutable state, and no floating point in the
hot path. Every control constant and every value in the loop is Q16.16 saturating fixed point, so
the math is bit for bit deterministic and runs in single cycle integer operations rather than
software float. The loop runs at a deterministic 1 kHz. Fixed point and zero allocation matter
because a steering MCU often has no hardware FPU and no heap, and a loop that must meet a 1
millisecond deadline every cycle cannot afford a software float routine or an allocator whose timing
depends on fragmentation. Saturating rather than wrapping is a deliberate safety choice, since a
wrapped steering command is a hazard while a saturated one is only clipped authority.

Control is a cascade. A speed scheduled ratio turns hand wheel angle into a road wheel target, a
slew limit turns a step into a ramp the mechanism can follow, an outer position PID produces a rack
velocity target, and an inner velocity PID produces the motor voltage. Both PIDs carry anti windup.
The hand wheel feedback sums a return to centre term, a damping term, and a road feel term from the
estimated rack force so the wheel loads up in a corner.

Five debounced monitors feed an INIT SELFTEST NORMAL DEGRADED FAILSAFE state machine that only moves
toward the safer end. A single fault demotes to DEGRADED at half authority, and a severe or multiple
fault escalates to FAILSAFE where the rack is held with light damping. Steering degrades rather than
cutting out, because a driver mid corner is worse served by steering that switches off than by
steering that stays predictable at reduced authority. Faults latch until a power cycle. The module
runs standalone through a host runner built as `sbw_host` from `firmware/host`, and it also runs as
a live ECU in the full simulator on messages 0x310 and 0x311.

## Working with real CAN hardware

The simulator can put its frames onto a Linux SocketCAN interface instead of a socket, which lets
you inspect them with the same tools you would use on a real vehicle bus. This path is Linux only.
SocketCAN is a Linux kernel subsystem and it does not exist on macOS or Windows, so on those systems
the code still compiles but the SocketCAN mode reports a clear runtime error instead.

Create a virtual CAN interface.

```bash
sudo ip link add dev vcan0 type vcan
sudo ip link set up vcan0
```

Run the simulator onto it, then watch the traffic.

```bash
./can_simulator --output socketcan --iface vcan0
candump vcan0
```

`candump` is part of the `can-utils` package. What you see scrolling past is exactly what a Vector
CANoe or a PEAK dongle would show you reading a real bus.

## Performance

Numbers are produced by `bench/run_all.sh` and are single host loopback measurements, so they
reflect throughput and latency without a physical network in the path. They are not vehicle grade
figures.

| Metric | Value |
|---|---|
| Frame decode throughput | 118,005 frames per second, about 8.5 us per frame |
| Gateway fanout p99 latency | 1.7 ms at 38,000 frames per second with zero drops |
| Benchmark host | Apple M3 Pro, 12 cores, macOS 26 |

## Testing

Each language has its own suite.

```bash
# Python decoder, anomaly, and DBC parser tests
pytest

# C++ simulator and codec tests
ctest --test-dir build

# Steer by wire firmware, standalone build and tests under ctest
cmake -S firmware -B build/firmware -DCMAKE_BUILD_TYPE=Release
cmake --build build/firmware -j8
ctest --test-dir build/firmware

# Go gateway tests
go test ./gateway/...
```

The suites total 105 tests. 62 Python tests under pytest, 22 C++ simulator tests and 21 C firmware tests under ctest, plus the Go gateway tests. The C firmware tests run under ctest alongside the simulator tests. Every suite runs in continuous integration on every push.

## Project layout

```
AutoPulse/
|- simulator/            C++ CAN simulator
|  |- include/           frame, signal codec, plant, ECU, ISO-TP, UDS, DTC headers
|  \- src/
|     |- ecus/           the powertrain and steering ECU models
|     \- diag/           ISO-TP, UDS server, DTC store
|- firmware/             steer by wire ECU, freestanding C control firmware
|  |- include/           fixed point, config, PID, control, safety, public headers
|  |- src/               control law, safety monitors, public edge
|  |- host/              standalone host runner
|  \- tests/             GoogleTest firmware suite
|- decoder/              Python DBC parser and frame codec
|- backend/              FastAPI server, ingestion, telemetry, anomaly, recorder
|- gateway/              Go UDP to TCP fanout gateway
|- dashboard/            React and TypeScript dashboard
|- dbc/                  autopulse_ev.dbc signal database and its README
|- docs/                 CAN primer, architecture, diagnostics, signal reference
|- scripts/              run_demo.sh and helpers
|- bench/                benchmark harness
\- tests/                Python and C++ tests
```

## Signal reference

All 14 messages and 68 signals, with start bit, length, byte order, sign, factor, offset, range,
and unit, are transcribed in [docs/SIGNAL_REFERENCE.md](docs/SIGNAL_REFERENCE.md). New to CAN? Start
with [docs/CAN_PRIMER.md](docs/CAN_PRIMER.md).

## Limitations and what I would do next

Being clear about the boundaries of this work matters more than pretending there are none.

- The vehicle model is longitudinal only. It integrates fore and aft motion and ignores lateral
  dynamics and tyre slip, so steering angle and yaw rate are plausible outputs rather than the
  result of a real cornering model.
- The bus has no arbitration or bit timing. Frames are generated at fixed rates and serialised, so
  the simulator cannot show bus load, arbitration contention, or error frames the way a real
  controller would.
- UDS SecurityAccess 0x27 and RoutineControl 0x31 are not implemented, so every DID is readable
  without authentication and no active tests can be commanded.
- There is no CAN FD support. Frames are classic CAN with an 8 byte payload, so the 64 byte FD
  payload and its faster data phase are out of scope.
- The z score detector assumes stationarity. A drive cycle violates that during transients, so a
  hard acceleration can register as a statistical outlier even though it is normal driving. The
  threshold and rate detectors exist partly to cover cases where the statistical one is the wrong
  tool.
- The steer by wire firmware runs against a simulated rack. The rack actuator plant in the simulator
  is a simple second order model with inertia, damping, and a self centering load rather than a
  validated mechanism model, and there is no hardware in the loop, so the controller is exercised
  against a bench plant and not a real rack and motor.
- Steering fault recovery requires a power cycle by design. A latched steering fault holds the ECU in
  its demoted state until a fresh init, so there is no in drive clear of a steering fault.

Next steps in priority order would be to add SecurityAccess and RoutineControl to round out the UDS
surface, add CAN FD framing, and replace the stationary z score with a model that adapts to the
current driving regime.

## License

MIT. See [LICENSE](LICENSE).
