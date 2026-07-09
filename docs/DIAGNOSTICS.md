# Diagnostics

AutoPulse implements a working vehicle diagnostic stack on top of the same CAN bus that carries
telemetry. Two standards are involved. ISO 15765-2, usually called ISO-TP, is the transport that
carries a diagnostic message that will not fit in one 8 byte frame. ISO 14229, usually called UDS
for Unified Diagnostic Services, is the request and response protocol a workshop tester speaks to
an ECU. This page documents both as the project implements them.

The implementation lives in `simulator/src/diag/`, and the on car side of the conversation is the
powertrain ECU modelled by `UdsServer`.

## Addressing

Diagnostic traffic uses fixed CAN IDs that sit outside the telemetry DBC.

| ID | Direction | Meaning |
|---|---|---|
| 0x7DF | Tester to ECU | Functional request, broadcast to every ECU |
| 0x7E0 | Tester to ECU | Physical request addressed to the powertrain ECU |
| 0x7E8 | ECU to Tester | Physical response from the powertrain ECU |

A functional request on 0x7DF is answered on the physical response ID 0x7E8, the same as a physical
request. Flow control frames from the tester also arrive on 0x7E0.

## ISO-TP transport

A UDS message can be longer than the 7 usable payload bytes of a single CAN frame, so ISO-TP splits
it across several frames and reassembles it on the far side. The first nibble of the first data
byte, called the Protocol Control Information, selects the frame type.

| Type | data[0] | data[1] | data[2] | Payload | Meaning |
|---|---|---|---|---|---|
| Single Frame | 0x0N | payload | payload | data[1 to N] | Whole message, length N is 0 to 7 |
| First Frame | 0x1H | length low | payload | data[2 to 7] | Start of a long message, 12 bit length HHLL |
| Consecutive Frame | 0x2S | payload | payload | data[1 to 7] | Continuation, S is a sequence number 0 to 15 that wraps |
| Flow Control | 0x3F | BlockSize | STmin | none | Receiver tells sender to continue, wait, or abort |

For a First Frame the 12 bit length is the low nibble of data[0] as the high bits followed by
data[1]. A Consecutive Frame numbers itself with a sequence counter that starts at 1 after the
First Frame and wraps from 15 back to 0. A Flow Control frame sets the flow status in the low
nibble of data[0], where 0 means ContinueToSend, 1 means Wait, and 2 means Abort. BlockSize is how
many Consecutive Frames may be sent before the next Flow Control, and STmin is the minimum
separation time between them.

Classic CAN always carries 8 payload bytes behind its DLC, so a frame shorter than 8 useful bytes
is padded. AutoPulse pads with 0xAA, an alternating bit pattern many OEMs use because it is easy to
spot on a logic analyser. ISO-TP caps a segmented message at 4095 bytes, which is the largest value
the 12 bit length field can hold.

## UDS request and response format

A UDS request begins with a one byte Service Identifier, or SID, followed by service specific
bytes. A positive response echoes the SID plus 0x40 and then returns the requested data. A negative
response is always three bytes. It is 0x7F, then the SID that failed, then a Negative Response Code
that says why.

| NRC | Name | When AutoPulse sends it |
|---|---|---|
| 0x11 | serviceNotSupported | The SID is not one of the implemented services |
| 0x12 | subFunctionNotSupported | The service is known but the subfunction is not |
| 0x13 | incorrectMessageLengthOrInvalidFormat | The request is shorter than the service needs |
| 0x22 | conditionsNotCorrect | The request cannot run in the current vehicle state |
| 0x31 | requestOutOfRange | A parameter such as a DID or a DTC group is unknown |

## Implemented services

### 0x10 DiagnosticSessionControl

Switches the active diagnostic session. Subfunction 0x01 is the default session and 0x03 is the
extended session. If bit 7 of the subfunction byte is set, the tester is asking the server to
withhold the positive response.

```
request   10 03
response  50 03 00 32 01 F4
```

The four trailing bytes are the P2 server timing parameters, 0x0032 and 0x01F4, both big endian. A
subfunction other than 0x01 or 0x03 returns NRC 0x12.

### 0x22 ReadDataByIdentifier

Reads a named data item selected by a two byte Data Identifier, or DID. The response echoes the DID
and appends the value. All numeric DID payloads are big endian.

| DID | Item | Payload |
|---|---|---|
| 0xF190 | VIN | 17 ASCII bytes, forces the ISO-TP multi frame path |
| 0xF18C | ECU serial number | 10 ASCII bytes |
| 0xF195 | Software version | 4 ASCII bytes |
| 0x0100 | Pack state of charge | uint16 at 0.01 percent per bit |
| 0x0101 | Pack voltage | uint16 at 0.01 V per bit |
| 0x0102 | Motor temperature | int16 at 0.1 degC per bit |
| 0x0103 | Odometer | uint32 at 0.001 km per bit |

A short example reads Pack state of charge.

```
request   22 01 00
response  62 01 00 <high> <low>
```

The two value bytes are the SOC times 100 as a big endian uint16. An unknown DID returns NRC 0x31.
This server keeps every DID open on purpose. A production ECU would gate identity and security
relevant DIDs behind service 0x27 SecurityAccess, which AutoPulse does not implement.

### 0x19 ReadDTCInformation

Reports stored Diagnostic Trouble Codes. Only subfunction 0x02, reportDTCByStatusMask, is
implemented. The tester supplies a status mask and the ECU returns every code that has at least one
of the masked status bits set.

```
request   19 02 FF
response  59 02 FF <dtc high> <dtc mid> <dtc low> <status> ...
```

The first byte after the subfunction is the status availability mask, which is 0xFF here to say the
ECU can report every status bit. Each stored code follows as three code bytes plus one status byte.
A mask of 0x00 matches nothing, which is the behaviour ISO 14229 requires.

### 0x14 ClearDiagnosticInformation

Clears stored codes. The three request bytes are a DTC group, and 0xFFFFFF is the all groups
wildcard, which is the only group this ECU stores.

```
request   14 FF FF FF
response  54
```

If the vehicle is moving faster than 3 km/h the server refuses with NRC 0x22 and does not clear
anything. This mirrors a real ECU. Clearing codes while a fault is active right now would erase the
evidence of a fault that is still happening, so the operation is only allowed at a stop. Any group
other than 0xFFFFFF returns NRC 0x31.

### 0x3E TesterPresent

Keeps a diagnostic session alive between other requests. Subfunction 0x00 is the only valid one. If
bit 7 is set the tester wants no reply, which is the usual periodic keepalive pattern.

```
request   3E 00
response  7E 00
```

## Diagnostic Trouble Codes

### The status byte

Every stored DTC carries a one byte status that follows the ISO 14229 statusOfDTC bitfield. AutoPulse
uses these bits.

| Bit | Mask | Name | Meaning |
|---|---|---|---|
| 0 | 0x01 | testFailed | The test is failing on the most recent sample |
| 1 | 0x02 | testFailedThisOperationCycle | The test has failed at some point this cycle |
| 2 | 0x04 | pendingDTC | A fault seen this cycle, not yet confirmed |
| 3 | 0x08 | confirmedDTC | The fault has been confirmed and stored |
| 4 | 0x10 | testNotCompletedSinceLastClear | The test has not finished since the last clear |
| 5 | 0x20 | testFailedSinceLastClear | The test has failed since the last clear, a latch |
| 6 | 0x40 | testNotCompletedThisOperationCycle | The test has not finished this cycle |
| 7 | 0x80 | warningIndicatorRequested | A warning lamp has been requested |

### The SAE J2012 code format and how 0x0C1500 becomes P0C15

A DTC is stored as three bytes. The first two encode the displayed code and the third is a failure
type byte that does not appear in the short display string. The top two bits of the first byte pick
the letter. 00 is P for powertrain, 01 is C for chassis, 10 is B for body, and 11 is U for network.
The remaining 14 bits render as four hex digits.

Take the stored code 0x0C1500. The first byte is 0x0C, the second is 0x15, and the third is 0x00.

```
byte0 = 0x0C = 0b00001100
top two bits = 00  ->  letter P
value = (0x0C & 0x3F) << 8 | 0x15 = 0x0C15
display = P + 0C15  =  P0C15
```

The failure type byte 0x00 is carried in storage and used by extended reports, but it is not part
of the P0C15 string.

### The codes this project can raise

The ECU evaluates a fixed catalogue of conditions once per simulation step. The exact trigger for
each code is below.

| Stored code | Display | Description | Condition that raises it |
|---|---|---|---|
| 0x0C1500 | P0C15 | Motor over-temperature | MotorTemp above 120 degC |
| 0x0C7300 | P0C73 | Inverter over-temperature | InverterTemp above 110 degC |
| 0x0C5400 | P0C54 | Drive motor over-current | MotorCurrent magnitude above 900 A |
| 0x0A0B00 | P0A0B | Battery isolation fault | An injected isolation fault is active |
| 0x0A8000 | P0A80 | Replace hybrid battery pack | PackHealthSOH below 70 percent |

### Debounce

A single noisy sample should not latch a fault. Real ECUs debounce a condition across several
samples before they store a code, and AutoPulse does the same. On every evaluation the testFailed
and testFailedSinceLastClear bits follow the current sample immediately, but the confirmedDTC bit is
only set after the condition has held for three consecutive evaluations. When the condition clears,
testFailed drops and the debounce counter resets, yet a code that was already confirmed stays
confirmed until a successful ClearDiagnosticInformation. This models an ECU that latches a
confirmed fault so a workshop can still read it after the fault goes quiet.

## Steering fault codes

The steer by wire ECU carries its own fault model that is separate from the UDS DTC store above. It
does not travel over ISO-TP or UDS. The ECU publishes its live state and its latched fault bits
directly on its CAN telemetry, on `SbwState` in message 0x310 and `SbwFaultCode` in message 0x311,
so a reader sees the steering health in the normal signal stream.

`SbwFaultCode` is an 8 bit field. Five bits are defined and each is latched by its own debounced
monitor in `firmware/src/sbw_safety.c`. The bit names and order match the DBC comment on
`SbwFaultCode` so the CAN telemetry needs no translation.

| Bit | Mask | Name | Meaning | Debounce |
|---|---|---|---|---|
| 0 | 0x01 | rack position implausible | The measured rack position disagrees with the integral of commanded velocity beyond tolerance | 100 cycles, 100 ms |
| 1 | 0x02 | rack over current | Rack motor current stays above the over current limit | 50 cycles, 50 ms |
| 2 | 0x04 | command rate exceeded | The hand wheel command slews faster than a physical limit | 20 cycles, 20 ms |
| 3 | 0x08 | sensor out of range | A sensor reads outside its physical envelope | 10 cycles, 10 ms |
| 4 | 0x10 | watchdog expired | The control loop failed to kick the safety monitor | 5 missed kicks |

Each monitor runs every 1 kHz cycle. A condition must hold for the whole debounce window before the
bit latches, so a single noisy sample can never trip a steering fault. Once a bit latches it stays
latched until a power cycle.

### The steering state machine

The fault bits drive a state machine with five states, `INIT`, `SELFTEST`, `NORMAL`, `DEGRADED`, and
`FAILSAFE`, whose values match `VAL_ 784 SbwState` in the DBC. The ECU leaves `INIT` at once for
`SELFTEST`, holds there for 10 cycles to let the sensors settle and the plausibility model seed, and
then enters `NORMAL` only if no fault is present. A single latched fault demotes `NORMAL` to
`DEGRADED`, where torque and current authority are halved. A severe fault, meaning rack over current
or watchdog, or two or more simultaneous faults, escalates to `FAILSAFE`, where the rack is held with
light damping and the feedback actuator gives passive damping only. The state only ever moves toward
the safer end, so steering degrades rather than switching off, and recovery from `FAILSAFE` requires
a fresh init that models a power cycle.

## A worked multi frame VIN read

The VIN is 17 ASCII bytes. With the SID and DID echo in front, the response is 20 bytes, which does
not fit in a single frame, so ISO-TP segments it. The stored VIN is `AUTOPULSE0SIM0001`. The full
exchange is below with the tester on the left and the ECU on the right.

```
Tester 0x7E0 ->  03 22 F1 90 AA AA AA AA      Single Frame, ReadDataByIdentifier DID F190
ECU    0x7E8 <-  10 14 62 F1 90 41 55 54      First Frame, total length 0x014 = 20 bytes
Tester 0x7E0 ->  30 00 00 AA AA AA AA AA      Flow Control, ContinueToSend, BlockSize 0, STmin 0
ECU    0x7E8 <-  21 4F 50 55 4C 53 45 30      Consecutive Frame, sequence 1
ECU    0x7E8 <-  22 53 49 4D 30 30 30 31      Consecutive Frame, sequence 2
```

Reassembling the payload gives 62 F1 90 followed by the 17 VIN bytes. The response SID 0x62 is the
request SID 0x22 plus 0x40, the DID F190 is echoed, and the ASCII bytes 41 55 54 4F 50 55 4C 53 45
30 53 49 4D 30 30 30 31 spell AUTOPULSE0SIM0001. The First Frame carried the first 6 payload bytes,
the tester answered with a Flow Control to permit the rest, and the two Consecutive Frames carried
the remaining 14 bytes in order. This single read exercises the entire ISO-TP path, which is why
the VIN read is the canonical proof that the transport works.
