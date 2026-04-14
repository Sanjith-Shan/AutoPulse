# A Short Primer on CAN

This page is for a reader who has never touched a vehicle bus. It explains what CAN is, how it
carries data, and how AutoPulse decodes a real frame by hand. No prior automotive knowledge is
assumed.

## What CAN is and why it exists

CAN stands for Controller Area Network. It is a serial bus that lets the many computers inside a
vehicle talk to each other over a single shared pair of wires. Before CAN, every sensor and
actuator needed its own dedicated wire to every module that cared about it. A modern car has
dozens of electronic control units, so that point to point approach produced looms that were
heavy, expensive, and fragile. Bosch introduced CAN in the 1980s to replace those looms with one
two wire differential bus that every module shares.

Two wires named CAN High and CAN Low carry the signal as a voltage difference between them. Using
the difference rather than an absolute voltage makes the bus robust to electrical noise, because
noise tends to shift both wires together and cancels out in the difference. The bus is also
deterministic, which means the highest priority message always wins access within a bounded time.
That property matters when a brake controller and a radio both want to talk at once.

## Arbitration, or how the bus decides who talks

Every message starts with an arbitration ID. Lower numeric IDs have higher priority. When two
nodes begin transmitting at the same instant, they compare their IDs bit by bit while they send.
A zero bit is dominant and a one bit is recessive, so a node sending a one that sees a zero on the
bus knows a higher priority message is present and it backs off immediately. The winner keeps
transmitting without any corruption or retry. This is called non destructive bitwise arbitration,
and it is why a critical low ID message never has to wait for a chatty high ID message to finish.

## The frame format

A classic CAN data frame carries a handful of fields. The important ones for decoding are the
arbitration ID, the Data Length Code or DLC, and up to 8 bytes of payload. The DLC states how many
of those 8 bytes are valid. A CRC field protects the whole frame and the controller checks it for
us, so software usually sees only the ID, the DLC, and the data bytes. AutoPulse models exactly
this in `CANFrame`, which holds an id, a dlc, and an 8 byte data array.

## Packing signals into 8 bytes

Eight bytes is only 64 bits, so a message packs several physical quantities into those bits. Each
packed quantity is a signal. A signal is described by a start bit, a bit length, a byte order, a
factor, and an offset. The raw integer pulled from the bits becomes a physical value through one
formula.

```
physical = raw * factor + offset
```

A DBC file is the document that records every one of these definitions for a whole vehicle. DBC is
the format the automotive industry standardised on, and every major tool from Vector, PEAK, and
Kvaser reads it. The DBC is the shared contract between the module that encodes a signal and the
tool that decodes it. AutoPulse stores its contract in `dbc/autopulse_ev.dbc`, and both the C++
encoder and the Python decoder read that one file.

This matters for electric vehicles in particular. An EV has no engine bus in the old sense, but it
has a battery management system reporting cell voltages and temperatures, a motor inverter
reporting torque and speed, and a thermal system managing pack cooling, all of them exchanging
hundreds of frames per second over CAN. Reading that traffic is the baseline skill for working on
EV software.

## Decoding a real frame by hand

Take message 0x100 MotorStatus from the AutoPulse DBC. Suppose we read this 8 byte payload off the
bus.

```
byte index   0    1    2    3    4    5    6    7
value      0x10 0x27 0x24 0xFA 0x55 0x5A 0x02 0x00
```

MotorRPM sits at start bit 0, is 16 bits long, is little endian, and uses factor 0.5 with offset
0. Little endian means byte 0 is the least significant byte. So the raw value is byte 1 shifted up
by 8 plus byte 0.

```
raw = (0x27 << 8) | 0x10 = 0x2710 = 10000
MotorRPM = 10000 * 0.5 + 0 = 5000 rpm
```

MotorTorque sits at start bit 16, is 16 bits long, is little endian, is signed, and uses factor
0.1 with offset 0. It occupies bytes 2 and 3.

```
raw = (0xFA << 8) | 0x24 = 0xFA24 = 64036
```

Because the signal is signed, that 16 bit field is a two's complement number. The top bit is set,
so the value is negative. Subtract 2 raised to the 16 to recover the signed value.

```
signed = 64036 - 65536 = -1500
MotorTorque = -1500 * 0.1 + 0 = -150.0 Nm
```

A negative torque is the motor braking regeneratively rather than driving. The decoder in
`decoder/frame_decoder.py` performs exactly these steps, and you can verify the arithmetic against
`simulator/include/signal.hpp`.

## Intel versus Motorola byte order

Byte order is the single most confusing part of CAN, so it deserves a clear picture. There are two
conventions. Intel, also called little endian and written `@1` in a DBC, places the start bit at
the least significant bit and grows upward. Motorola, also called big endian and written `@0`,
places the start bit at the most significant bit and grows downward within a byte before crossing
into the next byte.

Consider a 16 bit value 0x02BC that we want to store starting at the top of byte 0.

```
Intel  (@1, little endian), start bit 0
  byte 0 holds the low  half  0xBC
  byte 1 holds the high half  0x02

Motorola (@0, big endian), start bit 7
  byte 0 holds the high half  0x02
  byte 1 holds the low  half  0xBC
```

The two layouts put the same number in the opposite bytes. Getting this wrong is the classic CAN
decoding bug, because a value that looks almost right is often a byte order mistake. The AutoPulse
DBC deliberately encodes message 0x202 BatteryCellTemp in Motorola order so the decoder is forced
to handle both conventions correctly. The re indexing trick that makes the Motorola walk a simple
loop is documented in `simulator/include/signal.hpp`.
