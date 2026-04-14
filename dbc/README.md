# DBC Signal Database

This directory holds `autopulse_ev.dbc`, the single source of truth for every CAN signal in the
project. This page explains the DBC format as AutoPulse uses it, how to add a signal, and the one
arithmetic rule that governs whether a signal can represent its declared range.

## What a DBC file is

DBC is the signal database format the automotive industry standardised on. A DBC file lists every
message a bus carries and, for each message, every signal packed into its 8 data bytes. It records
where each signal starts, how many bits it spans, its byte order, whether it is signed, and the
factor and offset that convert the raw bits into a physical value. Vector, PEAK, and Kvaser tools
all read DBC, which is why it is the natural interchange format for a project like this one.

## The BO_ and SG_ grammar

Two line types carry almost all the meaning. `BO_` declares a message and `SG_` declares a signal
inside the message above it. Here is a labelled message from the file.

```
BO_ 256 MotorStatus: 8 MotorController
 SG_ MotorRPM : 0|16@1+ (0.5,0) [0|18000] "rpm" Dashboard,Diagnostics
```

The `BO_` line reads field by field.

```
BO_            message keyword
256            CAN id in decimal, which is 0x100
MotorStatus    message name
8              payload length in bytes
MotorController  sending node
```

The `SG_` line reads field by field.

```
SG_            signal keyword
MotorRPM       signal name
0              start bit
16             bit length
@1             byte order, @1 is Intel little endian and @0 is Motorola big endian
+              sign, + is unsigned and - is signed two's complement
(0.5,0)        factor and offset, physical equals raw times 0.5 plus 0
[0|18000]      declared physical minimum and maximum
"rpm"          unit
Dashboard,Diagnostics  receiving nodes
```

The file also uses `CM_` for comments and `VAL_` for enumerations that name the discrete values of
a signal, such as gear positions. The AutoPulse parser reads `BO_`, `SG_`, `CM_`, and `VAL_`, and
it skips every other DBC construct without complaint. That parser lives in
[decoder/dbc_parser.py](../decoder/dbc_parser.py).

## How to add a signal

1. Find the `BO_` message you want to extend, or add a new `BO_` line for a new message.
2. Add a `SG_` line under it. Pick a start bit and length that do not overlap an existing signal
   in the same message, and keep the whole thing inside the 64 bits of the payload.
3. Choose a factor and offset so the encodable range covers your declared minimum and maximum. The
   next section explains that check.
4. Optionally add a `CM_ SG_` comment and a `VAL_` table for enumerated values.
5. Nothing else needs to change. Both the C++ encoder and the Python decoder pick up the new
   signal from the file on the next run.

## The encodable range rule

A signal stores an integer in a fixed number of bits, so the factor has to be large enough that
the field can reach the declared maximum. The rule is short.

```
factor * (2 ^ bits - 1) must be at least (maximum - offset)
```

MotorRPM is the worked example. It declares a range of 0 to 18000 rpm in a 16 bit unsigned field.
A 16 bit field holds 0 to 65535 raw counts.

```
factor 0.25 gives 65535 * 0.25 = 16383.75 rpm, which cannot reach 18000
factor 0.50 gives 65535 * 0.50 = 32767.5  rpm, which covers 18000 with margin
```

That is why MotorRPM uses a factor of 0.5 rather than the finer 0.25 you might reach for first.
Picking too small a factor silently clamps every value near the top of the range, which is a subtle
bug that only shows up at high rpm. The full range table for all 68 signals is in
[docs/SIGNAL_REFERENCE.md](../docs/SIGNAL_REFERENCE.md).

## One file, two implementations

The whole point of the DBC is that it is read by both sides. The C++ simulator reads the same
layout described here to encode signals into frames, and the Python backend reads this file to
decode them. The bit packing in [simulator/include/signal.hpp](../simulator/include/signal.hpp) and
[decoder/frame_decoder.py](../decoder/frame_decoder.py) is line aligned so the two agree bit for
bit. If they ever disagreed, a value encoded by the simulator would decode to something else in
Python, so the shared file is what keeps them honest.

## Why the file is named autopulse_ev.dbc

The file is named `autopulse_ev.dbc` on purpose. It is an original signal database written for this
project. It is not a real Tesla, Rivian, or any other manufacturer database, and it is not a leaked
or reverse engineered one. The signal layouts follow the same conventions a production DBC uses, so
the decoding skills transfer, but the names, IDs, and bit positions are invented here. Naming it
after a real vehicle would falsely imply it came from that vehicle, and that would be dishonest.
