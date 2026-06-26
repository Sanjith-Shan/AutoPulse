# Steer by wire steering ECU firmware

A freestanding C11 control module for the steer by wire steering ECU on the AutoPulse EV.
It closes a 1 kHz loop that tracks a commanded road wheel angle with the rack actuator and
synthesises hand wheel torque with the feedback actuator, all under a fault monitor and a
safety state machine that degrades steering rather than switching it off.

## What it is

There is no mechanical column between the hand wheel and the rack. The ECU reads the
driver's hand wheel angle, maps it through a speed scheduled steering ratio to a road wheel
angle target, drives the rack to that target with a cascaded controller, and manufactures
the torque the driver feels at the wheel. Because steering is safety critical, every
actuator command is gated by a state machine that can only move toward the safer end.

## Layout

```
firmware/
  include/
    sbw_fixed.h     Q16.16 saturating fixed point, header only
    sbw_config.h    physical limits, gains, safety thresholds, all compile time Q16.16
    sbw_pid.h       discrete PID with anti windup and a filtered derivative
    sbw_control.h   steering ratio, cascaded rack controller, feedback synthesis
    sbw_safety.h    fault bits, state enum, monitor and state machine
    sbw_ecu.h       public SI float interface for the simulator and the host runner
  src/
    sbw_pid.c sbw_control.c sbw_safety.c sbw_ecu.c
  host/
    sbw_sim_main.c  standalone runner, closes the loop against a rack plant, prints CSV
  tests/
    test_sbw.cpp    GoogleTest suite
    CMakeLists.txt
  CMakeLists.txt
```

## Design rules

- C11. The library builds under `-std=c11 -Wall -Wextra -Wpedantic -Werror -Wconversion`.
- The control and safety translation units include only `<stdint.h>`, `<stdbool.h>`,
  `<stddef.h>`, and `<string.h>`. No math library, no stdio, no malloc, no floating point
  in the hot path. This mirrors a motor control MCU with no hardware FPU.
- The inner loop math is Q16.16 saturating fixed point, so it is bit for bit deterministic.
  Every control constant is a compile time Q16.16 value, so the loop never runs a floating
  point instruction. The public boundary is SI float and the conversion is isolated at the
  edge in `sbw_ecu.c`.
- No dynamic allocation and no global mutable state. All state lives in a caller owned
  `sbw_ecu_t` which the caller places on the stack. Any number of ECUs run side by side.

## Control law

1. A variable steering ratio maps hand wheel degrees to a road wheel angle target. The
   ratio is larger and less direct at low speed and smaller and more direct at high speed.
2. The road wheel target becomes a rack position target through the rack geometry, and a
   slew rate limit turns a hand wheel step into a ramp the mechanism can follow.
3. A cascaded controller drives the rack. The outer position PID produces a rack velocity
   target and the inner velocity PID produces the motor voltage.
4. The feedback actuator torque is a return to centre term proportional to road wheel
   angle, a damping term proportional to hand wheel rate, and a road feel term proportional
   to the estimated rack force. The sum opposes the driver, which is the source of feel.

## Safety

Five monitors run every step and each latches one fault bit after a debounce.

| bit | fault | trip condition |
| --- | --- | --- |
| 0 | rack position implausible | measured rack disagrees with the integral of commanded velocity |
| 1 | rack over current | rack current above the limit for the debounce window |
| 2 | command rate | hand wheel command slews faster than a physical limit |
| 3 | sensor range | any sensor outside its physical range |
| 4 | watchdog | the control loop failed to kick |

The state machine is `INIT -> SELFTEST -> NORMAL`. A single safety relevant fault demotes
`NORMAL` to `DEGRADED` where torque and current authority are halved. A severe fault, which
is over current or watchdog, or two or more simultaneous faults, escalates to `FAILSAFE`
where the rack is held with light damping and the feedback actuator gives passive damping
only. The state only moves toward the safer end. Steering degrades, it never simply cuts
out, because a driver mid corner is far worse off with steering that toggles than with
steering that stays predictable at reduced authority. The state values and fault bits match
the DBC `SbwState` and `SbwFaultCode` definitions so the CAN telemetry needs no translation.

## Build and run

Standalone build of the library, the host runner, and the tests.

```
cmake -S firmware -B build/firmware -DCMAKE_BUILD_TYPE=Release
cmake --build build/firmware -j8
(cd build/firmware && ctest --output-on-failure)
```

Run the host loop with a fault injection.

```
./build/firmware/sbw_host --duration 5 --profile sweep --inject-fault
```

Flags are `--duration <seconds>`, `--profile <center|step|sine|sweep>`, and
`--inject-fault`. The runner prints a CSV trace to stdout and announces the fault reaction
on stderr.
