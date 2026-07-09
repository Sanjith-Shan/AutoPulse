# Signal Reference

Every signal AutoPulse carries is defined once in [dbc/autopulse_ev.dbc](../dbc/autopulse_ev.dbc).
This page transcribes that file so a reader can see the full signal map without parsing the DBC
by hand. If a value here ever disagrees with the DBC, the DBC wins, because both the C++ encoder
and the Python decoder read the DBC and never read this page.

The database holds 14 messages and 68 signals. Columns follow the DBC signal grammar. Start bit
and length are in bits. Byte order is Intel for little endian and Motorola for big endian. Range
is the declared physical minimum and maximum. Physical value equals raw times factor plus offset.

## A note on MotorRPM and its factor of 0.5

MotorRPM uses a factor of 0.5 rather than the 0.25 you might expect from a torque or speed signal.
The reason is encodable span. A 16 bit unsigned field holds 0 to 65535 raw counts. At a factor of
0.25 the largest representable value is 65535 times 0.25, which is 16383.75 rpm. That cannot reach
the 18000 rpm mechanical limit of the motor. A factor of 0.5 gives a span of 0 to 32767.5 rpm,
which covers 18000 rpm with headroom to spare. This is the encodable range rule in action. Factor
times two raised to the bit count must span the declared range, or values near the top saturate.

---

## 0x100 MotorStatus

Sender MotorController. Length 8 bytes. Rate 100 Hz. Primary motor controller status broadcast.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| MotorRPM | 0 | 16 | Intel | No | 0.5 | 0 | 0 to 18000 | rpm | Rotor speed. Factor 0.5 covers the 18000 rpm limit across 16 bits. |
| MotorTorque | 16 | 16 | Intel | Yes | 0.1 | 0 | -500 to 500 | Nm | Positive under drive, negative during regenerative braking. |
| MotorTemp | 32 | 8 | Intel | No | 1 | -40 | -40 to 215 | degC | Stator winding temperature. |
| InverterTemp | 40 | 8 | Intel | No | 1 | -40 | -40 to 215 | degC | Power stage temperature. |
| MotorState | 48 | 4 | Intel | No | 1 | 0 | 0 to 15 | | 0 Off, 1 Standby, 2 Drive, 3 Regen, 4 Fault. |
| MotorDerateActive | 52 | 1 | Intel | No | 1 | 0 | 0 to 1 | | Torque limiting active due to a thermal or electrical limit. |

## 0x101 MotorPower

Sender MotorController. Length 8 bytes. Rate 100 Hz.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| MotorPower | 0 | 16 | Intel | Yes | 0.05 | 0 | -300 to 300 | kW | Mechanical shaft power, negative during regen. |
| MotorCurrent | 16 | 16 | Intel | Yes | 0.1 | 0 | -1000 to 1000 | A | Phase current magnitude, signed by direction. |
| MotorDCVoltage | 32 | 16 | Intel | No | 0.01 | 0 | 0 to 450 | V | DC link voltage at the inverter. |
| MotorEfficiency | 48 | 8 | Intel | No | 0.5 | 0 | 0 to 100 | % | Instantaneous drive efficiency. |

## 0x200 BatteryPackState

Sender BatteryManagement. Length 8 bytes. Rate 10 Hz.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| PackSOC | 0 | 16 | Intel | No | 0.01 | 0 | 0 to 100 | % | Pack state of charge. |
| PackVoltage | 16 | 16 | Intel | No | 0.01 | 0 | 0 to 450 | V | Pack terminal voltage. |
| PackCurrent | 32 | 16 | Intel | Yes | 0.1 | 0 | -1000 to 1000 | A | Positive when discharging, negative when charging. |
| PackPower | 48 | 16 | Intel | Yes | 0.05 | 0 | -300 to 300 | kW | Pack power flow. |

## 0x201 BatteryCellVoltage

Sender BatteryManagement. Length 8 bytes. Rate 10 Hz.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| CellVoltageMin | 0 | 16 | Intel | No | 0.0001 | 0 | 0 to 5 | V | Lowest cell voltage in the pack. |
| CellVoltageMax | 16 | 16 | Intel | No | 0.0001 | 0 | 0 to 5 | V | Highest cell voltage in the pack. |
| CellVoltageAvg | 32 | 16 | Intel | No | 0.0001 | 0 | 0 to 5 | V | Mean cell voltage. |
| CellVoltageDelta | 48 | 16 | Intel | No | 0.0001 | 0 | 0 to 1 | V | Spread between highest and lowest cell. A rising delta indicates imbalance. |

## 0x202 BatteryCellTemp

Sender BatteryManagement. Length 8 bytes. Rate 10 Hz. Encoded big endian to mirror the mixed byte
orders found on real vehicle buses. This message exercises the Motorola decode path.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| CellTempMin | 7 | 16 | Motorola | No | 0.1 | -40 | -40 to 100 | degC | Coldest cell temperature. |
| CellTempMax | 23 | 16 | Motorola | No | 0.1 | -40 | -40 to 100 | degC | Hottest cell temperature. |
| CellTempAvg | 39 | 16 | Motorola | No | 0.1 | -40 | -40 to 100 | degC | Mean cell temperature. |
| CoolantFlowRate | 55 | 8 | Motorola | No | 0.5 | 0 | 0 to 100 | L/min | Battery loop coolant flow. |

## 0x203 BatteryStatus

Sender BatteryManagement. Length 8 bytes. Rate 10 Hz. Fault flags occupy byte 0.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| ChargeState | 0 | 3 | Intel | No | 1 | 0 | 0 to 7 | | 0 Idle, 1 Discharging, 2 Charging, 3 Balancing, 4 Fault. |
| ContactorClosed | 3 | 1 | Intel | No | 1 | 0 | 0 to 1 | | High voltage contactor state. |
| IsolationFault | 4 | 1 | Intel | No | 1 | 0 | 0 to 1 | | High voltage isolation loss detected. |
| OverTempFault | 5 | 1 | Intel | No | 1 | 0 | 0 to 1 | | Pack temperature over limit. |
| OverCurrentFault | 6 | 1 | Intel | No | 1 | 0 | 0 to 1 | | Pack current over limit. |
| BalancingActive | 7 | 1 | Intel | No | 1 | 0 | 0 to 1 | | Cell balancing in progress. |
| PackEnergyRemaining | 8 | 16 | Intel | No | 0.01 | 0 | 0 to 100 | kWh | Usable energy left in the pack. |
| PackHealthSOH | 24 | 8 | Intel | No | 0.5 | 0 | 0 to 100 | % | State of health relative to a new pack. |

## 0x300 VehicleDynamics

Sender VehicleControl. Length 8 bytes. Rate 50 Hz.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| VehicleSpeed | 0 | 16 | Intel | No | 0.01 | 0 | 0 to 300 | km/h | Longitudinal ground speed. |
| SteeringAngle | 16 | 16 | Intel | Yes | 0.1 | 0 | -720 to 720 | deg | Steering wheel angle. |
| LongitudinalAccel | 32 | 16 | Intel | Yes | 0.001 | 0 | -20 to 20 | m/s^2 | Fore and aft acceleration. |
| YawRate | 48 | 16 | Intel | Yes | 0.01 | 0 | -200 to 200 | deg/s | Rotation rate about the vertical axis. |

## 0x301 VehicleState

Sender VehicleControl. Length 8 bytes. Rate 50 Hz.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| GearPosition | 0 | 4 | Intel | No | 1 | 0 | 0 to 4 | | 0 Park, 1 Reverse, 2 Neutral, 3 Drive. |
| ThrottlePosition | 8 | 8 | Intel | No | 0.5 | 0 | 0 to 100 | % | Accelerator pedal demand. |
| Odometer | 16 | 32 | Intel | No | 0.001 | 0 | 0 to 4294967 | km | Cumulative distance. 32 bits at 0.001 km covers 4.29 million km. |
| TripDistance | 48 | 16 | Intel | No | 0.01 | 0 | 0 to 655 | km | Distance since the last trip reset. |

## 0x400 BrakeStatus

Sender BrakeSystem. Length 8 bytes. Rate 100 Hz.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| BrakePedalPosition | 0 | 8 | Intel | No | 0.5 | 0 | 0 to 100 | % | Brake pedal travel. |
| BrakePressure | 8 | 16 | Intel | No | 0.01 | 0 | 0 to 250 | bar | Hydraulic brake pressure. |
| RegenBrakeTorque | 24 | 16 | Intel | Yes | 0.1 | 0 | -500 to 0 | Nm | Regenerative braking torque, always negative or zero. |
| ABSActive | 40 | 1 | Intel | No | 1 | 0 | 0 to 1 | | Anti lock braking intervening. |
| ESCActive | 41 | 1 | Intel | No | 1 | 0 | 0 to 1 | | Electronic stability control intervening. |
| BrakeLightOn | 42 | 1 | Intel | No | 1 | 0 | 0 to 1 | | Brake light commanded on. |

## 0x401 WheelSpeeds

Sender BrakeSystem. Length 8 bytes. Rate 100 Hz. Individual wheel speed sensors used by ABS and
stability control.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| WheelSpeedFL | 0 | 16 | Intel | No | 0.01 | 0 | 0 to 300 | km/h | Front left wheel speed. |
| WheelSpeedFR | 16 | 16 | Intel | No | 0.01 | 0 | 0 to 300 | km/h | Front right wheel speed. |
| WheelSpeedRL | 32 | 16 | Intel | No | 0.01 | 0 | 0 to 300 | km/h | Rear left wheel speed. |
| WheelSpeedRR | 48 | 16 | Intel | No | 0.01 | 0 | 0 to 300 | km/h | Rear right wheel speed. |

## 0x500 ThermalStatus

Sender ThermalSystem. Length 8 bytes. Rate 5 Hz.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| CoolantTemp | 0 | 16 | Intel | No | 0.1 | -40 | -40 to 150 | degC | Powertrain coolant loop temperature. |
| RadiatorFanSpeed | 16 | 8 | Intel | No | 0.5 | 0 | 0 to 100 | % | Radiator fan duty. |
| PumpSpeed | 24 | 8 | Intel | No | 0.5 | 0 | 0 to 100 | % | Coolant pump duty. |
| ChillerActive | 32 | 1 | Intel | No | 1 | 0 | 0 to 1 | | Refrigerant chiller engaged for battery cooling. |
| HeaterActive | 33 | 1 | Intel | No | 1 | 0 | 0 to 1 | | Coolant heater engaged. |

## 0x501 CabinClimate

Sender ThermalSystem. Length 8 bytes. Rate 5 Hz.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| CabinTemp | 0 | 16 | Intel | No | 0.1 | -40 | -40 to 85 | degC | Cabin interior temperature. |
| AmbientTemp | 16 | 16 | Intel | No | 0.1 | -40 | -40 to 85 | degC | Outside air temperature. |
| HVACMode | 32 | 3 | Intel | No | 1 | 0 | 0 to 4 | | 0 Off, 1 Heating, 2 Cooling, 3 Auto, 4 Defrost. |
| HVACPowerDraw | 40 | 8 | Intel | No | 0.05 | 0 | 0 to 12 | kW | Climate system electrical draw. |

## 0x310 SteerByWireStatus

Sender SteeringECU. Length 8 bytes. Rate 100 Hz. Produced by the steer by wire control firmware.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| RoadWheelAngleCmd | 0 | 16 | Intel | Yes | 0.01 | 0 | -45 to 45 | deg | Commanded road wheel angle from the steering ratio. |
| RoadWheelAngleMeas | 16 | 16 | Intel | Yes | 0.01 | 0 | -45 to 45 | deg | Measured road wheel angle tracked by the rack loop. |
| RackForce | 32 | 16 | Intel | Yes | 1 | 0 | -12000 to 12000 | N | Estimated rack force from motor current. |
| HandwheelTorque | 48 | 12 | Intel | Yes | 0.02 | 0 | -40 to 40 | Nm | Torque commanded to the hand wheel feedback actuator. |
| SbwState | 60 | 4 | Intel | No | 1 | 0 | 0 to 15 | | 0 Init, 1 SelfTest, 2 Normal, 3 Degraded, 4 Failsafe. |

## 0x311 SteerByWireActuator

Sender SteeringECU. Length 8 bytes. Rate 100 Hz.

| Signal | Start bit | Length | Byte order | Signed | Factor | Offset | Range | Unit | Description |
|---|---|---|---|---|---|---|---|---|---|
| RackMotorCurrent | 0 | 16 | Intel | Yes | 0.1 | 0 | -200 to 200 | A | Rack actuator motor current. |
| RackMotorTemp | 16 | 8 | Intel | No | 1 | -40 | -40 to 215 | degC | Rack actuator motor temperature. |
| FeedbackMotorCurrent | 24 | 16 | Intel | Yes | 0.01 | 0 | -20 to 20 | A | Hand wheel feedback actuator current. |
| SbwFaultCode | 40 | 8 | Intel | No | 1 | 0 | 0 to 255 | | Fault bit field. See docs/DIAGNOSTICS.md for the bit meanings. |
| ControlLoopUtil | 48 | 8 | Intel | No | 0.5 | 0 | 0 to 100 | % | Fraction of the 1 kHz control period the loop consumes. |
| RackPosition | 56 | 8 | Intel | Yes | 1 | 0 | -80 to 80 | mm | Linear rack travel from centre. |
