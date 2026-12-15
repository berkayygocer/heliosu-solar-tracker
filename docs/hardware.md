# Hardware design

![System architecture](../images/architecture.jpg)

## Block diagram

```mermaid
flowchart LR
  subgraph POWER["Power path (24 V)"]
    PV["4 × 110 Wp PV<br/>440 Wp"] --> MPPT["MPPT charger<br/>100 V / 30 A"]
    MPPT --> SH2["PV shunt<br/>INA226 0x41"] --> BUS(("24 V bus"))
    BAT["LiFePO4 25.6 V 50 Ah<br/>+ BMS"] <--> SH1["battery shunt<br/>INA226 0x40"] <--> BUS
    BUS --> F1["fuse 40 A"] --> DRV["2 × BTS7960"]
    BUS --> F2["fuse 10 A"] --> PUMP["24 V DC pump<br/>MOSFET + diode"]
    BUS --> BUCK["buck 24 → 5 V"] --> ESP
  end
  subgraph CTRL["Control"]
    ESP["ESP32 DevKitC"]
    I2C{{"I²C bus"}}
    ESP --- I2C
    I2C --- RTC["DS3231 clock"]
    I2C --- ADS["ADS1115 + 4 LDRs"]
    I2C --- IMU["MPU-6050 tilt"]
    I2C --- AS["AS5600 azimuth"]
    ANE["cup anemometer"] -- "GPIO 23 (interrupt)" --> ESP
    SOIL["capacitive soil sensor"] -- "GPIO 36 (ADC1)" --> ESP
    LIM["4 × NC end switches"] --> ESP
  end
  ESP -- "PWM" --> DRV
  DRV --> AZM(("azimuth<br/>worm slew drive"))
  DRV --> TLT(("tilt<br/>linear actuator"))
  ESP -- "GPIO 13" --> PUMP
```

## Why these parts

| Function | Part | Reason |
|---|---|---|
| Controller | **ESP32 DevKitC** | Two cores, enough PWM channels, Wi-Fi for monitoring, low cost |
| Time | **DS3231** RTC (±2 ppm, coin cell) | The sun position is computed from the clock: about 1 min of drift costs only 0.25°. NTP corrects it once a day when Wi-Fi is up |
| Azimuth angle | **AS5600** magnetic encoder on the column | Absolute 12-bit angle (0.09°), contactless, no homing needed after a power cut |
| Tilt angle | **MPU-6050** accelerometer on the panel frame | Measures the panel tilt directly against gravity, independent of the actuator stroke |
| Light sensors | **4 LDRs** in a cross-shaped shadow box + **ADS1115** | The ESP32's own ADC is noisy and non-linear; a 16-bit ADC makes the small east/west difference usable |
| Battery / PV | **2 × INA226** with 75 mV / 50 A shunts | Battery current for coulomb counting (LiFePO4 voltage is too flat for SoC), PV power for the pump rule |
| Wind | Cup anemometer with reed contact | One pulse per turn, counted by an interrupt; ~0.67 m/s per Hz |
| Soil | Capacitive soil-moisture sensor v1.2 | No exposed electrodes to corrode; calibrated with oven-dried samples |
| Drives | **2 × BTS7960** (43 A H-bridge) | One per axis, PWM speed control, enable pin to switch the driver off when idle |
| Pump switch | **IRLZ44N** logic-level MOSFET + flyback diode | Switches the 24 V pump from a 3.3 V GPIO |

## ESP32 pin map

| GPIO | Function | Notes |
|---|---|---|
| 21 / 22 | I²C SDA / SCL | 4.7 kΩ pull-ups to 3.3 V, 100 kHz |
| 25 / 26 / 27 | Azimuth BTS7960 RPWM / LPWM / EN | 20 kHz PWM |
| 32 / 33 / 14 | Tilt BTS7960 RPWM / LPWM / EN | 20 kHz PWM |
| 16 / 17 | Azimuth end switches min / max | NC to GND, internal pull-up |
| 18 / 19 | Tilt end switches min / max | NC to GND, internal pull-up |
| 23 | Anemometer | interrupt, falling edge, 2 ms debounce |
| 36 | Soil-moisture sensor | ADC1 (ADC2 does not work while Wi-Fi is on) |
| 13 | Pump MOSFET gate | 100 Ω series, 10 kΩ pull-down |
| 4 | Push button | short press = reset a fault |
| 2 | Status LED | steady = tracking, slow blink = night / stow, fast blink = fault |

I²C addresses: DS3231 `0x68`, MPU-6050 `0x69` (AD0 tied high, because the RTC uses 0x68), ADS1115 `0x48`, INA226 `0x40` (battery) and `0x41` (PV), AS5600 `0x36`.

## Light-sensor shadow box

Four LDRs sit in the four quadrants of a small cross-shaped shadow wall mounted in the panel plane. When the panel points straight at the sun all four are equally lit. If the sun drifts east, the west LDR falls into the shadow of the wall:

```
e_EW = (E − W) / (E + W)        e_TB = (T − B) / (T + B)
```

`e` is converted to an estimated pointing error (≈ 20° per unit of `e`, set by the wall height). The tracker trusts the sensors only when a pair is bright enough (clouds make them useless), applies half the error per minute and never more than ±5° in total. They correct what the clock cannot know: a few degrees of mounting or sensor error.

## Designed for failures

| Failure | What the firmware does |
|---|---|
| Storm (1-min mean ≥ 14 m/s or 3-s gust ≥ 20 m/s) | Tilt to flat (0°) within 90 s, azimuth stays; released only after 15 min below 9 m/s |
| Storm while an axis is in fault | Tilt still goes flat (or retracts blind to the end switch) |
| Tilt sensor lost | Stow and night moves retract the actuator to the bottom end switch |
| Azimuth sensor or RTC lost | FAULT: motors off, the self-locking drives hold, LED blinks fast |
| Motor stalls (< 0.2° in 5 s) | FAULT, motor off — protects the drive and the H-bridge |
| End switch pressed unexpectedly | FAULT (the switch and the angle sensor disagree) |
| Broken end-switch wire | NC wiring reads as "pressed": the axis cannot run past the end |
| Battery < 20 % | LOW_BATTERY: no tracking, no pump; energy is kept for one stow |
| Soil sensor reads impossible values | Pump off ("soil sensor fault") |
| Firmware hangs | Hardware watchdog restarts the ESP32 after 8 s |
| Stow never tested | Weekly automatic stow test in calm weather, result reported on `/status` |

## Self-consumption

Target: under 40 Wh/day. The drivers are switched off with their EN pins when the axes are still, the axes move only when the error exceeds 1°, and Wi-Fi uses modem sleep. The one-day simulation gives about 34 Wh/day (≈ 19 Wh motors + ≈ 14 Wh controller); this must be confirmed with the power logger on the prototype.

## To verify on the prototype

- Actuator force and stroke against the tilt moment; slew-drive torque against the wind moment at 14 m/s
- Real axis speeds (the simulation assumes 0.6 °/s azimuth, 1.2 °/s tilt → worst-case stow from 80° in ≈ 67 s)
- LDR gain (degrees per unit of `e`) from the shadow-wall height
- Soil-sensor calibration with oven-dried samples (target ±0.03 m³/m³)
- Long I²C cables to the panel frame (MPU-6050, ADS1115): keep them short, twisted, or use a bus extender
