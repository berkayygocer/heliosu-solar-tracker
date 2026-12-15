# HelioSu — Dual-Axis Solar Tracker with Smart Drip Irrigation

![HelioSu](images/cover.jpg)

**HelioSu** (*helios* = sun, *su* = water) is an off-grid unit for small farmers: four solar panels follow the sun on two axes, charge a LiFePO4 battery and run a drip-irrigation pump **only when the soil needs water**.

This repository holds the **control software and hardware logic**: ESP32 firmware, a hardware-independent control library, unit tests and a full-day closed-loop simulation.

*Multidisciplinary Design Project, Yıldız Technical University — Group 3, 7 students from mechatronics, mechanical and industrial engineering. I lead the team and own the requirements (WP 1.1) and the tracking and wind-stow software (WP 3.2).*

## One simulated day

The real control code running against a plant model on 15 July at the Davutpaşa campus, with a cloud at noon, a storm at 15:00 and an azimuth sensor mounted 2° off:

![One-day simulation](images/day_simulation.png)

| | Target | Simulated day |
|---|---|---|
| Energy vs. the same panels fixed at 30° south | ≥ +20 % | **+50 %** (clear July day; the annual estimate in the report is +28 %) |
| Pointing error while tracking | < 2° | **0.40° mean**, 1.96° max — LDRs remove the 2° sensor error |
| Time to the flat stow position at ≥ 14 m/s | ≤ 90 s | **25 s** (worst case from 80°: ≈ 67 s) |
| Self-consumption | < 40 Wh/day | **≈ 34 Wh/day** |
| Water | −20 % vs. timer irrigation | pump ran **38 min**, only when the soil fell below 0.24 m³/m³ (timer comparison: field test) |

The plant model is deliberately simple (clear-sky irradiance, ideal drives): it exercises the control logic, it does not predict the prototype's yield. Those numbers come from the field test.

## How it works

```mermaid
stateDiagram-v2
  direction LR
  [*] --> NIGHT
  NIGHT --> TRACK: sun > 2°
  TRACK --> NIGHT: sun < −1°
  TRACK --> STOW_TEST: weekly, calm, SoC ≥ 50 %
  STOW_TEST --> TRACK: flat reached (timed)
  TRACK --> WIND_STOW: 1-min mean ≥ 14 m/s or gust ≥ 20 m/s
  NIGHT --> WIND_STOW
  WIND_STOW --> TRACK: 15 min below 9 m/s
  TRACK --> LOW_BATTERY: SoC < 20 %
  LOW_BATTERY --> TRACK: SoC ≥ 25 %
  TRACK --> FAULT: stall / sensor / end switch
  FAULT --> TRACK: reset button or POST /reset
```

Modes are chosen by priority every second: **FAULT > WIND_STOW > LOW_BATTERY > NIGHT > STOW_TEST > TRACK**.

- **Tracking.** Every minute the sun's position is computed from the DS3231 clock (NOAA equations, checked against pvlib's NREL SPA to 0.03°). The panel azimuth follows the sun's azimuth (60°–300°, worm-gear slew drive) and the tilt follows the sun's zenith angle (0°–80°, linear actuator). Four LDRs in a shadow box add a small correction, `e = (E − W) / (E + W)`, at most ±5°, ignored under clouds.
- **Axis control.** Each axis starts moving when its error exceeds 1° and stops inside 0.3°, slowing down over the last 5°. The drives are self-locking, so the motors are off most of the time. Stalls and unexpected end-switch hits stop the axis.
- **Wind stow.** At a 1-minute mean of 14 m/s or a 3-second gust of 20 m/s the array goes flat; it returns after 15 minutes below 9 m/s. A weekly stow test in calm weather proves the drive still works.
- **Night.** Flat and facing east, ready for sunrise.
- **Irrigation (FAO-56, tomato on loam).** Pump on below 0.24 m³/m³, off at 0.28. Battery below 30 %: no pumping; 30–50 %: only while the PV covers the pump; above 50 %: may run from the battery. Each run is limited to 20 min with 10 min rest (the soil sensor catches up), plus a daily limit.
- **Battery.** LiFePO4 voltage is almost flat, so SoC comes from coulomb counting (INA226 shunt), reset at full charge and near empty.

Wiring, pin map, part choices and the failure table: **[docs/hardware.md](docs/hardware.md)**.

## Repository structure

```
heliosu-solar-tracker/
├── firmware/                    PlatformIO project (ESP32, Arduino framework)
│   ├── platformio.ini
│   ├── include/config.h         pins, I²C addresses, sensor calibration
│   ├── src/main.cpp             20 Hz axis loop, 1 Hz control loop, Wi-Fi status, watchdog
│   ├── src/sensors.cpp          register-level drivers: DS3231, MPU-6050, AS5600, ADS1115, INA226
│   └── lib/heliosu/src/         hardware-independent core (also runs on a PC)
│       ├── sun_position.*       NOAA solar position
│       ├── tracker.*            mode state machine, targets, LDR correction, stow test
│       ├── axis.*               position controller, limits, stall detection
│       ├── irrigation.*         soil + battery pump rules, run and daily limits
│       ├── battery.*            LiFePO4 state of charge
│       └── wind.*               1-min mean and 3-s gust
├── tests/                       88 unit tests
├── sim/                         one-day closed-loop simulation + plot
├── docs/hardware.md             block diagram, pin map, parts, failure handling
└── images/
```

## Build and run

**Firmware** — install [PlatformIO](https://platformio.org/) (e.g. the VS Code extension), then:

```bash
cd firmware
pio run -t upload        # build and flash the ESP32
pio device monitor       # 115200 baud log
```

Set the Wi-Fi network in `include/config.h` to read the live state at `http://<esp32-ip>/status` (JSON: mode, sun, targets, wind, battery, soil, pump, sensor health). `POST /reset` clears a fault.

**Unit tests** (any PC with g++):

```bash
cd tests
g++ -std=c++17 -O2 -I../firmware/lib/heliosu/src test_core.cpp ../firmware/lib/heliosu/src/*.cpp -o test_core
./test_core              # 88 checks, 0 failed
```

**Simulation** (g++ and Python with pandas + matplotlib):

```bash
cd sim
g++ -std=c++17 -O2 -I../firmware/lib/heliosu/src simulate_day.cpp ../firmware/lib/heliosu/src/*.cpp -o simulate_day
./simulate_day > day.csv
python plot_day.py day.csv ../images/day_simulation.png
```

## Status

Course project completed in Fall 2026: requirements, concept and sizing, control software, unit tests and simulation. The firmware is verified on a PC (tests and closed-loop simulation); measurements on a hardware prototype are the next step.

## License

MIT — see [LICENSE](LICENSE).
