# Enigma-01 — 38 mm Dual-Deploy Rocket Flight Computer

> Built with **Antigravity**

**Enigma-01** is a complete, 1:1-accurate **38 mm airframe high-power rocket flight computer** — spanning a **28.0 × 85.0 × 1.6 mm 4-layer ENIG PCB** (KiCad 8/9 + STEP AP214 + VRML 2.0 + JLCPCB BOM/CPL), bare-metal **STM32F405RGT6** C/C++20 firmware, a **6-DOF rocket physics SITL simulator**, and a **native OpenGL 3.3 + GLFW 1:1 3D PCB & live telemetry visualizer**.

---

## Hardware Architecture (Real 1:1 Electronics)

| Subsystem | Part / MPN | Package | Interface / Notes |
| :--- | :--- | :--- | :--- |
| **Form Factor** | 4-Layer FR-4 ENIG (`28.0 × 85.0 × 1.6 mm`) | `F.Cu / In1 GND / In2 PWR / B.Cu` | Fits 38 mm avionics bay; 4× M2.5 mounting holes |
| **MCU (`U1`)** | STMicroelectronics `STM32F405RGT6` | LQFP-64 (`10×10 mm`, 0.5 mm pitch) | 168 MHz Cortex-M4F, 1 MB Flash, 192 KB RAM, SWD 10-pin |
| **6-Axis IMU (`U2`)** | Bosch `BMI088` | LGA-16 (`3.0×4.5 mm`) | ±24g accel + ±2000°/s gyro on `SPI1` |
| **High-G Accel (`U3`)** | Analog Devices `ADXL375BCCZ` | LGA-14 (`3.0×5.0 mm`) | ±200g shock/boost accel on `SPI1` (seamless >20g handoff) |
| **Barometer (`U4`)** | TE Connectivity `MS5611-01BA03` | LGA-8 (`5.0×3.0 mm`, stainless cap) | 24-bit pressure/temp on `SPI1` (2nd-order PROM math) |
| **GNSS (`U5`, `J2`)** | u-blox `MAX-M10S-00B` + Hirose `u.FL` | LCC-18 (`10.1×9.7 mm`) | `UART1` UBX-NAV-PVT + PPS, 50 Ω microstrip |
| **LoRa RF (`U6`, `J3`)** | Semtech `SX1262IMLTRT` + Hirose `u.FL` | QFN-24 (`4.0×4.0 mm`) | **868.1 MHz EU ISM**, 32 MHz TCXO, pi-matching + via fence |
| **Black-Box (`U7`, `J4`)** | Winbond `W25Q128JVSIQ` + Molex `503398-1892` | SOIC-8 + bottom microSD slot | 16 MB G-shock-immune NOR flash (`SPI2`) + 4-bit SDIO |
| **Power (`J5`, `U8`, `U9`, `J6`)** | 2S LiPo `JST-XH` + `TPS62130` + `TPS7A2033` + `USB-C` | 3.3V 3A buck + low-noise analog LDO | Reverse-polarity MOSFET (`Q5`), USB-C config port |
| **4× Pyro (`J7–J9`, `Q1–Q4`)** | 4× `IRLML6344` + 2× 4-pin 3.5 mm screw terminals | Drogue, Main, Aux1, Aux2 | Hardware `J7` arming interlock + ADC continuity + `0.1 Ω` sense |

---

## Firmware & Flight Software (100% C/C++20)

- **3-State Vertical Kalman Filter** (`firmware/src/core/kalman.cpp`): Fuses `BMI088` (±24g) into `ADXL375` (±200g) above 20g and activates **barometric Mach lockout** (`|v| > 240 m/s`) to reject transonic static-port pressure spikes.
- **Mahony Quaternion AHRS** (`firmware/src/core/attitude.cpp`): Real-time 3D orientation & tilt-angle estimation.
- **Dual-Deploy Flight State Machine** (`firmware/src/core/flight_sm.cpp`): `BOOT → PAD_IDLE → ARMED → BOOST → COAST → APOGEE → DROGUE → MAIN → LANDED` with timed backup drogue (`Aux1`) and backup main (`Aux2`).
- **Pyro Safety Interlocks** (`firmware/src/drivers/pyro.cpp`): Hardware `J7` arming switch **and** software arming required before any MOSFET gate can fire; automatic pulse cutoff timers and ADC e-match continuity sensing.
- **868 MHz LoRa Binary Telemetry** (`firmware/src/core/telemetry.cpp`): 40-byte packed binary telemetry frames protected by CRC-16/CCITT.

---

## Build, Test & Run

### 1. Native Host Build (MSYS2 MinGW64 / Linux / macOS)
```powershell
cmake -S . -B build -G Ninja
cmake --build build
```

### 2. Generate KiCad 8/9 Project, 1:1 STEP/VRML/OBJ & JLCPCB BOM/CPL
```powershell
.\build\enigma_pcb_gen.exe hardware/out
```

### 3. Run Automated Hardware DRC, Driver & 6-DOF SITL Test Suite
```powershell
.\build\enigma_tests.exe
```

### 4. Launch Interactive OpenGL 3.3 + GLFW 1:1 3D PCB & Live Flight Visualizer
```powershell
.\build\enigma_viewer.exe
```
Controls: **Mouse Drag / Scroll** Orbit & Zoom · **`Space`** Ignite J350W SITL Flight · **`R`** Reset · **`X`** 4-Layer X-Ray · **`I`** Inner GND/PWR Planes · **`T`/`B`** Top/Bottom View · **`A`** Live AHRS Attitude.

### 5. Cross-Compile Bare-Metal STM32F405RGT6 Firmware
```bash
cmake -S . -B build-stm32 -G Ninja -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake
cmake --build build-stm32
```

---

## Repository Layout
```text
├── CMakeLists.txt           # Top-level C++20 build system
├── cmake/                   # ARM Cortex-M4F cross-compile toolchain
├── hardware/                # Single-source-of-truth 1:1 BoardSpec, DRC, KiCad & 3D CAD exporters
├── firmware/                # STM32F405 bare-metal HAL, 7 sensor/actuator drivers & flight core
├── sim/                     # 6-DOF 38mm HPR rocket physics simulator & SITL HAL
├── viewer/                  # Native OpenGL + GLFW 1:1 3D PCB & live telemetry visualizer
└── tests/                   # Automated C++20 DRC, unit & 6-DOF SITL test suite
```

> **Safety Notice**: High-power rocketry pyrotechnic charges and ejection systems are hazardous. Always bench-test hardware arming interlocks, continuity sense currents, and MOSFET failsafes before ground or flight testing.

## License
[MIT](LICENSE)
