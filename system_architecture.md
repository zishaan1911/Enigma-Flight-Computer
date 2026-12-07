# Enigma-01 System Architecture

## Overview
Enigma-01 is a 38 mm airframe dual-deploy high-power rocket flight computer built around a **28.0 × 85.0 × 1.6 mm 4-layer ENIG PCB** (`F.Cu / In1.Cu GND / In2.Cu 3V3+VBAT_PYRO / B.Cu`) and an **STM32F405RGT6** (168 MHz ARM Cortex-M4F). All hardware generation, embedded firmware, 6-DOF SITL simulation, 3D visualization, and automated testing are written strictly in C/C++20.

## Architectural Layers
1. **Single-Source-of-Truth 1:1 Hardware Model (`hardware/`)**
   - `enigma::hw::BoardSpec` defines exact millimeter placement, pads, 3D component solids (LQFP-64 gull-wing leads, MS5611 vented cap, MAX-M10S RF shield, SX1262 + 868 MHz pi-matching + dual u.FL, 4× pyro MOSFETs + 3.5 mm screw terminals, JST-XH 2S LiPo, USB-C, bottom-side microSD), 4-layer copper tracks, and vias.
   - `run_board_drc()` enforces keep-in margins, M2.5 mounting-hole keepouts, and zero component-to-component 3D collisions.
   - `enigma_pcb_gen` exports KiCad 8/9 (`.kicad_pro`, `.kicad_sch`, `.kicad_pcb`), ISO 10303-21 STEP AP214 (`enigma01_assembly.step`), per-part VRML 2.0 (`.wrl`), Wavefront OBJ/MTL, and JLCPCB BOM/CPL CSVs into `hardware/out/`.

2. **Hardware-Abstracted Flight Firmware (`firmware/`)**
   - `enigma::hal::IHal` decouples all register-level C++ drivers (`Bmi088`, `Adxl375`, `Ms5611`, `MaxM10s`, `Sx1262`, `W25q128`, `PyroController`) and flight core (`VerticalKalman`, `MahonyAhrs`, `FlightStateMachine`, `TelemetryCodec`, `FlightComputer`) from the MCU.
   - `firmware/hal/stm32f405/` provides bare-metal STM32F405RGT6 register access, 168 MHz PLL startup, vector table, and `STM32F405RGTx_FLASH.ld` for ARM cross-compilation via `cmake/arm-none-eabi-gcc.cmake`.
   - Sensor fusion blends BMI088 (±24g) into ADXL375 (±200g) above 20g and activates barometric Mach lockout above 240 m/s.
   - Pyro safety requires both the physical J7 arming screw-switch (`pyro_hw_armed()`) and software arming before any MOSFET gate (`Q1–Q4`) can energize.

3. **6-DOF SITL & Native 3D PCB Visualizer (`sim/`, `viewer/`)**
   - `SitlHal` implements `IHal` over `RocketSim` (ISA atmosphere, Mach drag + baro shockwave, solid motor thrust curve, drogue/main parachute aerodynamics, and full MS5611 PROM inversion).
   - `enigma_viewer` renders the exact `BoardSpec` 1:1 3D assembly in OpenGL/GLFW with toggleable 4-layer X-Ray, live glowing LEDs (`D1–D4`), pyro ignition flashes, AHRS attitude motion, and live flight HUD.
