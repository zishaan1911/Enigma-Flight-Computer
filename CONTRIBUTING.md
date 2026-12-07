# Contributing to Enigma-01

## Engineering Standards
- **100% C/C++20**: All firmware, hardware generators, physics simulation, tests, and visualizers are written strictly in C/C++20.
- **Zero Warnings**: All native targets compile with `-Wall -Wextra -Werror -Wpedantic`.
- **Hardware DRC Required**: Any edit to `hardware/src/board_spec.cpp` must pass `run_board_drc()` with zero 3D component collisions, mounting-hole keepout violations, or board edge keep-in violations.
- **SITL Flight Verification**: Any edit to sensor drivers, Kalman filter, AHRS, pyro interlocks, or state machine must pass the full `enigma_tests` suite (including nominal 3.4 km dual-deploy and >35g transonic Mach-lockout flights).

## Local Verification
```bash
cmake -S . -B build -G Ninja
cmake --build build
./build/enigma_pcb_gen hardware/out
./build/enigma_tests
```

## Pull Requests
1. Keep commits small, scoped, and atomic (`feat(hw):`, `feat(drv):`, `fix(core):`, `test:`, `docs:`).
2. Verify all CI checks pass before requesting review.
