cmake_minimum_required(VERSION 3.20)
project(enigma01 VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

option(ENIGMA_BUILD_STM32 "Cross-compile bare-metal STM32F405RGT6 ELF" OFF)
option(ENIGMA_BUILD_VIEWER "Build native OpenGL 3.3 + GLFW 3D PCB & telemetry viewer" ON)

if(ENIGMA_BUILD_STM32)
    add_executable(enigma01_stm32.elf
        firmware/hal/stm32f405/startup_stm32f405.c
        firmware/hal/stm32f405/stm32_hal.cpp
        firmware/src/drivers/bmi088.cpp
        firmware/src/drivers/adxl375.cpp
        firmware/src/drivers/ms5611.cpp
        firmware/src/drivers/max_m10s.cpp
        firmware/src/drivers/sx1262.cpp
        firmware/src/drivers/w25q128.cpp
        firmware/src/drivers/pyro.cpp
        firmware/src/core/kalman.cpp
        firmware/src/core/attitude.cpp
        firmware/src/core/telemetry.cpp
        firmware/src/core/flight_sm.cpp
        firmware/src/flight_computer.cpp
        firmware/src/main_stm32.cpp
    )
    target_include_directories(enigma01_stm32.elf PRIVATE
        firmware/include
        firmware/hal/stm32f405
    )
    target_compile_definitions(enigma01_stm32.elf PRIVATE ENIGMA_STM32F405=1)
    target_compile_options(enigma01_stm32.elf PRIVATE
        -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
        -ffunction-sections -fdata-sections -fno-exceptions -fno-rtti
        -Wall -Wextra -Werror -Os
    )
    target_link_options(enigma01_stm32.elf PRIVATE
        -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
        -T${CMAKE_CURRENT_SOURCE_DIR}/firmware/hal/stm32f405/STM32F405RGTx_FLASH.ld
        -Wl,--gc-sections -Wl,-Map=enigma01_stm32.map
        --specs=nosys.specs --specs=nano.specs
    )
    return()
endif()

# Strict warnings for all native host targets
set(ENIGMA_WARN_FLAGS -Wall -Wextra -Werror -Wpedantic)

# 1. 1:1 Hardware Spec & CAD/KiCad Generator Library
add_library(enigma_hardware STATIC
    hardware/src/board_spec.cpp
    hardware/src/kicad_exporter.cpp
    hardware/src/cad_exporter.cpp
)
target_include_directories(enigma_hardware PUBLIC hardware/include)
target_compile_options(enigma_hardware PRIVATE ${ENIGMA_WARN_FLAGS})

add_executable(enigma_pcb_gen hardware/src/main_pcb_gen.cpp)
target_link_libraries(enigma_pcb_gen PRIVATE enigma_hardware)
target_compile_options(enigma_pcb_gen PRIVATE ${ENIGMA_WARN_FLAGS})

# 2. Flight Computer Firmware Core (compiled natively for SITL & tests)
add_library(enigma_firmware STATIC
    firmware/src/drivers/bmi088.cpp
    firmware/src/drivers/adxl375.cpp
    firmware/src/drivers/ms5611.cpp
    firmware/src/drivers/max_m10s.cpp
    firmware/src/drivers/sx1262.cpp
    firmware/src/drivers/w25q128.cpp
    firmware/src/drivers/pyro.cpp
    firmware/src/core/kalman.cpp
    firmware/src/core/attitude.cpp
    firmware/src/core/telemetry.cpp
    firmware/src/core/flight_sm.cpp
    firmware/src/flight_computer.cpp
)
target_include_directories(enigma_firmware PUBLIC firmware/include)
target_compile_options(enigma_firmware PRIVATE ${ENIGMA_WARN_FLAGS})

# 3. 6-DOF Rocket Physics Simulator & SITL HAL
add_library(enigma_sim STATIC
    sim/src/rocket_sim.cpp
    sim/src/sitl_hal.cpp
)
target_include_directories(enigma_sim PUBLIC sim/include)
target_link_libraries(enigma_sim PUBLIC enigma_firmware)
target_compile_options(enigma_sim PRIVATE ${ENIGMA_WARN_FLAGS})

# 4. Native OpenGL 3.3 + GLFW 1:1 3D PCB & Telemetry Visualizer
if(ENIGMA_BUILD_VIEWER)
    find_package(OpenGL REQUIRED)
    find_library(GLFW_LIBRARY NAMES glfw3 glfw libglfw3 HINTS C:/msys64/mingw64/lib REQUIRED)
    find_path(GLFW_INCLUDE_DIR GLFW/glfw3.h HINTS C:/msys64/mingw64/include REQUIRED)

    add_executable(enigma_viewer
        viewer/src/renderer.cpp
        viewer/src/hud.cpp
        viewer/src/main_viewer.cpp
    )
    target_include_directories(enigma_viewer PRIVATE
        viewer/include
        ${GLFW_INCLUDE_DIR}
    )
    target_link_libraries(enigma_viewer PRIVATE
        enigma_hardware
        enigma_sim
        ${GLFW_LIBRARY}
        OpenGL::GL
    )
    if(WIN32)
        target_link_libraries(enigma_viewer PRIVATE gdi32 user32 kernel32)
    endif()
    target_compile_options(enigma_viewer PRIVATE ${ENIGMA_WARN_FLAGS})
endif()

# 5. Automated C++20 Test Suite
add_executable(enigma_tests tests/test_main.cpp)
target_link_libraries(enigma_tests PRIVATE enigma_hardware enigma_sim)
target_compile_options(enigma_tests PRIVATE ${ENIGMA_WARN_FLAGS})

enable_testing()
add_test(NAME enigma_all_tests COMMAND enigma_tests)
