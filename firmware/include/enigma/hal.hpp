#pragma once

#include <cstddef>
#include <cstdint>

namespace enigma::hal {

enum class SpiBus : uint8_t {
    SPI1_Sensors = 0, // BMI088, ADXL375, MS5611
    SPI2_RfFlash = 1  // SX1262 (868 MHz), W25Q128JV
};

enum class ChipSelect : uint8_t {
    BMI088_Accel = 0,
    BMI088_Gyro  = 1,
    ADXL375      = 2,
    MS5611       = 3,
    SX1262       = 4,
    W25Q128      = 5
};

enum class AdcChannel : uint8_t {
    PyroCont1 = 0,
    PyroCont2 = 1,
    PyroCont3 = 2,
    PyroCont4 = 3,
    VbatSense = 4,
    PyroArmSense = 5
};

enum class LedId : uint8_t {
    Power = 0, // D1 Green
    Armed = 1, // D2 Red
    Gps   = 2, // D3 Blue
    Tx    = 3  // D4 Amber
};

class IHal {
public:
    virtual ~IHal() = default;

    // Monotonic clock
    virtual uint64_t micros() const = 0;
    virtual void delay_us(uint32_t us) = 0;

    // SPI full-duplex transfer with automatic chip select assertion
    virtual bool spi_transfer(SpiBus bus, ChipSelect cs,
                              const uint8_t* tx, uint8_t* rx, size_t len) = 0;

    // UART1 (u-blox MAX-M10S GNSS)
    virtual size_t uart_read(uint8_t* buf, size_t max_len) = 0;
    virtual size_t uart_write(const uint8_t* buf, size_t len) = 0;

    // ADC1 (12-bit, returns millivolts)
    virtual float adc_read_volts(AdcChannel ch) = 0;

    // Pyro MOSFET gate outputs (0..3 -> Q1..Q4)
    virtual void pyro_set_gate(uint8_t channel, bool fire) = 0;

    // Hardware arming switch state (true when J7 screw switch is closed & VBAT_PYRO present)
    virtual bool pyro_hw_armed() const = 0;

    // Status LEDs (D1..D4) & Piezo Buzzer (BZ1)
    virtual void led_set(LedId led, bool on) = 0;
    virtual void buzzer_set(uint16_t freq_hz, bool on) = 0;
};

} // namespace enigma::hal
