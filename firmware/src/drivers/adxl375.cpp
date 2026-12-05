#include "enigma/drivers/adxl375.hpp"

namespace enigma::drivers {

namespace {
constexpr float kG = 9.80665f;
constexpr float kMps2PerLsb = 0.049f * kG;
}

bool Adxl375::init() {
    uint8_t tx[2]{0x80u | 0x00u, 0x00u};
    uint8_t rx[2]{};
    if (!hal_.spi_transfer(hal::SpiBus::SPI1_Sensors, hal::ChipSelect::ADXL375, tx, rx, 2)) {
        return false;
    }
    if (rx[1] != kDevId) return false;

    // 400 Hz ODR (BW_RATE = 0x0C), Measurement mode (POWER_CTL = 0x08)
    uint8_t bw[2]{0x2Cu, 0x0Cu};
    uint8_t pwr[2]{0x2Du, 0x08u};
    hal_.spi_transfer(hal::SpiBus::SPI1_Sensors, hal::ChipSelect::ADXL375, bw, nullptr, 2);
    hal_.spi_transfer(hal::SpiBus::SPI1_Sensors, hal::ChipSelect::ADXL375, pwr, nullptr, 2);
    return true;
}

HighGSample Adxl375::read() {
    HighGSample s;
    uint8_t tx[7]{static_cast<uint8_t>(0x80u | 0x40u | 0x32u), 0, 0, 0, 0, 0, 0};
    uint8_t rx[7]{};
    if (!hal_.spi_transfer(hal::SpiBus::SPI1_Sensors, hal::ChipSelect::ADXL375, tx, rx, 7)) {
        return s;
    }
    auto i16 = [](uint8_t lo, uint8_t hi) -> int16_t {
        return static_cast<int16_t>(static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8));
    };
    s.ax_mps2 = static_cast<float>(i16(rx[1], rx[2])) * kMps2PerLsb;
    s.ay_mps2 = static_cast<float>(i16(rx[3], rx[4])) * kMps2PerLsb;
    s.az_mps2 = static_cast<float>(i16(rx[5], rx[6])) * kMps2PerLsb;
    s.valid = true;
    return s;
}

} // namespace enigma::drivers
