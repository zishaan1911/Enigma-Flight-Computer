#include "enigma/drivers/bmi088.hpp"

#include <cmath>

namespace enigma::drivers {

namespace {
constexpr float kG = 9.80665f;
constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
}

bool Bmi088::read_accel_reg(uint8_t reg, uint8_t* out, size_t len) {
    // BMI088 accelerometer SPI read has 1 dummy byte after address
    uint8_t tx[16]{};
    uint8_t rx[16]{};
    if (len + 2 > sizeof(tx)) return false;
    tx[0] = static_cast<uint8_t>(reg | 0x80u);
    if (!hal_.spi_transfer(hal::SpiBus::SPI1_Sensors, hal::ChipSelect::BMI088_Accel, tx, rx, len + 2)) {
        return false;
    }
    for (size_t i = 0; i < len; ++i) out[i] = rx[i + 2];
    return true;
}

bool Bmi088::write_accel_reg(uint8_t reg, uint8_t val) {
    uint8_t tx[2]{static_cast<uint8_t>(reg & 0x7Fu), val};
    return hal_.spi_transfer(hal::SpiBus::SPI1_Sensors, hal::ChipSelect::BMI088_Accel, tx, nullptr, 2);
}

bool Bmi088::read_gyro_reg(uint8_t reg, uint8_t* out, size_t len) {
    uint8_t tx[16]{};
    uint8_t rx[16]{};
    if (len + 1 > sizeof(tx)) return false;
    tx[0] = static_cast<uint8_t>(reg | 0x80u);
    if (!hal_.spi_transfer(hal::SpiBus::SPI1_Sensors, hal::ChipSelect::BMI088_Gyro, tx, rx, len + 1)) {
        return false;
    }
    for (size_t i = 0; i < len; ++i) out[i] = rx[i + 1];
    return true;
}

bool Bmi088::write_gyro_reg(uint8_t reg, uint8_t val) {
    uint8_t tx[2]{static_cast<uint8_t>(reg & 0x7Fu), val};
    return hal_.spi_transfer(hal::SpiBus::SPI1_Sensors, hal::ChipSelect::BMI088_Gyro, tx, nullptr, 2);
}

bool Bmi088::init() {
    uint8_t acc_id = 0, gyro_id = 0;
    // Dummy read switches BMI088 accel into SPI mode
    read_accel_reg(0x00, &acc_id, 1);
    if (!read_accel_reg(0x00, &acc_id, 1) || acc_id != kAccelChipId) return false;
    if (!read_gyro_reg(0x00, &gyro_id, 1) || gyro_id != kGyroChipId) return false;

    // Power on accel, configure ±24g range (0x03) and 400 Hz ODR (0xAA)
    write_accel_reg(0x7D, 0x04);
    write_accel_reg(0x41, 0x03);
    write_accel_reg(0x40, 0xAA);

    // Configure gyro ±2000 deg/s (0x00) and 400 Hz ODR / 47 Hz BW (0x03)
    write_gyro_reg(0x0F, 0x00);
    write_gyro_reg(0x10, 0x03);
    return true;
}

ImuSample Bmi088::read() {
    ImuSample s;
    uint8_t abuf[6]{}, gbuf[6]{};
    if (!read_accel_reg(0x12, abuf, 6)) return s;
    if (!read_gyro_reg(0x02, gbuf, 6)) return s;

    auto i16 = [](uint8_t lo, uint8_t hi) -> int16_t {
        return static_cast<int16_t>(static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8));
    };

    // ±24g scale: raw / 32768 * 24g
    constexpr float kAccScale = (24.0f * kG) / 32768.0f;
    // ±2000 deg/s scale: raw / 32768 * 2000 deg/s
    constexpr float kGyroScale = (2000.0f * kDegToRad) / 32768.0f;

    s.ax_mps2 = static_cast<float>(i16(abuf[0], abuf[1])) * kAccScale;
    s.ay_mps2 = static_cast<float>(i16(abuf[2], abuf[3])) * kAccScale;
    s.az_mps2 = static_cast<float>(i16(abuf[4], abuf[5])) * kAccScale;

    s.gx_rads = static_cast<float>(i16(gbuf[0], gbuf[1])) * kGyroScale;
    s.gy_rads = static_cast<float>(i16(gbuf[2], gbuf[3])) * kGyroScale;
    s.gz_rads = static_cast<float>(i16(gbuf[4], gbuf[5])) * kGyroScale;
    s.valid = true;
    return s;
}

} // namespace enigma::drivers
