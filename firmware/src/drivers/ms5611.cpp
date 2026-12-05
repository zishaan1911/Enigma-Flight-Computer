#include "enigma/drivers/ms5611.hpp"

#include <cmath>

namespace enigma::drivers {

bool Ms5611::init() {
    uint8_t rst = 0x1Eu;
    if (!hal_.spi_transfer(hal::SpiBus::SPI1_Sensors, hal::ChipSelect::MS5611, &rst, nullptr, 1)) {
        return false;
    }
    hal_.delay_us(3000);

    // Read factory calibration PROM C1..C6 (commands 0xA2..0xAC)
    for (size_t i = 0; i < 6; ++i) {
        uint8_t tx[3]{static_cast<uint8_t>(0xA2u + i * 2u), 0, 0};
        uint8_t rx[3]{};
        if (!hal_.spi_transfer(hal::SpiBus::SPI1_Sensors, hal::ChipSelect::MS5611, tx, rx, 3)) {
            return false;
        }
        prom_[i] = static_cast<uint16_t>((static_cast<uint16_t>(rx[1]) << 8) | rx[2]);
        if (prom_[i] == 0 || prom_[i] == 0xFFFF) return false;
    }
    return true;
}

uint32_t Ms5611::read_adc(uint8_t cmd) {
    hal_.spi_transfer(hal::SpiBus::SPI1_Sensors, hal::ChipSelect::MS5611, &cmd, nullptr, 1);
    hal_.delay_us(1000);
    uint8_t tx[4]{0x00u, 0, 0, 0};
    uint8_t rx[4]{};
    hal_.spi_transfer(hal::SpiBus::SPI1_Sensors, hal::ChipSelect::MS5611, tx, rx, 4);
    return (static_cast<uint32_t>(rx[1]) << 16) |
           (static_cast<uint32_t>(rx[2]) << 8) |
            static_cast<uint32_t>(rx[3]);
}

void Ms5611::compensate(const std::array<uint16_t, 6>& prom,
                        uint32_t d1_raw, uint32_t d2_raw,
                        float& out_pressure_pa, float& out_temp_c) {
    const int64_t c1 = prom[0];
    const int64_t c2 = prom[1];
    const int64_t c3 = prom[2];
    const int64_t c4 = prom[3];
    const int64_t c5 = prom[4];
    const int64_t c6 = prom[5];

    const int64_t dT = static_cast<int64_t>(d2_raw) - (c5 << 8);
    int64_t temp = 2000 + ((dT * c6) >> 23);

    int64_t off  = (c2 << 16) + ((c4 * dT) >> 7);
    int64_t sens = (c1 << 15) + ((c3 * dT) >> 8);

    // 2nd-order low-temperature compensation (per TE MS5611 datasheet)
    int64_t t2 = 0, off2 = 0, sens2 = 0;
    if (temp < 2000) {
        t2 = (dT * dT) >> 31;
        int64_t dt_low = temp - 2000;
        off2 = (5 * dt_low * dt_low) >> 1;
        sens2 = (5 * dt_low * dt_low) >> 2;
        if (temp < -1500) {
            int64_t dt_vlow = temp + 1500;
            off2 += 7 * dt_vlow * dt_vlow;
            sens2 += (11 * dt_vlow * dt_vlow) >> 1;
        }
    }
    temp -= t2;
    off  -= off2;
    sens -= sens2;

    const int64_t p_mbar_x100 = (((static_cast<int64_t>(d1_raw) * sens) >> 21) - off) >> 15;
    out_temp_c = static_cast<float>(temp) * 0.01f;
    out_pressure_pa = static_cast<float>(p_mbar_x100); // 1 mbar * 100 = 1 Pa
}

float Ms5611::pressure_to_altitude_m(float pressure_pa, float ref_pa) {
    if (pressure_pa <= 100.0f || ref_pa <= 100.0f) return 0.0f;
    return 44330.0f * (1.0f - std::pow(pressure_pa / ref_pa, 0.19029495f));
}

BaroSample Ms5611::read(float sea_level_pa) {
    BaroSample s;
    uint32_t d1 = read_adc(0x46u); // D1 OSR=2048
    uint32_t d2 = read_adc(0x56u); // D2 OSR=2048
    if (d1 == 0 || d2 == 0) return s;

    compensate(prom_, d1, d2, s.pressure_pa, s.temperature_c);
    s.altitude_m = pressure_to_altitude_m(s.pressure_pa, sea_level_pa);
    s.valid = true;
    return s;
}

} // namespace enigma::drivers
