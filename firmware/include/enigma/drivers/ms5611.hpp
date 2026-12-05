#pragma once

#include "enigma/hal.hpp"
#include <array>
#include <cstdint>

namespace enigma::drivers {

struct BaroSample {
    float pressure_pa{101325.0f};
    float temperature_c{20.0f};
    float altitude_m{0.0f};
    bool valid{false};
};

class Ms5611 {
public:
    explicit Ms5611(hal::IHal& hal) : hal_(hal) {}
    bool init();
    BaroSample read(float sea_level_pa = 101325.0f);

    // Pure datasheet 2nd-order compensation (also directly unit-testable)
    static void compensate(const std::array<uint16_t, 6>& prom,
                           uint32_t d1_raw, uint32_t d2_raw,
                           float& out_pressure_pa, float& out_temp_c);

    static float pressure_to_altitude_m(float pressure_pa, float ref_pa = 101325.0f);

private:
    hal::IHal& hal_;
    std::array<uint16_t, 6> prom_{};
    uint32_t read_adc(uint8_t cmd);
};

} // namespace enigma::drivers
