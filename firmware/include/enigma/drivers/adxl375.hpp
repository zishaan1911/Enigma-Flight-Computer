#pragma once

#include "enigma/hal.hpp"
#include <cstdint>

namespace enigma::drivers {

struct HighGSample {
    float ax_mps2{0.0f};
    float ay_mps2{0.0f};
    float az_mps2{0.0f};
    bool valid{false};
};

class Adxl375 {
public:
    explicit Adxl375(hal::IHal& hal) : hal_(hal) {}
    bool init();
    HighGSample read();

    static constexpr uint8_t kDevId = 0xE5;
    static constexpr float kLsbPerG = 1.0f / 0.049f; // 49 mg/LSB

private:
    hal::IHal& hal_;
};

} // namespace enigma::drivers
