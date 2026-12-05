#pragma once

#include "enigma/hal.hpp"
#include <cstdint>

namespace enigma::drivers {

struct ImuSample {
    float ax_mps2{0.0f};
    float ay_mps2{0.0f};
    float az_mps2{0.0f};
    float gx_rads{0.0f};
    float gy_rads{0.0f};
    float gz_rads{0.0f};
    bool valid{false};
};

class Bmi088 {
public:
    explicit Bmi088(hal::IHal& hal) : hal_(hal) {}
    bool init();
    ImuSample read();

    static constexpr uint8_t kAccelChipId = 0x1E;
    static constexpr uint8_t kGyroChipId  = 0x0F;

private:
    hal::IHal& hal_;
    bool read_accel_reg(uint8_t reg, uint8_t* out, size_t len);
    bool write_accel_reg(uint8_t reg, uint8_t val);
    bool read_gyro_reg(uint8_t reg, uint8_t* out, size_t len);
    bool write_gyro_reg(uint8_t reg, uint8_t val);
};

} // namespace enigma::drivers
