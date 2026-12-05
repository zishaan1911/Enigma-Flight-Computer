#pragma once

#include "enigma/hal.hpp"
#include <cstdint>

namespace enigma::drivers {

struct GnssFix {
    double lat_deg{0.0};
    double lon_deg{0.0};
    float alt_msl_m{0.0f};
    uint8_t fix_type{0}; // 0=no fix, 2=2D, 3=3D
    uint8_t num_sv{0};
    bool valid{false};
};

class MaxM10s {
public:
    explicit MaxM10s(hal::IHal& hal) : hal_(hal) {}
    bool poll(GnssFix& out_fix);

    // Parse a single UBX-NAV-PVT frame (returns true if checksum valid & decoded)
    static bool parse_ubx_nav_pvt(const uint8_t* frame, size_t len, GnssFix& out_fix);

private:
    hal::IHal& hal_;
    uint8_t rx_buf_[128]{};
    size_t rx_len_{0};
};

} // namespace enigma::drivers
