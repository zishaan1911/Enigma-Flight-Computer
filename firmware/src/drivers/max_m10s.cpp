#include "enigma/drivers/max_m10s.hpp"

#include <cstring>

namespace enigma::drivers {

bool MaxM10s::parse_ubx_nav_pvt(const uint8_t* frame, size_t len, GnssFix& out_fix) {
    // UBX header (6) + NAV-PVT payload (92) + checksum (2) = 100 bytes
    if (len < 100) return false;
    if (frame[0] != 0xB5 || frame[1] != 0x62 || frame[2] != 0x01 || frame[3] != 0x07) {
        return false;
    }
    uint16_t payload_len = static_cast<uint16_t>(frame[4] | (static_cast<uint16_t>(frame[5]) << 8));
    if (payload_len != 92) return false;

    uint8_t ck_a = 0, ck_b = 0;
    for (size_t i = 2; i < 6u + static_cast<size_t>(payload_len); ++i) {
        ck_a = static_cast<uint8_t>(ck_a + frame[i]);
        ck_b = static_cast<uint8_t>(ck_b + ck_a);
    }
    if (ck_a != frame[98] || ck_b != frame[99]) return false;

    const uint8_t* p = frame + 6;
    auto read_i32 = [](const uint8_t* b) -> int32_t {
        int32_t v = 0;
        std::memcpy(&v, b, sizeof(v));
        return v;
    };

    out_fix.fix_type = p[20];
    out_fix.num_sv   = p[23];
    out_fix.lon_deg  = static_cast<double>(read_i32(p + 24)) * 1e-7;
    out_fix.lat_deg  = static_cast<double>(read_i32(p + 28)) * 1e-7;
    out_fix.alt_msl_m = static_cast<float>(read_i32(p + 36)) * 1e-3f;
    out_fix.valid    = (out_fix.fix_type >= 3);
    return true;
}

bool MaxM10s::poll(GnssFix& out_fix) {
    uint8_t tmp[64]{};
    size_t n = hal_.uart_read(tmp, sizeof(tmp));
    if (n == 0) return false;

    if (rx_len_ + n > sizeof(rx_buf_)) {
        rx_len_ = 0;
    }
    std::memcpy(rx_buf_ + rx_len_, tmp, n);
    rx_len_ += n;

    if (rx_len_ >= 100) {
        for (size_t i = 0; i + 100 <= rx_len_; ++i) {
            if (rx_buf_[i] == 0xB5 && rx_buf_[i + 1] == 0x62) {
                if (parse_ubx_nav_pvt(rx_buf_ + i, rx_len_ - i, out_fix)) {
                    rx_len_ = 0;
                    return true;
                }
            }
        }
        rx_len_ = 0;
    }
    return false;
}

} // namespace enigma::drivers
