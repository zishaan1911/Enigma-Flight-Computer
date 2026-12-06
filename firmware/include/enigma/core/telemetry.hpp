#pragma once

#include <cstddef>
#include <cstdint>

namespace enigma::core {

enum class FlightState : uint8_t {
    Boot          = 0,
    PadIdle       = 1,
    Armed         = 2,
    Boost         = 3,
    Coast         = 4,
    Apogee        = 5,
    DrogueDescent = 6,
    MainDescent   = 7,
    Landed        = 8
};

const char* flight_state_name(FlightState s);

struct TelemetryFrame {
    uint32_t time_ms{0};
    FlightState state{FlightState::Boot};
    uint8_t pyro_flags{0}; // bits 0..3 continuity, bits 4..7 fired
    float altitude_m{0.0f};
    float velocity_mps{0.0f};
    float accel_g{0.0f};
    float vbat_v{0.0f};
    float lat_deg{0.0f};
    float lon_deg{0.0f};
    uint8_t gps_sats{0};
};

class TelemetryCodec {
public:
    static constexpr size_t kEncodedSize = 40;
    static uint16_t crc16_ccitt(const uint8_t* data, size_t len);
    static size_t encode(const TelemetryFrame& f, uint8_t* out_buf, size_t max_len);
    static bool decode(const uint8_t* buf, size_t len, TelemetryFrame& out_frame);
};

} // namespace enigma::core
