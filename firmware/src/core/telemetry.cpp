#include "enigma/core/telemetry.hpp"

#include <cstring>

namespace enigma::core {

const char* flight_state_name(FlightState s) {
    switch (s) {
        case FlightState::Boot:          return "BOOT";
        case FlightState::PadIdle:       return "PAD_IDLE";
        case FlightState::Armed:         return "ARMED";
        case FlightState::Boost:         return "BOOST";
        case FlightState::Coast:         return "COAST";
        case FlightState::Apogee:        return "APOGEE";
        case FlightState::DrogueDescent: return "DROGUE";
        case FlightState::MainDescent:   return "MAIN";
        case FlightState::Landed:        return "LANDED";
    }
    return "UNKNOWN";
}

uint16_t TelemetryCodec::crc16_ccitt(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x8000u) crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
            else crc = static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

size_t TelemetryCodec::encode(const TelemetryFrame& f, uint8_t* out_buf, size_t max_len) {
    if (!out_buf || max_len < kEncodedSize) return 0;

    out_buf[0] = 0xE0; // Sync byte 1 ('Enigma-01')
    out_buf[1] = 0x01; // Sync byte 2
    size_t pos = 2;

    auto put = [&](const auto& v) {
        std::memcpy(out_buf + pos, &v, sizeof(v));
        pos += sizeof(v);
    };

    put(f.time_ms);
    uint8_t st = static_cast<uint8_t>(f.state);
    put(st);
    put(f.pyro_flags);
    put(f.gps_sats);
    uint8_t reserved = 0;
    put(reserved);
    put(f.altitude_m);
    put(f.velocity_mps);
    put(f.accel_g);
    put(f.vbat_v);
    put(f.lat_deg);
    put(f.lon_deg);

    // Pad to 38 bytes before 2-byte CRC16
    while (pos < kEncodedSize - 2) out_buf[pos++] = 0;

    uint16_t crc = crc16_ccitt(out_buf, kEncodedSize - 2);
    out_buf[kEncodedSize - 2] = static_cast<uint8_t>(crc & 0xFF);
    out_buf[kEncodedSize - 1] = static_cast<uint8_t>((crc >> 8) & 0xFF);
    return kEncodedSize;
}

bool TelemetryCodec::decode(const uint8_t* buf, size_t len, TelemetryFrame& out_frame) {
    if (!buf || len < kEncodedSize) return false;
    if (buf[0] != 0xE0 || buf[1] != 0x01) return false;

    uint16_t calc = crc16_ccitt(buf, kEncodedSize - 2);
    uint16_t recv = static_cast<uint16_t>(buf[kEncodedSize - 2] | (static_cast<uint16_t>(buf[kEncodedSize - 1]) << 8));
    if (calc != recv) return false;

    size_t pos = 2;
    auto get = [&](auto& v) {
        std::memcpy(&v, buf + pos, sizeof(v));
        pos += sizeof(v);
    };

    get(out_frame.time_ms);
    uint8_t st = 0, reserved = 0;
    get(st);
    out_frame.state = static_cast<FlightState>(st);
    get(out_frame.pyro_flags);
    get(out_frame.gps_sats);
    get(reserved);
    get(out_frame.altitude_m);
    get(out_frame.velocity_mps);
    get(out_frame.accel_g);
    get(out_frame.vbat_v);
    get(out_frame.lat_deg);
    get(out_frame.lon_deg);
    return true;
}

} // namespace enigma::core
