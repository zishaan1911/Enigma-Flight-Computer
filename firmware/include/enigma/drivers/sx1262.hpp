#pragma once

#include "enigma/hal.hpp"
#include <cstddef>
#include <cstdint>

namespace enigma::drivers {

struct LoraConfig {
    uint32_t freq_hz{868100000UL}; // EU 868 MHz ISM band
    uint8_t spreading_factor{9};   // SF9 for long-range recovery telemetry
    uint8_t bandwidth_khz{125};
    int8_t tx_power_dbm{14};       // EU ERP limit (+14 dBm)
};

class Sx1262 {
public:
    explicit Sx1262(hal::IHal& hal) : hal_(hal) {}
    bool init(const LoraConfig& cfg = {});
    bool transmit(const uint8_t* payload, size_t len);

    const LoraConfig& config() const { return cfg_; }
    uint32_t tx_packet_count() const { return tx_count_; }

private:
    hal::IHal& hal_;
    LoraConfig cfg_{};
    uint32_t tx_count_{0};
    bool write_cmd(uint8_t opcode, const uint8_t* params, size_t len);
};

} // namespace enigma::drivers
