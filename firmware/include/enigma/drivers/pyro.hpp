#pragma once

#include "enigma/hal.hpp"
#include <array>
#include <cstdint>

namespace enigma::drivers {

enum class PyroChannel : uint8_t {
    Drogue = 0, // Q1 -> J8.1/2
    Main   = 1, // Q2 -> J8.3/4
    Aux1   = 2, // Q3 -> J9.1/2 (Backup Drogue)
    Aux2   = 3  // Q4 -> J9.3/4 (Backup Main)
};

struct PyroChannelStatus {
    bool continuity_ok{false};
    float sense_volts{0.0f};
    bool firing{false};
    bool fired_once{false};
};

class PyroController {
public:
    explicit PyroController(hal::IHal& hal) : hal_(hal) {}

    // Sample continuity ADCs and hardware arming switch; enforce firing pulse timeouts
    void update(uint64_t now_us);

    // Software arm (requires hardware J7 arming switch to ALSO be closed)
    bool set_software_armed(bool arm);
    bool is_armed() const;

    // Fire a channel for duration_ms (strictly blocked unless BOTH hw & sw armed)
    bool fire(PyroChannel ch, uint32_t duration_ms, uint64_t now_us);

    // Emergency cutoff of all 4 MOSFET gates
    void disarm_all();

    const std::array<PyroChannelStatus, 4>& status() const { return ch_status_; }
    float vbat_volts() const { return vbat_volts_; }

private:
    hal::IHal& hal_;
    bool sw_armed_{false};
    float vbat_volts_{0.0f};
    std::array<PyroChannelStatus, 4> ch_status_{};
    std::array<uint64_t, 4> fire_end_us_{};
};

} // namespace enigma::drivers
