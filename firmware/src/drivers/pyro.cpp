#include "enigma/drivers/pyro.hpp"

namespace enigma::drivers {

void PyroController::update(uint64_t now_us) {
    // 2S LiPo divider (10k / 3.3k -> factor 4.03)
    vbat_volts_ = hal_.adc_read_volts(hal::AdcChannel::VbatSense) * 4.03f;

    // If hardware arming switch J7 opens, immediately disarm & kill all gates
    if (!hal_.pyro_hw_armed()) {
        sw_armed_ = false;
        for (uint8_t i = 0; i < 4; ++i) {
            ch_status_[i].firing = false;
            hal_.pyro_set_gate(i, false);
        }
    }

    for (uint8_t i = 0; i < 4; ++i) {
        // Turn off expired pyro firing pulse
        if (ch_status_[i].firing && now_us >= fire_end_us_[i]) {
            ch_status_[i].firing = false;
            hal_.pyro_set_gate(i, false);
        }

        // Continuity sense divider: e-match present pulls sense node into [0.6V, 2.8V]
        float v = hal_.adc_read_volts(static_cast<hal::AdcChannel>(i));
        ch_status_[i].sense_volts = v;
        ch_status_[i].continuity_ok = (v > 0.6f && v < 2.8f);
    }
}

bool PyroController::set_software_armed(bool arm) {
    if (!arm) {
        disarm_all();
        return true;
    }
    if (!hal_.pyro_hw_armed()) {
        sw_armed_ = false;
        return false; // Hardware J7 interlock prevents arming
    }
    sw_armed_ = true;
    return true;
}

bool PyroController::is_armed() const {
    return sw_armed_ && hal_.pyro_hw_armed();
}

bool PyroController::fire(PyroChannel ch, uint32_t duration_ms, uint64_t now_us) {
    if (!is_armed()) return false;
    uint8_t idx = static_cast<uint8_t>(ch);
    if (idx >= 4) return false;
    if (duration_ms == 0 || duration_ms > 2000) duration_ms = 500;

    ch_status_[idx].firing = true;
    ch_status_[idx].fired_once = true;
    fire_end_us_[idx] = now_us + static_cast<uint64_t>(duration_ms) * 1000ULL;
    hal_.pyro_set_gate(idx, true);
    return true;
}

void PyroController::disarm_all() {
    sw_armed_ = false;
    for (uint8_t i = 0; i < 4; ++i) {
        ch_status_[i].firing = false;
        hal_.pyro_set_gate(i, false);
    }
}

} // namespace enigma::drivers
