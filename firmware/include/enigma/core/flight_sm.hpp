#pragma once

#include "enigma/core/telemetry.hpp"
#include <cstdint>

namespace enigma::core {

struct FlightConfig {
    float launch_accel_threshold_mps2{25.0f}; // ~2.5g sustained liftoff detection
    float burnout_accel_threshold_mps2{-2.0f};
    float main_deploy_alt_agl_m{250.0f};      // Main parachute deployment altitude AGL
    uint32_t drogue_backup_delay_ms{1500};    // Aux1 backup drogue delay after apogee
    uint32_t pyro_pulse_ms{600};
};

struct FlightActions {
    bool fire_drogue{false};
    bool fire_main{false};
    bool fire_aux1_backup_drogue{false};
    bool fire_aux2_backup_main{false};
};

class FlightStateMachine {
public:
    explicit FlightStateMachine(const FlightConfig& cfg = {}) : cfg_(cfg) {}

    void reset();
    void set_armed(bool armed);

    FlightActions update(uint64_t now_us, float alt_agl_m, float vel_mps, float accel_mps2);

    FlightState state() const { return state_; }
    float max_altitude_m() const { return max_alt_m_; }
    float max_velocity_mps() const { return max_vel_mps_; }
    uint64_t launch_time_us() const { return launch_time_us_; }

private:
    FlightConfig cfg_{};
    FlightState state_{FlightState::PadIdle};
    float max_alt_m_{0.0f};
    float max_vel_mps_{0.0f};
    uint64_t launch_time_us_{0};
    uint64_t apogee_time_us_{0};
    uint64_t launch_detect_start_us_{0};
    uint64_t landed_detect_start_us_{0};
    bool aux1_fired_{false};
    bool aux2_fired_{false};
};

} // namespace enigma::core
