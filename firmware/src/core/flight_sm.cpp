#include "enigma/core/flight_sm.hpp"

#include <cmath>

namespace enigma::core {

void FlightStateMachine::reset() {
    state_ = FlightState::PadIdle;
    max_alt_m_ = 0.0f;
    max_vel_mps_ = 0.0f;
    launch_time_us_ = 0;
    apogee_time_us_ = 0;
    launch_detect_start_us_ = 0;
    landed_detect_start_us_ = 0;
    aux1_fired_ = false;
    aux2_fired_ = false;
}

void FlightStateMachine::set_armed(bool armed) {
    if (state_ == FlightState::PadIdle && armed) {
        state_ = FlightState::Armed;
    } else if (state_ == FlightState::Armed && !armed) {
        state_ = FlightState::PadIdle;
    }
}

FlightActions FlightStateMachine::update(uint64_t now_us, float alt_agl_m, float vel_mps, float accel_mps2) {
    FlightActions act{};

    if (alt_agl_m > max_alt_m_) max_alt_m_ = alt_agl_m;
    if (vel_mps > max_vel_mps_) max_vel_mps_ = vel_mps;

    switch (state_) {
        case FlightState::Boot:
        case FlightState::PadIdle:
            break;

        case FlightState::Armed:
            if (accel_mps2 >= cfg_.launch_accel_threshold_mps2) {
                if (launch_detect_start_us_ == 0) launch_detect_start_us_ = now_us;
                // Require 40 ms sustained liftoff acceleration to reject pad bumps
                if (now_us - launch_detect_start_us_ >= 40000ULL) {
                    state_ = FlightState::Boost;
                    launch_time_us_ = now_us;
                }
            } else {
                launch_detect_start_us_ = 0;
            }
            break;

        case FlightState::Boost:
            if (accel_mps2 <= cfg_.burnout_accel_threshold_mps2 &&
                (now_us - launch_time_us_) > 250000ULL) {
                state_ = FlightState::Coast;
            }
            break;

        case FlightState::Coast:
            // Apogee detection: vertical velocity crosses <= 0 m/s after gaining altitude
            if (vel_mps <= 0.0f && max_alt_m_ > 20.0f) {
                state_ = FlightState::Apogee;
                apogee_time_us_ = now_us;
                act.fire_drogue = true;
            }
            break;

        case FlightState::Apogee:
            state_ = FlightState::DrogueDescent;
            break;

        case FlightState::DrogueDescent:
            // Fire Aux1 backup drogue after configured delay
            if (!aux1_fired_ &&
                (now_us - apogee_time_us_) >= static_cast<uint64_t>(cfg_.drogue_backup_delay_ms) * 1000ULL) {
                aux1_fired_ = true;
                act.fire_aux1_backup_drogue = true;
            }
            // Main parachute deployment when descending below main_deploy_alt_agl_m
            if (alt_agl_m <= cfg_.main_deploy_alt_agl_m && vel_mps < -1.0f) {
                state_ = FlightState::MainDescent;
                act.fire_main = true;
            }
            break;

        case FlightState::MainDescent:
            if (!aux2_fired_ && alt_agl_m <= cfg_.main_deploy_alt_agl_m - 30.0f) {
                aux2_fired_ = true;
                act.fire_aux2_backup_main = true;
            }
            if (std::abs(vel_mps) < 1.2f && alt_agl_m < 25.0f) {
                if (landed_detect_start_us_ == 0) landed_detect_start_us_ = now_us;
                if (now_us - landed_detect_start_us_ >= 2000000ULL) {
                    state_ = FlightState::Landed;
                }
            } else {
                landed_detect_start_us_ = 0;
            }
            break;

        case FlightState::Landed:
            break;
    }

    return act;
}

} // namespace enigma::core
