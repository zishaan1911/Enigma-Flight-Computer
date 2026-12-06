#pragma once

#include "enigma/core/attitude.hpp"
#include "enigma/core/flight_sm.hpp"
#include "enigma/core/kalman.hpp"
#include "enigma/core/telemetry.hpp"
#include "enigma/drivers/adxl375.hpp"
#include "enigma/drivers/bmi088.hpp"
#include "enigma/drivers/max_m10s.hpp"
#include "enigma/drivers/ms5611.hpp"
#include "enigma/drivers/pyro.hpp"
#include "enigma/drivers/sx1262.hpp"
#include "enigma/drivers/w25q128.hpp"
#include "enigma/hal.hpp"

namespace enigma {

struct FlightSnapshot {
    uint64_t time_us{0};
    core::FlightState state{core::FlightState::Boot};
    float altitude_agl_m{0.0f};
    float velocity_mps{0.0f};
    float accel_z_mps2{0.0f};
    float max_altitude_m{0.0f};
    float tilt_deg{0.0f};
    float vbat_v{0.0f};
    bool armed{false};
    bool mach_lockout{false};
    bool gps_valid{false};
    uint8_t gps_sats{0};
    core::Quaternion quat{};
    std::array<drivers::PyroChannelStatus, 4> pyro{};
    uint32_t lora_tx_count{0};
    uint32_t flash_bytes{0};
};

class FlightComputer {
public:
    explicit FlightComputer(hal::IHal& hal, const core::FlightConfig& cfg = {});

    bool init();
    bool arm(bool enable);
    void step(); // Single deterministic control loop tick (200 Hz nominal)

    FlightSnapshot snapshot() const;
    const drivers::PyroController& pyro() const { return pyro_; }

private:
    hal::IHal& hal_;
    drivers::Bmi088 bmi_;
    drivers::Adxl375 adxl_;
    drivers::Ms5611 baro_;
    drivers::MaxM10s gnss_;
    drivers::Sx1262 lora_;
    drivers::W25q128 flash_;
    drivers::PyroController pyro_;

    core::VerticalKalman kalman_;
    core::MahonyAhrs ahrs_;
    core::FlightStateMachine sm_;

    float pad_pressure_pa_{101325.0f};
    uint64_t last_step_us_{0};
    uint64_t last_telem_us_{0};
    drivers::GnssFix last_gnss_{};
    float last_accel_z_{0.0f};
    bool initialized_{false};
};

} // namespace enigma
