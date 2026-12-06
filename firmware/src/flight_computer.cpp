#include "enigma/flight_computer.hpp"

#include <cmath>

namespace enigma {

FlightComputer::FlightComputer(hal::IHal& hal, const core::FlightConfig& cfg)
    : hal_(hal),
      bmi_(hal),
      adxl_(hal),
      baro_(hal),
      gnss_(hal),
      lora_(hal),
      flash_(hal),
      pyro_(hal),
      sm_(cfg) {}

bool FlightComputer::init() {
    hal_.led_set(hal::LedId::Power, true);
    bool ok = true;
    ok &= bmi_.init();
    ok &= adxl_.init();
    ok &= baro_.init();
    ok &= lora_.init(); // 868.1 MHz EU ISM default
    ok &= flash_.init();

    if (ok) {
        auto b = baro_.read(101325.0f);
        if (b.valid) pad_pressure_pa_ = b.pressure_pa;
        kalman_.reset(0.0f);
        ahrs_.reset();
        sm_.reset();
        last_step_us_ = hal_.micros();
        last_telem_us_ = last_step_us_;
        initialized_ = true;
    }
    return ok;
}

bool FlightComputer::arm(bool enable) {
    if (!initialized_) return false;
    bool ok = pyro_.set_software_armed(enable);
    sm_.set_armed(pyro_.is_armed());
    hal_.led_set(hal::LedId::Armed, pyro_.is_armed());
    return ok;
}

void FlightComputer::step() {
    if (!initialized_) return;

    const uint64_t now_us = hal_.micros();
    float dt_s = static_cast<float>(now_us - last_step_us_) * 1e-6f;
    if (dt_s <= 0.0f) dt_s = 0.005f;
    last_step_us_ = now_us;

    pyro_.update(now_us);
    hal_.led_set(hal::LedId::Armed, pyro_.is_armed());

    // 1. Read inertial & barometric sensors
    auto imu = bmi_.read();
    auto highg = adxl_.read();
    auto baro = baro_.read(pad_pressure_pa_);

    // 2. Fuse BMI088 (±24g) & ADXL375 (±200g) on Z axis, update Mahony AHRS
    float az_body = core::VerticalKalman::fuse_accel_z(imu.az_mps2, highg.az_mps2);
    bool on_pad = (sm_.state() == core::FlightState::PadIdle || sm_.state() == core::FlightState::Armed);
    ahrs_.update(dt_s, imu.gx_rads, imu.gy_rads, imu.gz_rads, imu.ax_mps2, imu.ay_mps2, az_body, on_pad);

    float world_az = ahrs_.world_vertical_accel_mps2(imu.ax_mps2, imu.ay_mps2, az_body);
    last_accel_z_ = world_az;

    // 3. Kalman predict + baro update (auto-rejects baro in Mach lockout)
    kalman_.predict(dt_s, world_az);
    if (baro.valid) {
        kalman_.update_baro(baro.altitude_m);
    }

    // 4. Poll u-blox MAX-M10S GNSS
    drivers::GnssFix fix{};
    if (gnss_.poll(fix)) {
        last_gnss_ = fix;
        hal_.led_set(hal::LedId::Gps, last_gnss_.valid);
    }

    // 5. Run dual-deploy flight state machine & fire pyro channels
    const auto& ks = kalman_.state();
    auto actions = sm_.update(now_us, ks.altitude_m, ks.velocity_mps, world_az);
    if (actions.fire_drogue) {
        pyro_.fire(drivers::PyroChannel::Drogue, 600, now_us);
    }
    if (actions.fire_aux1_backup_drogue) {
        pyro_.fire(drivers::PyroChannel::Aux1, 600, now_us);
    }
    if (actions.fire_main) {
        pyro_.fire(drivers::PyroChannel::Main, 600, now_us);
    }
    if (actions.fire_aux2_backup_main) {
        pyro_.fire(drivers::PyroChannel::Aux2, 600, now_us);
    }

    // 6. Build binary telemetry/black-box frame
    core::TelemetryFrame tf{};
    tf.time_ms = static_cast<uint32_t>(now_us / 1000ULL);
    tf.state = sm_.state();
    uint8_t flags = 0;
    const auto& ps = pyro_.status();
    for (int i = 0; i < 4; ++i) {
        if (ps[i].continuity_ok) flags |= static_cast<uint8_t>(1u << i);
        if (ps[i].fired_once)    flags |= static_cast<uint8_t>(1u << (i + 4));
    }
    tf.pyro_flags = flags;
    tf.altitude_m = ks.altitude_m;
    tf.velocity_mps = ks.velocity_mps;
    tf.accel_g = (world_az + 9.80665f) / 9.80665f;
    tf.vbat_v = pyro_.vbat_volts();
    tf.lat_deg = static_cast<float>(last_gnss_.lat_deg);
    tf.lon_deg = static_cast<float>(last_gnss_.lon_deg);
    tf.gps_sats = last_gnss_.num_sv;

    uint8_t packet[core::TelemetryCodec::kEncodedSize]{};
    size_t plen = core::TelemetryCodec::encode(tf, packet, sizeof(packet));

    // Record to W25Q128JV NOR flash during active flight
    if (sm_.state() >= core::FlightState::Boost && sm_.state() < core::FlightState::Landed) {
        flash_.append_record(packet, plen);
    }

    // Transmit 868 MHz LoRa telemetry at 5 Hz (every 200 ms)
    if (now_us - last_telem_us_ >= 200000ULL) {
        last_telem_us_ = now_us;
        hal_.led_set(hal::LedId::Tx, true);
        lora_.transmit(packet, plen);
    } else if (now_us - last_telem_us_ >= 30000ULL) {
        hal_.led_set(hal::LedId::Tx, false);
    }

    // Recovery beacon buzzer when landed
    if (sm_.state() == core::FlightState::Landed) {
        bool beep = ((now_us / 500000ULL) % 2ULL) == 0ULL;
        hal_.buzzer_set(4000, beep);
    } else {
        hal_.buzzer_set(4000, false);
    }
}

FlightSnapshot FlightComputer::snapshot() const {
    FlightSnapshot s{};
    s.time_us = last_step_us_;
    s.state = sm_.state();
    s.altitude_agl_m = kalman_.state().altitude_m;
    s.velocity_mps = kalman_.state().velocity_mps;
    s.accel_z_mps2 = last_accel_z_;
    s.max_altitude_m = sm_.max_altitude_m();
    s.tilt_deg = ahrs_.tilt_angle_deg();
    s.vbat_v = pyro_.vbat_volts();
    s.armed = pyro_.is_armed();
    s.mach_lockout = kalman_.state().mach_lockout_active;
    s.gps_valid = last_gnss_.valid;
    s.gps_sats = last_gnss_.num_sv;
    s.quat = ahrs_.quat();
    s.pyro = pyro_.status();
    s.lora_tx_count = lora_.tx_packet_count();
    s.flash_bytes = flash_.bytes_written();
    return s;
}

} // namespace enigma
