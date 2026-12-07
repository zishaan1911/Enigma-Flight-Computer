#include "enigma/board_spec.hpp"
#include "enigma/core/attitude.hpp"
#include "enigma/core/kalman.hpp"
#include "enigma/core/telemetry.hpp"
#include "enigma/drivers/ms5611.hpp"
#include "enigma/flight_computer.hpp"
#include "enigma/sim/rocket_sim.hpp"
#include "enigma/sim/sitl_hal.hpp"

#include <cmath>
#include <filesystem>
#include <iostream>
#include <string>

namespace {

int g_failed = 0;

void expect(bool cond, const char* msg) {
    if (!cond) {
        std::cerr << "[FAIL] " << msg << "\n";
        ++g_failed;
    } else {
        std::cout << "[PASS] " << msg << "\n";
    }
}

void test_pcb_drc_and_exports() {
    auto board = enigma::hw::build_enigma01_board();
    expect(std::abs(board.width_mm - 28.0f) < 0.01f && std::abs(board.height_mm - 85.0f) < 0.01f,
           "PCB dimensions are exact 1:1 28.0 x 85.0 mm (38mm airframe bay)");
    expect(board.components.size() >= 35, "Board contains full 1:1 real component BOM (>=35 parts)");

    auto drc = enigma::hw::run_board_drc(board);
    if (!drc.passed) {
        for (const auto& e : drc.errors) std::cerr << "  DRC: " << e << "\n";
    }
    expect(drc.passed, "1:1 PCB DRC passes with zero 3D collisions or keep-in violations");

    std::string err;
    std::string tmp_out = "build_test_hw_out";
    expect(enigma::hw::export_kicad_project(board, tmp_out, err), "KiCad 8/9 project + BOM/CPL export succeeds");
    expect(enigma::hw::export_cad_models(board, tmp_out, err), "1:1 STEP AP214 + VRML + OBJ export succeeds");
    expect(std::filesystem::exists(tmp_out + "/kicad/enigma01.kicad_pcb"), "Generated enigma01.kicad_pcb exists");
    expect(std::filesystem::exists(tmp_out + "/3d/enigma01_assembly.step"), "Generated enigma01_assembly.step exists");
    expect(std::filesystem::exists(tmp_out + "/3d/parts/U1.wrl"), "Generated STM32F405 U1.wrl 3D part exists");
    std::filesystem::remove_all(tmp_out);
}

void test_ms5611_datasheet_vector() {
    // Official TE Connectivity MS5611-01BA03 datasheet worked example
    std::array<uint16_t, 6> prom{40127, 36924, 23317, 23282, 33464, 28312};
    float p_pa = 0.0f, t_c = 0.0f;
    enigma::drivers::Ms5611::compensate(prom, 9085466, 8569150, p_pa, t_c);
    expect(std::abs(t_c - 20.07f) < 0.05f, "MS5611 datasheet temperature compensation matches 20.07 C");
    expect(std::abs(p_pa - 100009.0f) < 5.0f, "MS5611 datasheet pressure compensation matches 100009 Pa");
}

void test_kalman_mach_lockout_and_highg_handoff() {
    float low = enigma::core::VerticalKalman::fuse_accel_z(50.0f, 52.0f);
    expect(std::abs(low - 50.0f) < 0.01f, "Accel fusion uses BMI088 below 20g");

    float high = enigma::core::VerticalKalman::fuse_accel_z(235.0f, 380.0f);
    expect(std::abs(high - 380.0f) < 0.01f, "Accel fusion hands off to ADXL375 above 23g");

    enigma::core::VerticalKalman kf;
    kf.reset(0.0f);
    for (int i = 0; i < 60; ++i) kf.predict(0.05f, 100.0f); // v -> ~300 m/s (Mach lockout active)
    expect(kf.state().mach_lockout_active, "Kalman activates Mach lockout above 240 m/s");
    float alt_before = kf.state().altitude_m;
    kf.update_baro(alt_before - 500.0f); // Massive transonic baro shock spike
    expect(std::abs(kf.state().altitude_m - alt_before) < 1e-3f, "Kalman rejects baro spike during Mach lockout");
}

void test_telemetry_codec_and_crc() {
    enigma::core::TelemetryFrame in{};
    in.time_ms = 12345;
    in.state = enigma::core::FlightState::Coast;
    in.pyro_flags = 0x1F;
    in.altitude_m = 1425.5f;
    in.velocity_mps = 112.3f;
    in.accel_g = -1.2f;
    in.vbat_v = 7.82f;
    in.lat_deg = 47.3769f;
    in.lon_deg = 8.5417f;
    in.gps_sats = 11;

    uint8_t buf[64]{};
    size_t n = enigma::core::TelemetryCodec::encode(in, buf, sizeof(buf));
    expect(n == enigma::core::TelemetryCodec::kEncodedSize, "LoRa telemetry packet encodes to 40 bytes");

    enigma::core::TelemetryFrame out{};
    expect(enigma::core::TelemetryCodec::decode(buf, n, out), "LoRa telemetry packet decodes with valid CRC-16");
    expect(out.time_ms == in.time_ms && out.state == in.state && std::abs(out.altitude_m - in.altitude_m) < 0.01f,
           "Decoded telemetry fields match encoded values");

    buf[10] ^= 0x04; // Flip 1 bit
    expect(!enigma::core::TelemetryCodec::decode(buf, n, out), "Corrupted LoRa packet rejected by CRC-16");
}

void test_pyro_safety_interlocks() {
    enigma::sim::RocketSim sim;
    enigma::sim::SitlHal hal(sim);
    enigma::drivers::PyroController pyro(hal);

    hal.set_hw_arm_switch(false);
    pyro.update(1000);
    expect(!pyro.set_software_armed(true), "Pyro cannot software-arm when J7 hardware switch is open");
    expect(!pyro.fire(enigma::drivers::PyroChannel::Drogue, 500, 1000), "Pyro fire blocked when disarmed");
    expect(!hal.pyro_gate_state(0), "Pyro MOSFET Q1 gate remains LOW when disarmed");

    hal.set_hw_arm_switch(true);
    hal.set_continuity(0, true);
    hal.set_continuity(1, false);
    pyro.update(2000);
    expect(pyro.status()[0].continuity_ok && !pyro.status()[1].continuity_ok,
           "Pyro continuity ADC distinguishes healthy e-match vs open circuit");
    expect(pyro.set_software_armed(true) && pyro.is_armed(), "Pyro arms when both hardware J7 and software enabled");
    expect(pyro.fire(enigma::drivers::PyroChannel::Drogue, 500, 2000) && hal.pyro_gate_state(0),
           "Pyro fires Q1 gate when armed");
    pyro.update(2000 + 600000ULL);
    expect(!hal.pyro_gate_state(0), "Pyro Q1 gate auto-cuts off after pulse timeout");
}

void test_full_sitl_dual_deploy_flight() {
    enigma::sim::RocketProfile prof{};
    enigma::sim::RocketSim sim(prof);
    enigma::sim::SitlHal hal(sim);
    enigma::FlightComputer fc(hal);

    hal.set_hw_arm_switch(true);
    expect(fc.init(), "FlightComputer initializes all 5 SPI/UART/Flash/LoRa/Baro/IMU peripherals");
    expect(fc.arm(true), "FlightComputer arms for launch");

    // 1 second on pad, then ignite
    for (int i = 0; i < 200; ++i) { hal.advance_us(5000); fc.step(); }
    sim.ignite();

    bool saw_boost = false, saw_coast = false, saw_drogue = false, saw_main = false, saw_landed = false;
    float max_truth_alt = 0.0f;
    for (int i = 0; i < 90000; ++i) { // Up to 450s simulated 3.4km flight at 200 Hz
        hal.advance_us(5000);
        fc.step();
        auto snap = fc.snapshot();
        if (sim.truth().altitude_m > max_truth_alt) max_truth_alt = sim.truth().altitude_m;
        if (snap.state == enigma::core::FlightState::Boost) saw_boost = true;
        if (snap.state == enigma::core::FlightState::Coast) saw_coast = true;
        if (snap.state == enigma::core::FlightState::DrogueDescent) saw_drogue = true;
        if (snap.state == enigma::core::FlightState::MainDescent) saw_main = true;
        if (snap.state == enigma::core::FlightState::Landed) { saw_landed = true; break; }
    }

    auto snap = fc.snapshot();
    std::cout << "  [SITL Nominal Flight] Apogee truth=" << max_truth_alt
              << "m, est=" << snap.max_altitude_m << "m, LoRa TX=" << snap.lora_tx_count
              << ", Flash=" << snap.flash_bytes << " bytes\n";

    expect(saw_boost && saw_coast && saw_drogue && saw_main && saw_landed,
           "Full dual-deploy state progression BOOST->COAST->DROGUE->MAIN->LANDED");
    expect(std::abs(snap.max_altitude_m - max_truth_alt) < 25.0f,
           "Kalman apogee estimate within 25 m of 6-DOF truth");
    expect(snap.pyro[0].fired_once && snap.pyro[1].fired_once && snap.pyro[2].fired_once,
           "Drogue (Q1), Main (Q2), and Backup Drogue (Q3) pyros fired");
    expect(sim.truth().drogue_deployed && sim.truth().main_deployed,
           "Both parachutes physically deployed in 6-DOF simulator");
    expect(snap.flash_bytes > 5000, "W25Q128JV NOR flash recorded flight black-box frames");
    expect(!hal.lora_tx_log().empty(), "SX1262 transmitted 868 MHz LoRa telemetry packets");

    enigma::core::TelemetryFrame dec{};
    expect(enigma::core::TelemetryCodec::decode(hal.lora_tx_log().back().data(),
                                                hal.lora_tx_log().back().size(), dec),
           "Last 868 MHz LoRa packet decodes cleanly with valid CRC-16");
}

void test_highg_transonic_flight() {
    // High-thrust 38mm K-impulse style flight (>30g boost, transonic Mach-dip baro spike)
    enigma::sim::RocketProfile prof{};
    prof.thrust_n = 650.0f; // >35g initial acceleration -> saturates BMI088, exercises ADXL375 + Mach lockout
    prof.burn_time_s = 1.6f;
    prof.inject_mach_baro_spike = true;

    enigma::sim::RocketSim sim(prof);
    enigma::sim::SitlHal hal(sim);
    enigma::FlightComputer fc(hal);
    hal.set_hw_arm_switch(true);
    fc.init();
    fc.arm(true);

    for (int i = 0; i < 40; ++i) { hal.advance_us(5000); fc.step(); }
    sim.ignite();

    bool saw_mach_lockout = false;
    bool deployed_drogue = false;
    for (int i = 0; i < 16000; ++i) {
        hal.advance_us(5000);
        fc.step();
        auto snap = fc.snapshot();
        if (snap.mach_lockout) saw_mach_lockout = true;
        if (snap.pyro[0].fired_once) { deployed_drogue = true; break; }
    }
    expect(saw_mach_lockout, "High-G transonic flight triggered Kalman Mach lockout");
    expect(deployed_drogue, "High-G transonic flight cleanly detected apogee and fired Drogue");
}

} // namespace

int main() {
    test_pcb_drc_and_exports();
    test_ms5611_datasheet_vector();
    test_kalman_mach_lockout_and_highg_handoff();
    test_telemetry_codec_and_crc();
    test_pyro_safety_interlocks();
    test_full_sitl_dual_deploy_flight();
    test_highg_transonic_flight();

    if (g_failed > 0) {
        std::cerr << "\n" << g_failed << " test(s) FAILED.\n";
        return 1;
    }
    std::cout << "\nALL ENIGMA-01 TESTS PASSED!\n";
    return 0;
}
