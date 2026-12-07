#pragma once

#include <cstdint>

namespace enigma::sim {

struct RocketProfile {
    float dry_mass_kg{1.45f};
    float propellant_mass_kg{0.35f};
    float thrust_n{340.0f};      // ~J350W class in 38mm airframe
    float burn_time_s{2.1f};
    float diameter_m{0.038f};
    float cd_subsonic{0.46f};
    float drogue_cda{0.18f};     // ~18" drogue
    float main_cda{1.85f};       // ~48" main chute
    bool inject_mach_baro_spike{true};
};

struct TruthState {
    double time_s{0.0};
    float altitude_m{0.0f};
    float velocity_mps{0.0f};
    float accel_z_mps2{0.0f};
    float pressure_pa{101325.0f};
    float pitch_rad{0.0f};
    float roll_rad{0.0f};
    float pitch_rate_rads{0.0f};
    float roll_rate_rads{0.0f};
    bool launched{false};
    bool drogue_deployed{false};
    bool main_deployed{false};
    bool landed{false};
};

class RocketSim {
public:
    explicit RocketSim(const RocketProfile& prof = {}) : prof_(prof) {}

    void reset();
    void ignite();
    void deploy_drogue();
    void deploy_main();
    void step(float dt_s);

    const TruthState& truth() const { return st_; }
    const RocketProfile& profile() const { return prof_; }

    static float isa_pressure_pa(float alt_m);
    static float isa_density_kgm3(float alt_m);

private:
    RocketProfile prof_{};
    TruthState st_{};
    double ignition_time_s_{0.0};
};

} // namespace enigma::sim
