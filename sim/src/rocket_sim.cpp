#include "enigma/sim/rocket_sim.hpp"

#include <algorithm>
#include <cmath>

namespace enigma::sim {

namespace {
constexpr float kG = 9.80665f;
constexpr float kPi = 3.14159265358979323846f;
}

float RocketSim::isa_pressure_pa(float alt_m) {
    float h = std::max(0.0f, alt_m);
    return 101325.0f * std::pow(1.0f - 2.25577e-5f * h, 5.25588f);
}

float RocketSim::isa_density_kgm3(float alt_m) {
    float h = std::max(0.0f, alt_m);
    return 1.225f * std::pow(1.0f - 2.25577e-5f * h, 4.25588f);
}

void RocketSim::reset() {
    st_ = {};
    st_.pressure_pa = isa_pressure_pa(0.0f);
    ignition_time_s_ = 0.0;
}

void RocketSim::ignite() {
    if (!st_.launched) {
        st_.launched = true;
        ignition_time_s_ = st_.time_s;
    }
}

void RocketSim::deploy_drogue() {
    if (st_.launched && !st_.landed) {
        st_.drogue_deployed = true;
    }
}

void RocketSim::deploy_main() {
    if (st_.launched && !st_.landed) {
        st_.main_deployed = true;
    }
}

void RocketSim::step(float dt_s) {
    st_.time_s += static_cast<double>(dt_s);

    if (!st_.launched || st_.landed) {
        st_.accel_z_mps2 = 0.0f;
        st_.velocity_mps = 0.0f;
        st_.pitch_rate_rads = 0.0f;
        st_.roll_rate_rads = 0.0f;
        st_.pressure_pa = isa_pressure_pa(st_.altitude_m);
        return;
    }

    const double t_burn = st_.time_s - ignition_time_s_;
    float thrust = 0.0f;
    float mass = prof_.dry_mass_kg;
    if (t_burn >= 0.0 && t_burn <= prof_.burn_time_s) {
        float frac = static_cast<float>(t_burn / prof_.burn_time_s);
        // Realistic progressive-regressive solid motor curve
        float shape = (frac < 0.1f) ? (0.6f + 4.0f * frac) : (1.0f - 0.15f * frac);
        thrust = prof_.thrust_n * shape;
        mass += prof_.propellant_mass_kg * (1.0f - frac);
    }

    const float rho = isa_density_kgm3(st_.altitude_m);
    const float area = kPi * 0.25f * prof_.diameter_m * prof_.diameter_m;
    const float mach = std::abs(st_.velocity_mps) / 340.0f;
    float cd = prof_.cd_subsonic;
    if (mach > 0.8f) cd += 0.35f * std::exp(-std::pow((mach - 1.05f) / 0.2f, 2.0f));

    float drag = 0.5f * rho * st_.velocity_mps * std::abs(st_.velocity_mps) * area * cd;

    // Parachute aerodynamic drag during descent
    if (st_.velocity_mps < 0.0f) {
        float chute_cda = 0.0f;
        if (st_.drogue_deployed) chute_cda += prof_.drogue_cda;
        if (st_.main_deployed)   chute_cda += prof_.main_cda;
        drag += 0.5f * rho * st_.velocity_mps * std::abs(st_.velocity_mps) * chute_cda;
    }

    const float net_force = thrust - mass * kG - drag;
    st_.accel_z_mps2 = net_force / mass;
    st_.velocity_mps += st_.accel_z_mps2 * dt_s;
    st_.altitude_m += st_.velocity_mps * dt_s;

    // Gentle realistic weathercocking pitch & spin dynamics
    if (t_burn < prof_.burn_time_s) {
        st_.roll_rate_rads = 1.4f;
        st_.pitch_rate_rads = 0.03f * std::sin(static_cast<float>(st_.time_s * 2.0));
    } else if (st_.drogue_deployed || st_.main_deployed) {
        st_.roll_rate_rads = 0.4f;
        st_.pitch_rate_rads = 0.15f * std::sin(static_cast<float>(st_.time_s * 1.5));
    } else {
        st_.roll_rate_rads = 0.9f;
        st_.pitch_rate_rads = 0.02f;
    }
    st_.roll_rad += st_.roll_rate_rads * dt_s;
    st_.pitch_rad = std::clamp(st_.pitch_rad + st_.pitch_rate_rads * dt_s, -0.35f, 0.35f);

    if (st_.altitude_m <= 0.0f && st_.velocity_mps < 0.0f) {
        st_.altitude_m = 0.0f;
        st_.velocity_mps = 0.0f;
        st_.accel_z_mps2 = 0.0f;
        st_.landed = true;
    }

    float p = isa_pressure_pa(st_.altitude_m);
    // Simulate transonic static-port pressure shockwave near Mach 0.85..1.15
    if (prof_.inject_mach_baro_spike && mach > 0.82f && mach < 1.15f) {
        p += 3500.0f;
    }
    st_.pressure_pa = p;
}

} // namespace enigma::sim
