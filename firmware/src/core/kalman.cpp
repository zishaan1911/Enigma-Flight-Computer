#include "enigma/core/kalman.hpp"

#include <cmath>

namespace enigma::core {

void VerticalKalman::reset(float initial_alt_m) {
    s_ = {};
    s_.altitude_m = initial_alt_m;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            p_[i][j] = (i == j) ? 1.0f : 0.0f;
}

float VerticalKalman::fuse_accel_z(float bmi_az_mps2, float adxl_az_mps2) {
    // BMI088 saturates at ±24g (~235 m/s^2); seamlessly blend to ADXL375 above 20g (196 m/s^2)
    float mag = std::abs(bmi_az_mps2);
    constexpr float kLowThresh = 196.0f;
    constexpr float kHighThresh = 225.0f;
    if (mag <= kLowThresh) return bmi_az_mps2;
    if (mag >= kHighThresh) return adxl_az_mps2;
    float alpha = (mag - kLowThresh) / (kHighThresh - kLowThresh);
    return (1.0f - alpha) * bmi_az_mps2 + alpha * adxl_az_mps2;
}

void VerticalKalman::predict(float dt_s, float measured_vertical_accel_mps2) {
    if (dt_s <= 0.0f || dt_s > 0.25f) return;

    // Blend accel estimate with low-latency IMU measurement
    s_.accel_mps2 = 0.25f * s_.accel_mps2 + 0.75f * measured_vertical_accel_mps2;
    s_.altitude_m += s_.velocity_mps * dt_s + 0.5f * s_.accel_mps2 * dt_s * dt_s;
    s_.velocity_mps += s_.accel_mps2 * dt_s;

    // Mach lockout above ~Mach 0.7 (240 m/s) to reject transonic static-port pressure spikes
    s_.mach_lockout_active = (std::abs(s_.velocity_mps) > 240.0f);

    // State transition F * P * F^T + Q
    const float dt2 = 0.5f * dt_s * dt_s;
    float f[3][3] = {
        {1.0f, dt_s, dt2},
        {0.0f, 1.0f, dt_s},
        {0.0f, 0.0f, 1.0f}
    };
    float fp[3][3]{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                fp[i][j] += f[i][k] * p_[k][j];

    float next_p[3][3]{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                next_p[i][j] += fp[i][k] * f[j][k];

    constexpr float q_alt = 0.02f;
    constexpr float q_vel = 0.25f;
    constexpr float q_acc = 4.0f;
    next_p[0][0] += q_alt * dt_s;
    next_p[1][1] += q_vel * dt_s;
    next_p[2][2] += q_acc * dt_s;

    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            p_[i][j] = next_p[i][j];
}

void VerticalKalman::update_baro(float baro_alt_m) {
    if (s_.mach_lockout_active) {
        return; // Reject baro pressure shockwaves near/above Mach 0.7
    }

    constexpr float r_baro = 2.25f; // 1.5 m std dev
    const float y = baro_alt_m - s_.altitude_m;
    const float s_innov = p_[0][0] + r_baro;
    if (s_innov <= 1e-6f) return;

    const float k0 = p_[0][0] / s_innov;
    const float k1 = p_[1][0] / s_innov;
    const float k2 = p_[2][0] / s_innov;

    s_.altitude_m   += k0 * y;
    s_.velocity_mps += k1 * y;
    s_.accel_mps2   += k2 * y;

    const float p00 = p_[0][0], p01 = p_[0][1], p02 = p_[0][2];
    p_[0][0] -= k0 * p00; p_[0][1] -= k0 * p01; p_[0][2] -= k0 * p02;
    p_[1][0] -= k1 * p00; p_[1][1] -= k1 * p01; p_[1][2] -= k1 * p02;
    p_[2][0] -= k2 * p00; p_[2][1] -= k2 * p01; p_[2][2] -= k2 * p02;
}

} // namespace enigma::core
