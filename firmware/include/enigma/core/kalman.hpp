#pragma once

namespace enigma::core {

struct KalmanState {
    float altitude_m{0.0f};
    float velocity_mps{0.0f};
    float accel_mps2{0.0f};
    bool mach_lockout_active{false};
};

// 3-state [altitude, vertical_velocity, vertical_accel] Kalman filter
// with transonic Mach-lockout barometric rejection (|v| > 240 m/s)
class VerticalKalman {
public:
    void reset(float initial_alt_m = 0.0f);
    void predict(float dt_s, float measured_vertical_accel_mps2);
    void update_baro(float baro_alt_m);

    const KalmanState& state() const { return s_; }

    // Fuse BMI088 (±24g) and ADXL375 (±200g) vertical acceleration
    static float fuse_accel_z(float bmi_az_mps2, float adxl_az_mps2);

private:
    KalmanState s_{};
    float p_[3][3]{}; // 3x3 error covariance
};

} // namespace enigma::core
