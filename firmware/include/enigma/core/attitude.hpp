#pragma once

namespace enigma::core {

struct Quaternion {
    float w{1.0f};
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
};

class MahonyAhrs {
public:
    void reset();
    void update(float dt_s, float gx, float gy, float gz, float ax, float ay, float az, bool use_accel_correction);

    const Quaternion& quat() const { return q_; }

    // Rotate body-frame acceleration vector into world-frame vertical (+Z up) acceleration minus 1g
    float world_vertical_accel_mps2(float ax, float ay, float az) const;

    // Tilt angle from vertical in degrees (0 = straight up)
    float tilt_angle_deg() const;

private:
    Quaternion q_{};
    float kp_{0.5f};
};

} // namespace enigma::core
