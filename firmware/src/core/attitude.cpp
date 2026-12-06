#include "enigma/core/attitude.hpp"

#include <algorithm>
#include <cmath>

namespace enigma::core {

void MahonyAhrs::reset() {
    q_ = {1.0f, 0.0f, 0.0f, 0.0f};
}

void MahonyAhrs::update(float dt_s, float gx, float gy, float gz,
                        float ax, float ay, float az, bool use_accel_correction) {
    if (dt_s <= 0.0f || dt_s > 0.25f) return;

    if (use_accel_correction) {
        float norm = std::sqrt(ax * ax + ay * ay + az * az);
        if (norm > 1.0f) {
            ax /= norm; ay /= norm; az /= norm;
            // Estimated gravity direction in body frame (+Z up)
            float vx = 2.0f * (q_.x * q_.z - q_.w * q_.y);
            float vy = 2.0f * (q_.w * q_.x + q_.y * q_.z);
            float vz = q_.w * q_.w - q_.x * q_.x - q_.y * q_.y + q_.z * q_.z;

            // Cross product error
            float ex = (ay * vz - az * vy);
            float ey = (az * vx - ax * vz);
            float ez = (ax * vy - ay * vx);

            gx += kp_ * ex;
            gy += kp_ * ey;
            gz += kp_ * ez;
        }
    }

    // Quaternion derivative q_dot = 0.5 * q * [0, gx, gy, gz]
    float qw = q_.w, qx = q_.x, qy = q_.y, qz = q_.z;
    q_.w += 0.5f * (-qx * gx - qy * gy - qz * gz) * dt_s;
    q_.x += 0.5f * ( qw * gx + qy * gz - qz * gy) * dt_s;
    q_.y += 0.5f * ( qw * gy - qx * gz + qz * gx) * dt_s;
    q_.z += 0.5f * ( qw * gz + qx * gy - qy * gx) * dt_s;

    float inv = 1.0f / std::sqrt(q_.w * q_.w + q_.x * q_.x + q_.y * q_.y + q_.z * q_.z);
    q_.w *= inv; q_.x *= inv; q_.y *= inv; q_.z *= inv;
}

float MahonyAhrs::world_vertical_accel_mps2(float ax, float ay, float az) const {
    // Rotate body acceleration to world Z: row 3 of R(q) dotted with a
    float r20 = 2.0f * (q_.x * q_.z - q_.w * q_.y);
    float r21 = 2.0f * (q_.y * q_.z + q_.w * q_.x);
    float r22 = 1.0f - 2.0f * (q_.x * q_.x + q_.y * q_.y);
    return (r20 * ax + r21 * ay + r22 * az) - 9.80665f;
}

float MahonyAhrs::tilt_angle_deg() const {
    float r22 = std::clamp(1.0f - 2.0f * (q_.x * q_.x + q_.y * q_.y), -1.0f, 1.0f);
    return std::acos(r22) * (180.0f / 3.14159265358979323846f);
}

} // namespace enigma::core
