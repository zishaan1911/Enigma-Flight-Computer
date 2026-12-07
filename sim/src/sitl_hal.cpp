#include "enigma/sim/sitl_hal.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace enigma::sim {

namespace {
constexpr float kG = 9.80665f;
constexpr float kRadToDeg = 180.0f / 3.14159265358979323846f;
}

SitlHal::SitlHal(RocketSim& sim) : sim_(sim), flash_mem_(65536, 0xFF) {}

void SitlHal::advance_us(uint64_t dt_us) {
    now_us_ += dt_us;
    sim_.step(static_cast<float>(dt_us) * 1e-6f);
    if (now_us_ - last_gnss_us_ >= 200000ULL) { // 5 Hz u-blox MAX-M10S
        last_gnss_us_ = now_us_;
        enqueue_ubx_nav_pvt();
    }
}

void SitlHal::set_continuity(uint8_t ch, bool connected) {
    if (ch < 4) continuity_[ch] = connected;
}

void SitlHal::enqueue_ubx_nav_pvt() {
    uint8_t frame[100]{};
    frame[0] = 0xB5; frame[1] = 0x62;
    frame[2] = 0x01; frame[3] = 0x07;
    frame[4] = 92;   frame[5] = 0;

    uint8_t* p = frame + 6;
    p[20] = 3;  // 3D fix
    p[23] = 11; // 11 satellites

    int32_t lon = static_cast<int32_t>(8.5417 * 1e7);   // Zurich/EU test site
    int32_t lat = static_cast<int32_t>(47.3769 * 1e7);
    int32_t alt_mm = static_cast<int32_t>((400.0f + sim_.truth().altitude_m) * 1000.0f);
    std::memcpy(p + 24, &lon, 4);
    std::memcpy(p + 28, &lat, 4);
    std::memcpy(p + 36, &alt_mm, 4);

    uint8_t ck_a = 0, ck_b = 0;
    for (size_t i = 2; i < 98; ++i) {
        ck_a = static_cast<uint8_t>(ck_a + frame[i]);
        ck_b = static_cast<uint8_t>(ck_b + ck_a);
    }
    frame[98] = ck_a;
    frame[99] = ck_b;
    gnss_queue_.insert(gnss_queue_.end(), frame, frame + 100);
}

bool SitlHal::spi_transfer(hal::SpiBus /*bus*/, hal::ChipSelect cs,
                           const uint8_t* tx, uint8_t* rx, size_t len) {
    if (len == 0) return true;
    if (rx) std::memset(rx, 0, len);

    const auto& tr = sim_.truth();
    // Specific force sensed by accelerometers = world_accel + g along body Z
    const float spec_az = tr.accel_z_mps2 + kG;

    switch (cs) {
        case hal::ChipSelect::BMI088_Accel: {
            if (!tx || !rx) return true;
            uint8_t reg = tx[0] & 0x7Fu;
            if ((tx[0] & 0x80u) && reg == 0x00 && len >= 3) {
                rx[2] = 0x1E; // BMI088 Accel Chip ID
            } else if ((tx[0] & 0x80u) && reg == 0x12 && len >= 8) {
                // Clamp at ±24g like real BMI088 hardware
                float clamped_az = std::clamp(spec_az, -24.0f * kG, 24.0f * kG);
                int16_t raw_z = static_cast<int16_t>(std::clamp(clamped_az / (24.0f * kG) * 32767.0f, -32768.0f, 32767.0f));
                int16_t raw_x = 0, raw_y = 0;
                rx[2] = static_cast<uint8_t>(raw_x & 0xFF); rx[3] = static_cast<uint8_t>(raw_x >> 8);
                rx[4] = static_cast<uint8_t>(raw_y & 0xFF); rx[5] = static_cast<uint8_t>(raw_y >> 8);
                rx[6] = static_cast<uint8_t>(raw_z & 0xFF); rx[7] = static_cast<uint8_t>(raw_z >> 8);
            }
            return true;
        }

        case hal::ChipSelect::BMI088_Gyro: {
            if (!tx || !rx) return true;
            uint8_t reg = tx[0] & 0x7Fu;
            if ((tx[0] & 0x80u) && reg == 0x00 && len >= 2) {
                rx[1] = 0x0F; // BMI088 Gyro Chip ID
            } else if ((tx[0] & 0x80u) && reg == 0x02 && len >= 7) {
                auto enc = [](float rads) -> int16_t {
                    float degs = rads * kRadToDeg;
                    return static_cast<int16_t>(std::clamp(degs / 2000.0f * 32767.0f, -32768.0f, 32767.0f));
                };
                int16_t gx = enc(tr.pitch_rate_rads);
                int16_t gy = 0;
                int16_t gz = enc(tr.roll_rate_rads);
                rx[1] = static_cast<uint8_t>(gx & 0xFF); rx[2] = static_cast<uint8_t>(gx >> 8);
                rx[3] = static_cast<uint8_t>(gy & 0xFF); rx[4] = static_cast<uint8_t>(gy >> 8);
                rx[5] = static_cast<uint8_t>(gz & 0xFF); rx[6] = static_cast<uint8_t>(gz >> 8);
            }
            return true;
        }

        case hal::ChipSelect::ADXL375: {
            if (!tx || !rx) return true;
            uint8_t reg = tx[0] & 0x3Fu;
            if ((tx[0] & 0x80u) && reg == 0x00 && len >= 2) {
                rx[1] = 0xE5;
            } else if ((tx[0] & 0x80u) && reg == 0x32 && len >= 7) {
                float clamped_az = std::clamp(spec_az, -200.0f * kG, 200.0f * kG);
                int16_t raw_z = static_cast<int16_t>(clamped_az / (0.049f * kG));
                rx[5] = static_cast<uint8_t>(raw_z & 0xFF);
                rx[6] = static_cast<uint8_t>(raw_z >> 8);
            }
            return true;
        }

        case hal::ChipSelect::MS5611: {
            if (!tx) return true;
            uint8_t cmd = tx[0];
            if (cmd >= 0xA2 && cmd <= 0xAC && rx && len >= 3) {
                size_t idx = (cmd - 0xA2) / 2;
                rx[1] = static_cast<uint8_t>(ms5611_prom_[idx] >> 8);
                rx[2] = static_cast<uint8_t>(ms5611_prom_[idx] & 0xFF);
            } else if (cmd == 0x46 || cmd == 0x56) {
                ms5611_last_cmd_ = cmd;
            } else if (cmd == 0x00 && rx && len >= 4) {
                // Invert MS5611 equations at T = 20.00 C (dT = 0)
                const int64_t c1 = ms5611_prom_[0];
                const int64_t c2 = ms5611_prom_[1];
                const int64_t c5 = ms5611_prom_[4];
                uint32_t adc = 0;
                if (ms5611_last_cmd_ == 0x56) {
                    adc = static_cast<uint32_t>(c5 << 8); // 20.00 C
                } else {
                    int64_t off  = c2 << 16;
                    int64_t sens = c1 << 15;
                    int64_t p_pa = static_cast<int64_t>(tr.pressure_pa);
                    int64_t d1 = (((p_pa << 15) + off) << 21) / sens;
                    adc = static_cast<uint32_t>(std::max<int64_t>(1, d1));
                }
                rx[1] = static_cast<uint8_t>((adc >> 16) & 0xFF);
                rx[2] = static_cast<uint8_t>((adc >> 8) & 0xFF);
                rx[3] = static_cast<uint8_t>(adc & 0xFF);
            }
            return true;
        }

        case hal::ChipSelect::SX1262: {
            if (!tx) return true;
            if (tx[0] == 0x0E && len > 2) {
                sx_tx_buf_.assign(tx + 2, tx + len);
            } else if (tx[0] == 0x83 && !sx_tx_buf_.empty()) {
                lora_packets_.push_back(sx_tx_buf_);
            }
            return true;
        }

        case hal::ChipSelect::W25Q128: {
            if (!tx) return true;
            if (tx[0] == 0x9F && rx && len >= 4) {
                rx[1] = 0xEF; rx[2] = 0x40; rx[3] = 0x18;
            } else if (tx[0] == 0x06) {
                flash_wel_ = true;
            } else if (tx[0] == 0x02 && flash_wel_ && len > 4) {
                uint32_t addr = (static_cast<uint32_t>(tx[1]) << 16) |
                                (static_cast<uint32_t>(tx[2]) << 8) | tx[3];
                for (size_t i = 0; i < len - 4 && addr + i < flash_mem_.size(); ++i) {
                    flash_mem_[addr + i] = tx[4 + i];
                }
                flash_wel_ = false;
            } else if (tx[0] == 0x03 && rx && len > 4) {
                uint32_t addr = (static_cast<uint32_t>(tx[1]) << 16) |
                                (static_cast<uint32_t>(tx[2]) << 8) | tx[3];
                for (size_t i = 0; i < len - 4 && addr + i < flash_mem_.size(); ++i) {
                    rx[4 + i] = flash_mem_[addr + i];
                }
            }
            return true;
        }
    }
    return true;
}

size_t SitlHal::uart_read(uint8_t* buf, size_t max_len) {
    if (!buf || gnss_queue_.empty()) return 0;
    size_t n = std::min(max_len, gnss_queue_.size());
    std::memcpy(buf, gnss_queue_.data(), n);
    gnss_queue_.erase(gnss_queue_.begin(), gnss_queue_.begin() + static_cast<std::ptrdiff_t>(n));
    return n;
}

size_t SitlHal::uart_write(const uint8_t* /*buf*/, size_t len) {
    return len;
}

float SitlHal::adc_read_volts(hal::AdcChannel ch) {
    switch (ch) {
        case hal::AdcChannel::PyroCont1:
        case hal::AdcChannel::PyroCont2:
        case hal::AdcChannel::PyroCont3:
        case hal::AdcChannel::PyroCont4: {
            size_t idx = static_cast<size_t>(ch);
            return continuity_[idx] ? 1.85f : 0.05f; // 1.85V = healthy e-match continuity
        }
        case hal::AdcChannel::VbatSense:
            return 7.85f / 4.03f; // Fresh 2S LiPo (7.85V)
        case hal::AdcChannel::PyroArmSense:
            return hw_armed_ ? 2.1f : 0.0f;
    }
    return 0.0f;
}

void SitlHal::pyro_set_gate(uint8_t channel, bool fire) {
    if (channel >= 4) return;
    pyro_gates_[channel] = fire;
    if (fire && hw_armed_ && continuity_[channel]) {
        if (channel == 0 || channel == 2) sim_.deploy_drogue();
        if (channel == 1 || channel == 3) sim_.deploy_main();
    }
}

void SitlHal::led_set(hal::LedId led, bool on) {
    leds_[static_cast<size_t>(led)] = on;
}

void SitlHal::buzzer_set(uint16_t /*freq_hz*/, bool on) {
    buzzer_on_ = on;
}

} // namespace enigma::sim
