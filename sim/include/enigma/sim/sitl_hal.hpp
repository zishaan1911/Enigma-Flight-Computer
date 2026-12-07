#pragma once

#include "enigma/hal.hpp"
#include "enigma/sim/rocket_sim.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace enigma::sim {

class SitlHal final : public hal::IHal {
public:
    explicit SitlHal(RocketSim& sim);

    void advance_us(uint64_t dt_us);
    void set_hw_arm_switch(bool closed) { hw_armed_ = closed; }
    void set_continuity(uint8_t ch, bool connected);

    bool led_state(hal::LedId led) const { return leds_[static_cast<size_t>(led)]; }
    bool pyro_gate_state(uint8_t ch) const { return ch < 4 ? pyro_gates_[ch] : false; }
    bool buzzer_on() const { return buzzer_on_; }
    const std::vector<std::vector<uint8_t>>& lora_tx_log() const { return lora_packets_; }
    const std::vector<uint8_t>& flash_memory() const { return flash_mem_; }

    // IHal overrides
    uint64_t micros() const override { return now_us_; }
    void delay_us(uint32_t us) override { now_us_ += us; }

    bool spi_transfer(hal::SpiBus bus, hal::ChipSelect cs,
                      const uint8_t* tx, uint8_t* rx, size_t len) override;
    size_t uart_read(uint8_t* buf, size_t max_len) override;
    size_t uart_write(const uint8_t* buf, size_t len) override;
    float adc_read_volts(hal::AdcChannel ch) override;
    void pyro_set_gate(uint8_t channel, bool fire) override;
    bool pyro_hw_armed() const override { return hw_armed_; }
    void led_set(hal::LedId led, bool on) override;
    void buzzer_set(uint16_t freq_hz, bool on) override;

private:
    RocketSim& sim_;
    uint64_t now_us_{0};
    bool hw_armed_{false};
    std::array<bool, 4> continuity_{true, true, true, true};
    std::array<bool, 4> pyro_gates_{false, false, false, false};
    std::array<bool, 4> leds_{false, false, false, false};
    bool buzzer_on_{false};

    // MS5611 factory PROM (exact TE datasheet example coefficients)
    std::array<uint16_t, 6> ms5611_prom_{40127, 36924, 23317, 23282, 33464, 28312};
    uint8_t ms5611_last_cmd_{0};

    // W25Q128JV simulated NOR flash (64 KB backing buffer for SITL)
    std::vector<uint8_t> flash_mem_;
    bool flash_wel_{false};

    // SX1262 simulated TX buffer & packet log
    std::vector<uint8_t> sx_tx_buf_;
    std::vector<std::vector<uint8_t>> lora_packets_;

    // UBX-NAV-PVT synthetic GNSS queue
    std::vector<uint8_t> gnss_queue_;
    uint64_t last_gnss_us_{0};
    void enqueue_ubx_nav_pvt();
};

} // namespace enigma::sim
