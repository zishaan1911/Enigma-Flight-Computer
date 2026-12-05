#include "enigma/hal.hpp"
#include "stm32f405_regs.hpp"

namespace enigma::stm32 {

class Stm32F405Hal final : public enigma::hal::IHal {
public:
    void init_clocks_168mhz() {
        // Enable HSE (8 MHz crystal Y1)
        RCC->CR |= (1UL << 16);
        while ((RCC->CR & (1UL << 17)) == 0) {}

        // PLL: 8 MHz / M=8 * N=336 / P=2 => 168 MHz SYSCLK, Q=7 => 48 MHz USB
        RCC->PLLCFGR = (8UL) | (336UL << 6) | (0UL << 16) | (1UL << 22) | (7UL << 24);
        RCC->CR |= (1UL << 24);
        while ((RCC->CR & (1UL << 25)) == 0) {}

        // Enable GPIOA/B/C, SPI1/2, USART1, ADC1, TIM2 clocks
        RCC->AHB1ENR |= (1UL << 0) | (1UL << 1) | (1UL << 2);
        RCC->APB1ENR |= (1UL << 0) | (1UL << 14); // TIM2, SPI2
        RCC->APB2ENR |= (1UL << 4) | (1UL << 8) | (1UL << 12); // USART1, ADC1, SPI1

        // Configure TIM2 as 1 MHz free-running microsecond counter (84 MHz / 84)
        TIM2->PSC = 83;
        TIM2->ARR = 0xFFFFFFFFUL;
        TIM2->CR1 = 1UL;
    }

    uint64_t micros() const override {
        return static_cast<uint64_t>(TIM2->CNT);
    }

    void delay_us(uint32_t us) override {
        uint32_t start = TIM2->CNT;
        while ((TIM2->CNT - start) < us) {}
    }

    bool spi_transfer(enigma::hal::SpiBus bus, enigma::hal::ChipSelect cs,
                      const uint8_t* tx, uint8_t* rx, size_t len) override {
        SpiRegs* spi = (bus == enigma::hal::SpiBus::SPI1_Sensors) ? SPI1 : SPI2;
        set_cs(cs, false);
        for (size_t i = 0; i < len; ++i) {
            while ((spi->SR & (1UL << 1)) == 0) {} // TXE
            spi->DR = tx ? tx[i] : 0xFF;
            while ((spi->SR & (1UL << 0)) == 0) {} // RXNE
            uint8_t b = static_cast<uint8_t>(spi->DR);
            if (rx) rx[i] = b;
        }
        set_cs(cs, true);
        return true;
    }

    size_t uart_read(uint8_t* buf, size_t max_len) override {
        size_t n = 0;
        while (n < max_len && (USART1->SR & (1UL << 5))) {
            buf[n++] = static_cast<uint8_t>(USART1->DR & 0xFF);
        }
        return n;
    }

    size_t uart_write(const uint8_t* buf, size_t len) override {
        for (size_t i = 0; i < len; ++i) {
            while ((USART1->SR & (1UL << 7)) == 0) {}
            USART1->DR = buf[i];
        }
        return len;
    }

    float adc_read_volts(enigma::hal::AdcChannel ch) override {
        ADC1->SQR3 = static_cast<uint32_t>(ch);
        ADC1->CR2 |= (1UL << 30); // SWSTART
        while ((ADC1->SR & (1UL << 1)) == 0) {} // EOC
        return (static_cast<float>(ADC1->DR & 0xFFF) / 4095.0f) * 3.3f;
    }

    void pyro_set_gate(uint8_t channel, bool fire) override {
        if (channel >= 4) return;
        uint32_t pin = 6U + channel; // PC6..PC9 -> Q1..Q4
        GPIOC->BSRR = fire ? (1UL << pin) : (1UL << (pin + 16U));
    }

    bool pyro_hw_armed() const override {
        return (GPIOC->IDR & (1UL << 10)) != 0;
    }

    void led_set(enigma::hal::LedId led, bool on) override {
        uint32_t pin = static_cast<uint32_t>(led); // PC0..PC3 -> D1..D4
        GPIOC->BSRR = on ? (1UL << pin) : (1UL << (pin + 16U));
    }

    void buzzer_set(uint16_t /*freq_hz*/, bool on) override {
        GPIOB->BSRR = on ? (1UL << 0) : (1UL << 16);
    }

private:
    void set_cs(enigma::hal::ChipSelect cs, bool high) {
        uint32_t pin = static_cast<uint32_t>(cs); // PB4..PB9
        GPIOB->BSRR = high ? (1UL << (pin + 4U)) : (1UL << (pin + 20U));
    }
};

} // namespace enigma::stm32
