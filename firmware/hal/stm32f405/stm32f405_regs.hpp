#pragma once

#include <cstdint>

// Minimal bare-metal STM32F405RGT6 peripheral register definitions (RM0090)
namespace enigma::stm32 {

constexpr uint32_t PERIPH_BASE     = 0x40000000UL;
constexpr uint32_t APB1PERIPH_BASE = PERIPH_BASE + 0x00000000UL;
constexpr uint32_t APB2PERIPH_BASE = PERIPH_BASE + 0x00010000UL;
constexpr uint32_t AHB1PERIPH_BASE = PERIPH_BASE + 0x00020000UL;

struct RccRegs {
    volatile uint32_t CR;
    volatile uint32_t PLLCFGR;
    volatile uint32_t CFGR;
    volatile uint32_t CIR;
    volatile uint32_t AHB1RSTR;
    volatile uint32_t AHB2RSTR;
    volatile uint32_t AHB3RSTR;
    uint32_t RESERVED0;
    volatile uint32_t APB1RSTR;
    volatile uint32_t APB2RSTR;
    uint32_t RESERVED1[2];
    volatile uint32_t AHB1ENR;
    volatile uint32_t AHB2ENR;
    volatile uint32_t AHB3ENR;
    uint32_t RESERVED2;
    volatile uint32_t APB1ENR;
    volatile uint32_t APB2ENR;
};

struct GpioRegs {
    volatile uint32_t MODER;
    volatile uint32_t OTYPER;
    volatile uint32_t OSPEEDR;
    volatile uint32_t PUPDR;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t LCKR;
    volatile uint32_t AFR[2];
};

struct SpiRegs {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SR;
    volatile uint32_t DR;
    volatile uint32_t CRCPR;
    volatile uint32_t RXCRCR;
    volatile uint32_t TXCRCR;
    volatile uint32_t I2SCFGR;
    volatile uint32_t I2SPR;
};

struct UsartRegs {
    volatile uint32_t SR;
    volatile uint32_t DR;
    volatile uint32_t BRR;
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t CR3;
    volatile uint32_t GTPR;
};

struct AdcRegs {
    volatile uint32_t SR;
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SMPR1;
    volatile uint32_t SMPR2;
    volatile uint32_t JOFR[4];
    volatile uint32_t HTR;
    volatile uint32_t LTR;
    volatile uint32_t SQR1;
    volatile uint32_t SQR2;
    volatile uint32_t SQR3;
    volatile uint32_t JSQR;
    volatile uint32_t JDR[4];
    volatile uint32_t DR;
};

struct TimRegs {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SMCR;
    volatile uint32_t DIER;
    volatile uint32_t SR;
    volatile uint32_t EGR;
    volatile uint32_t CCMR1;
    volatile uint32_t CCMR2;
    volatile uint32_t CCER;
    volatile uint32_t CNT;
    volatile uint32_t PSC;
    volatile uint32_t ARR;
};

inline RccRegs*   const RCC    = reinterpret_cast<RccRegs*>(AHB1PERIPH_BASE + 0x3800UL);
inline GpioRegs*  const GPIOA  = reinterpret_cast<GpioRegs*>(AHB1PERIPH_BASE + 0x0000UL);
inline GpioRegs*  const GPIOB  = reinterpret_cast<GpioRegs*>(AHB1PERIPH_BASE + 0x0400UL);
inline GpioRegs*  const GPIOC  = reinterpret_cast<GpioRegs*>(AHB1PERIPH_BASE + 0x0800UL);
inline SpiRegs*   const SPI1   = reinterpret_cast<SpiRegs*>(APB2PERIPH_BASE + 0x3000UL);
inline SpiRegs*   const SPI2   = reinterpret_cast<SpiRegs*>(APB1PERIPH_BASE + 0x3800UL);
inline UsartRegs* const USART1 = reinterpret_cast<UsartRegs*>(APB2PERIPH_BASE + 0x1000UL);
inline AdcRegs*   const ADC1   = reinterpret_cast<AdcRegs*>(APB2PERIPH_BASE + 0x2000UL);
inline TimRegs*   const TIM2   = reinterpret_cast<TimRegs*>(APB1PERIPH_BASE + 0x0000UL);

} // namespace enigma::stm32
