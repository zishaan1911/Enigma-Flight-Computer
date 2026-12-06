#include "enigma/flight_computer.hpp"

#ifdef ENIGMA_STM32F405
#include "stm32_hal.cpp"

int main() {
    enigma::stm32::Stm32F405Hal hal;
    hal.init_clocks_168mhz();

    enigma::FlightComputer fc(hal);
    if (!fc.init()) {
        while (true) {
            hal.led_set(enigma::hal::LedId::Armed, true);
            hal.delay_us(200000);
            hal.led_set(enigma::hal::LedId::Armed, false);
            hal.delay_us(200000);
        }
    }

    while (true) {
        uint64_t t0 = hal.micros();
        fc.step();
        // 200 Hz deterministic loop (5000 us period)
        while ((hal.micros() - t0) < 5000ULL) {}
    }
}
#endif
