#pragma once

#include "enigma/hal.hpp"
#include <cstddef>
#include <cstdint>

namespace enigma::drivers {

class W25q128 {
public:
    explicit W25q128(hal::IHal& hal) : hal_(hal) {}
    bool init();
    bool write_page(uint32_t addr, const uint8_t* data, size_t len);
    bool read_data(uint32_t addr, uint8_t* out, size_t len);
    bool append_record(const uint8_t* data, size_t len);

    uint32_t bytes_written() const { return write_ptr_; }
    static constexpr uint32_t kCapacityBytes = 16U * 1024U * 1024U; // 16 MB

private:
    hal::IHal& hal_;
    uint32_t write_ptr_{0};
    bool write_enable();
};

} // namespace enigma::drivers
