#include "enigma/drivers/w25q128.hpp"

#include <cstring>

namespace enigma::drivers {

bool W25q128::init() {
    uint8_t tx[4]{0x9Fu, 0, 0, 0}; // JEDEC ID
    uint8_t rx[4]{};
    if (!hal_.spi_transfer(hal::SpiBus::SPI2_RfFlash, hal::ChipSelect::W25Q128, tx, rx, 4)) {
        return false;
    }
    // Winbond W25Q128JV: Manufacturer 0xEF, Memory Type 0x40, Capacity 0x18
    return rx[1] == 0xEF && rx[3] == 0x18;
}

bool W25q128::write_enable() {
    uint8_t cmd = 0x06u;
    return hal_.spi_transfer(hal::SpiBus::SPI2_RfFlash, hal::ChipSelect::W25Q128, &cmd, nullptr, 1);
}

bool W25q128::write_page(uint32_t addr, const uint8_t* data, size_t len) {
    if (!data || len == 0 || len > 256) return false;
    if (!write_enable()) return false;

    uint8_t tx[260]{};
    tx[0] = 0x02u; // Page Program
    tx[1] = static_cast<uint8_t>((addr >> 16) & 0xFF);
    tx[2] = static_cast<uint8_t>((addr >> 8) & 0xFF);
    tx[3] = static_cast<uint8_t>(addr & 0xFF);
    std::memcpy(tx + 4, data, len);
    return hal_.spi_transfer(hal::SpiBus::SPI2_RfFlash, hal::ChipSelect::W25Q128, tx, nullptr, len + 4);
}

bool W25q128::read_data(uint32_t addr, uint8_t* out, size_t len) {
    if (!out || len == 0 || len > 256) return false;
    uint8_t tx[260]{};
    uint8_t rx[260]{};
    tx[0] = 0x03u; // Read Data
    tx[1] = static_cast<uint8_t>((addr >> 16) & 0xFF);
    tx[2] = static_cast<uint8_t>((addr >> 8) & 0xFF);
    tx[3] = static_cast<uint8_t>(addr & 0xFF);
    if (!hal_.spi_transfer(hal::SpiBus::SPI2_RfFlash, hal::ChipSelect::W25Q128, tx, rx, len + 4)) {
        return false;
    }
    std::memcpy(out, rx + 4, len);
    return true;
}

bool W25q128::append_record(const uint8_t* data, size_t len) {
    if (write_ptr_ + len > kCapacityBytes) return false;
    // Handle page boundary splits cleanly
    size_t offset = 0;
    while (offset < len) {
        uint32_t page_rem = 256U - (write_ptr_ & 0xFFU);
        size_t chunk = (len - offset < page_rem) ? (len - offset) : page_rem;
        if (!write_page(write_ptr_, data + offset, chunk)) return false;
        write_ptr_ += static_cast<uint32_t>(chunk);
        offset += chunk;
    }
    return true;
}

} // namespace enigma::drivers
