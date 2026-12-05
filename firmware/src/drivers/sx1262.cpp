#include "enigma/drivers/sx1262.hpp"

#include <cstring>

namespace enigma::drivers {

bool Sx1262::write_cmd(uint8_t opcode, const uint8_t* params, size_t len) {
    uint8_t tx[64]{};
    if (len + 1 > sizeof(tx)) return false;
    tx[0] = opcode;
    if (params && len > 0) std::memcpy(tx + 1, params, len);
    return hal_.spi_transfer(hal::SpiBus::SPI2_RfFlash, hal::ChipSelect::SX1262, tx, nullptr, len + 1);
}

bool Sx1262::init(const LoraConfig& cfg) {
    cfg_ = cfg;
    // SetStandby(STDBY_RC)
    uint8_t stby = 0x00;
    if (!write_cmd(0x80, &stby, 1)) return false;

    // SetPacketType(LORA = 0x01)
    uint8_t pkt = 0x01;
    write_cmd(0x8A, &pkt, 1);

    // SetRfFrequency (868.1 MHz -> frf = freq * 2^25 / 32e6)
    uint32_t frf = static_cast<uint32_t>((static_cast<uint64_t>(cfg_.freq_hz) << 25) / 32000000ULL);
    uint8_t fbuf[4]{
        static_cast<uint8_t>((frf >> 24) & 0xFF),
        static_cast<uint8_t>((frf >> 16) & 0xFF),
        static_cast<uint8_t>((frf >> 8) & 0xFF),
        static_cast<uint8_t>(frf & 0xFF)
    };
    write_cmd(0x86, fbuf, 4);

    // SetModulationParams (SF, BW=125kHz=0x04, CR=4/5=0x01, LDRO=0)
    uint8_t mod[4]{cfg_.spreading_factor, 0x04, 0x01, 0x00};
    write_cmd(0x8B, mod, 4);

    // SetTxParams (+14 dBm, 40us ramp)
    uint8_t txp[2]{static_cast<uint8_t>(cfg_.tx_power_dbm), 0x02};
    write_cmd(0x8E, txp, 2);
    return true;
}

bool Sx1262::transmit(const uint8_t* payload, size_t len) {
    if (!payload || len == 0 || len > 60) return false;
    uint8_t buf[64]{};
    buf[0] = 0x0E; // WriteBuffer
    buf[1] = 0x00; // Offset 0
    std::memcpy(buf + 2, payload, len);
    if (!hal_.spi_transfer(hal::SpiBus::SPI2_RfFlash, hal::ChipSelect::SX1262, buf, nullptr, len + 2)) {
        return false;
    }

    // SetTx (timeout = 0)
    uint8_t txcmd[3]{0, 0, 0};
    if (!write_cmd(0x83, txcmd, 3)) return false;
    ++tx_count_;
    return true;
}

} // namespace enigma::drivers
