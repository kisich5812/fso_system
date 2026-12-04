#include "optical_link/crc8.hpp"

namespace optical_link {

Byte crc8(std::span<const Byte> bytes) noexcept {
    Byte crc = 0;
    for (const Byte byte : bytes) {
        crc ^= byte;
        for (int bit = 0; bit < 8; ++bit) {
            crc = static_cast<Byte>((crc << 1) ^ ((crc & 0x80) != 0 ? 0x07 : 0));
        }
    }
    return crc;
}

} // namespace optical_link
