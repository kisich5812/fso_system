#pragma once

#include "optical_link/types.hpp"
#include <span>

namespace optical_link {

// CRC-8/SMBUS: poly=0x07, init=0, refin=false, refout=false, xorout=0.
[[nodiscard]] Byte crc8(std::span<const Byte> bytes) noexcept;

} // namespace optical_link
