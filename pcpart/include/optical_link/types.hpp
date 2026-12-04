#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace optical_link {

using Byte = std::uint8_t;
inline constexpr std::size_t kHeaderSize = 5;
inline constexpr std::size_t kPayloadSize = 217;
inline constexpr std::size_t kBlockSize = 223;
inline constexpr std::size_t kParitySize = 32;
inline constexpr std::size_t kCodewordSize = 255;
inline constexpr std::size_t kMaxCorrectableSymbols = kParitySize / 2;
using Block = std::array<Byte, kBlockSize>;
using Codeword = std::array<Byte, kCodewordSize>;
static_assert(kHeaderSize + kPayloadSize + 1 == kBlockSize);
static_assert(kBlockSize + kParitySize == kCodewordSize);

} // namespace optical_link
