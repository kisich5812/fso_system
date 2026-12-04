#pragma once

#include "optical_link/types.hpp"
#include <span>
#include <string>

namespace optical_link {
using Sha256 = std::array<Byte, 32>;
[[nodiscard]] Sha256 sha256(std::span<const Byte> bytes) noexcept;
[[nodiscard]] std::string hex_digest(const Sha256& digest);
} // namespace optical_link
