#pragma once

#include "optical_link/types.hpp"
#include <optional>
#include <span>

namespace optical_link {

enum class RsError { none, invalid_size, uncorrectable };

struct RsDecodeResult {
    std::optional<Block> block;
    std::size_t corrected_symbols = 0;
    RsError error = RsError::none;
    [[nodiscard]] explicit operator bool() const noexcept { return block.has_value(); }
};

// Systematic RS(255,223), GF(256), primitive polynomial 0x11D, alpha=2.
// g(x) = product (x + alpha^i), i=0..31. Highest coefficient first.
// No erasure input; corrects up to 16 unknown byte errors.
class ReedSolomon {
public:
    [[nodiscard]] static Codeword encode(const Block& block) noexcept;
    [[nodiscard]] static RsDecodeResult decode(std::span<const Byte> codeword) noexcept;
};

} // namespace optical_link
