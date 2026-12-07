#pragma once

#include "optical_link/types.hpp"
#include <optional>
#include <span>
#include <vector>

namespace optical_link {

enum class Command : Byte {
    tx_packet = 0x01, rx_packet = 0x02, buffer_status = 0x03, ping = 0x04, log = 0x05, link_state = 0x06
};

struct Frame {
    Command command{};
    std::uint32_t request_id = 0;
    std::vector<Byte> payload;
    bool operator==(const Frame&) const = default;
};

inline constexpr std::size_t kMaxFramePayload = kCodewordSize;
inline constexpr std::size_t kMaxRawFrameSize = 1 + 4 + kMaxFramePayload + 2;
inline constexpr std::size_t kMaxEncodedFrameSize = kMaxRawFrameSize + kMaxRawFrameSize / 254 + 1;

// CRC-16/IBM-3740 (CCITT-FALSE), poly=0x1021, init=0xFFFF, no reflection/xorout.
[[nodiscard]] std::uint16_t crc16(std::span<const Byte> bytes) noexcept;
[[nodiscard]] std::vector<Byte> cobs_encode(std::span<const Byte> bytes);
[[nodiscard]] std::optional<std::vector<Byte>> cobs_decode(std::span<const Byte> bytes);
// command:u8, request_id:u32 BE, payload:0..255, crc16:u16 BE; COBS + final 0x00.
[[nodiscard]] std::vector<Byte> encode_frame(const Frame& frame);

struct ParserStats {
    std::uint64_t valid_frames = 0;
    std::uint64_t invalid_cobs = 0;
    std::uint64_t invalid_size = 0;
    std::uint64_t invalid_crc = 0;
    std::uint64_t oversized_frames = 0;
};

// Bounded streaming parser. Invalid candidates are discarded at a delimiter;
// boot text, empty delimiters, partial/coalesced reads need no special handling.
class FrameParser {
public:
    [[nodiscard]] std::vector<Frame> feed(std::span<const Byte> bytes);
    [[nodiscard]] const ParserStats& stats() const noexcept { return stats_; }
private:
    std::vector<Byte> candidate_;
    bool discarding_ = false;
    ParserStats stats_;
};

} // namespace optical_link
