#pragma once

#include "optical_link/reed_solomon.hpp"
#include <vector>

namespace optical_link {

enum class SessionType : Byte { open = 1, data = 2, close = 3, ping = 4 };
enum class ContentType : Byte { text = 1, image = 2, file = 3, service = 4 };

struct Packet {
    std::uint16_t sequence = 0;
    SessionType session = SessionType::data;
    ContentType content = ContentType::text;
    std::vector<Byte> payload;
    bool operator==(const Packet&) const = default;
};

enum class PacketError {
    none, invalid_size, invalid_payload_length, invalid_session_type,
    invalid_content_type, invalid_padding, crc_mismatch, rs_uncorrectable
};

struct PacketDecodeResult {
    std::optional<Packet> packet;
    std::size_t corrected_symbols = 0;
    PacketError error = PacketError::none;
    [[nodiscard]] explicit operator bool() const noexcept { return packet.has_value(); }
};

// Outgoing invalid payload/flags: std::invalid_argument.
// Incoming malformed data: result.error; no packet is delivered on failure.
[[nodiscard]] Block pack(const Packet& packet);
[[nodiscard]] PacketDecodeResult unpack(std::span<const Byte> block);
[[nodiscard]] Codeword encode_packet(const Packet& packet);
[[nodiscard]] PacketDecodeResult decode_packet(std::span<const Byte> codeword);

} // namespace optical_link
