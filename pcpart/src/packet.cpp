#include "optical_link/packet.hpp"
#include "optical_link/crc8.hpp"
#include <algorithm>
#include <stdexcept>
#include <utility>

namespace optical_link {
namespace {

bool valid_session(Byte value) noexcept {
    switch (static_cast<SessionType>(value)) {
    case SessionType::open: case SessionType::data:
    case SessionType::close: case SessionType::ping: return true;
    }
    return false;
}

bool valid_content(Byte value) noexcept {
    switch (static_cast<ContentType>(value)) {
    case ContentType::text: case ContentType::image:
    case ContentType::file: case ContentType::service: return true;
    }
    return false;
}

PacketDecodeResult failure(PacketError error) { return {std::nullopt, 0, error}; }

} // namespace

Block pack(const Packet& packet) {
    if (packet.payload.size() > kPayloadSize) {
        throw std::invalid_argument("Payload exceeds 217 bytes");
    }
    if (!valid_session(static_cast<Byte>(packet.session))) {
        throw std::invalid_argument("Unknown session type");
    }
    if (!valid_content(static_cast<Byte>(packet.content))) {
        throw std::invalid_argument("Unknown content type");
    }
    Block block{};
    block[0] = static_cast<Byte>(packet.sequence >> 8);
    block[1] = static_cast<Byte>(packet.sequence & 0xFF);
    block[2] = static_cast<Byte>(packet.payload.size());
    block[3] = static_cast<Byte>(packet.session);
    block[4] = static_cast<Byte>(packet.content);
    std::copy(packet.payload.begin(), packet.payload.end(), block.begin() + kHeaderSize);
    block.back() = crc8(std::span<const Byte>(block).first(kBlockSize - 1));
    return block;
}

PacketDecodeResult unpack(std::span<const Byte> block) {
    if (block.size() != kBlockSize) return failure(PacketError::invalid_size);
    if (crc8(block.first(kBlockSize - 1)) != block.back()) {
        return failure(PacketError::crc_mismatch);
    }
    const std::size_t size = block[2];
    if (size > kPayloadSize) return failure(PacketError::invalid_payload_length);
    if (!valid_session(block[3])) return failure(PacketError::invalid_session_type);
    if (!valid_content(block[4])) return failure(PacketError::invalid_content_type);
    const auto payload = block.subspan(kHeaderSize, size);
    const auto padding = block.subspan(kHeaderSize + size, kPayloadSize - size);
    if (std::any_of(padding.begin(), padding.end(), [](Byte b) { return b != 0; })) {
        return failure(PacketError::invalid_padding);
    }
    Packet packet;
    packet.sequence = static_cast<std::uint16_t>((static_cast<std::uint16_t>(block[0]) << 8) | block[1]);
    packet.session = static_cast<SessionType>(block[3]);
    packet.content = static_cast<ContentType>(block[4]);
    packet.payload.assign(payload.begin(), payload.end());
    return {std::move(packet), 0, PacketError::none};
}

Codeword encode_packet(const Packet& packet) { return ReedSolomon::encode(pack(packet)); }

PacketDecodeResult decode_packet(std::span<const Byte> codeword) {
    const auto result = ReedSolomon::decode(codeword);
    if (!result) {
        return failure(result.error == RsError::invalid_size
                           ? PacketError::invalid_size : PacketError::rs_uncorrectable);
    }
    auto decoded = unpack(*result.block);
    decoded.corrected_symbols = result.corrected_symbols;
    return decoded;
}

} // namespace optical_link
