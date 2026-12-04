#include "optical_link/framing.hpp"
#include <stdexcept>
#include <utility>

namespace optical_link {

std::uint16_t crc16(std::span<const Byte> bytes) noexcept {
    std::uint16_t crc = 0xFFFF;
    for (const Byte byte : bytes) {
        crc ^= static_cast<std::uint16_t>(byte) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            crc = static_cast<std::uint16_t>((crc << 1) ^ ((crc & 0x8000) != 0 ? 0x1021 : 0));
        }
    }
    return crc;
}

std::vector<Byte> cobs_encode(std::span<const Byte> bytes) {
    std::vector<Byte> out(1, 0);
    out.reserve(bytes.size() + bytes.size() / 254 + 1);
    std::size_t code_position = 0;
    Byte code = 1;
    for (Byte byte : bytes) {
        if (byte == 0) {
            out[code_position] = code;
            code_position = out.size();
            out.push_back(0);
            code = 1;
        } else {
            out.push_back(byte);
            ++code;
            if (code == 0xFF) {
                out[code_position] = code;
                code_position = out.size();
                out.push_back(0);
                code = 1;
            }
        }
    }
    out[code_position] = code;
    return out;
}

std::optional<std::vector<Byte>> cobs_decode(std::span<const Byte> bytes) {
    if (bytes.empty()) return std::nullopt;
    std::vector<Byte> out;
    out.reserve(bytes.size());
    std::size_t position = 0;
    while (position < bytes.size()) {
        const Byte code = bytes[position++];
        if (code == 0 || static_cast<std::size_t>(code - 1) > bytes.size() - position) return std::nullopt;
        for (unsigned i = 1; i < code; ++i) {
            const Byte byte = bytes[position++];
            if (byte == 0) return std::nullopt;
            out.push_back(byte);
        }
        if (code != 0xFF && position < bytes.size()) out.push_back(0);
    }
    return out;
}

std::vector<Byte> encode_frame(const Frame& frame) {
    if (frame.payload.size() > kMaxFramePayload) throw std::invalid_argument("UART payload exceeds 255 bytes");
    std::vector<Byte> raw;
    raw.reserve(7 + frame.payload.size());
    raw.push_back(static_cast<Byte>(frame.command));
    for (int shift = 24; shift >= 0; shift -= 8) raw.push_back(static_cast<Byte>(frame.request_id >> shift));
    raw.insert(raw.end(), frame.payload.begin(), frame.payload.end());
    const auto crc = crc16(raw);
    raw.push_back(static_cast<Byte>(crc >> 8));
    raw.push_back(static_cast<Byte>(crc));
    auto encoded = cobs_encode(raw);
    encoded.push_back(0);
    return encoded;
}

std::vector<Frame> FrameParser::feed(std::span<const Byte> bytes) {
    std::vector<Frame> frames;
    for (Byte byte : bytes) {
        if (byte != 0) {
            if (discarding_) continue;
            if (candidate_.size() == kMaxEncodedFrameSize) {
                candidate_.clear();
                discarding_ = true;
                ++stats_.oversized_frames;
            } else {
                candidate_.push_back(byte);
            }
            continue;
        }
        if (discarding_) {
            discarding_ = false;
            continue;
        }
        if (candidate_.empty()) continue;
        auto raw = cobs_decode(candidate_);
        candidate_.clear();
        if (!raw) { ++stats_.invalid_cobs; continue; }
        if (raw->size() < 7 || raw->size() > kMaxRawFrameSize) { ++stats_.invalid_size; continue; }
        const auto body = std::span<const Byte>(*raw).first(raw->size() - 2);
        const auto received_crc = static_cast<std::uint16_t>(((*raw)[raw->size() - 2] << 8) | raw->back());
        if (crc16(body) != received_crc) { ++stats_.invalid_crc; continue; }
        Frame frame;
        frame.command = static_cast<Command>((*raw)[0]);
        for (std::size_t i = 1; i <= 4; ++i) frame.request_id = (frame.request_id << 8) | (*raw)[i];
        frame.payload.assign(raw->begin() + 5, raw->end() - 2);
        frames.push_back(std::move(frame));
        ++stats_.valid_frames;
    }
    return frames;
}

} // namespace optical_link
