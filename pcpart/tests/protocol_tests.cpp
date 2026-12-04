#include "optical_link/packet.hpp"
#include "optical_link/crc8.hpp"
#include <algorithm>
#include <array>
#include <functional>
#include <iostream>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <tuple>

namespace {
using namespace optical_link;

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

template<class F> void require_invalid_argument(F operation) {
    try { operation(); }
    catch (const std::invalid_argument&) { return; }
    throw std::runtime_error("Expected invalid_argument");
}

void refresh_crc(Block& block) {
    block.back() = crc8(std::span<const Byte>(block).first(kBlockSize - 1));
}

// Independent field arithmetic: carryless multiplication and polynomial reduction,
// no log/exp tables or encoder/decoder helpers from the implementation.
Byte reference_mul(Byte a, Byte b) {
    unsigned product = 0;
    for (unsigned bit = 0; bit < 8; ++bit) {
        if ((b & (1U << bit)) != 0) product ^= static_cast<unsigned>(a) << bit;
    }
    for (int bit = 14; bit >= 8; --bit) {
        if ((product & (1U << bit)) != 0) product ^= 0x11DU << (bit - 8);
    }
    return static_cast<Byte>(product);
}

void check_codeword(const Block& block, const Codeword& word) {
    require(std::equal(block.begin(), block.end(), word.begin()), "Systematic data changed");
    Byte root = 1;
    for (std::size_t i = 0; i < kParitySize; ++i) {
        Byte sum = 0;
        Byte power = 1;
        // Direct power sum rather than the production Horner evaluation.
        for (std::size_t j = word.size(); j > 0; --j) {
            sum ^= reference_mul(word[j - 1], power);
            power = reference_mul(power, root);
        }
        require(sum == 0, "RS codeword fails independent root check");
        root = reference_mul(root, 2);
    }
}

void test_crc_and_layout() {
    const std::array<Byte, 9> digits{'1','2','3','4','5','6','7','8','9'};
    require(crc8(digits) == 0xF4, "CRC-8/SMBUS check vector");
    require(crc8({}) == 0, "Empty CRC");
    Packet packet{0x1234, SessionType::data, ContentType::file, {0, 0x80, 0xFF}};
    auto block = pack(packet);
    require(block[0] == 0x12 && block[1] == 0x34 && block[2] == 3 &&
            block[3] == 2 && block[4] == 3, "Header layout");
    require(block[5] == 0 && block[6] == 0x80 && block[7] == 0xFF, "Binary payload layout");
    require(std::all_of(block.begin() + 8, block.end() - 1, [](Byte b) { return b == 0; }), "Zero padding");
    const auto decoded = unpack(block);
    require(decoded && *decoded.packet == packet, "Packet unpack");

    for (std::size_t size = 0; size <= kPayloadSize; ++size) {
        packet.payload.resize(size);
        for (std::size_t i = 0; i < size; ++i) packet.payload[i] = static_cast<Byte>(i);
        packet.sequence = size % 2 == 0 ? 0 : 0xFFFF;
        const auto result = decode_packet(encode_packet(packet));
        require(result && *result.packet == packet && result.corrected_symbols == 0,
                "Payload length roundtrip " + std::to_string(size));
    }
    for (Byte session = 1; session <= 4; ++session) {
        for (Byte content = 1; content <= 4; ++content) {
            packet.session = static_cast<SessionType>(session);
            packet.content = static_cast<ContentType>(content);
            const auto result = decode_packet(encode_packet(packet));
            require(result && *result.packet == packet, "Flag roundtrip");
        }
    }
    packet.payload.resize(kPayloadSize + 1);
    require_invalid_argument([&] { (void)pack(packet); });
    packet.payload.clear();
    packet.session = static_cast<SessionType>(0xFF);
    require_invalid_argument([&] { (void)pack(packet); });
    packet.session = SessionType::data;
    packet.content = static_cast<ContentType>(0);
    require_invalid_argument([&] { (void)pack(packet); });
}

void test_rejections() {
    const auto valid = pack(Packet{});
    for (std::size_t pos = 0; pos < kBlockSize; ++pos) {
        auto changed = valid;
        changed[pos] ^= 1;
        const auto result = unpack(changed);
        require(!result && result.error == PacketError::crc_mismatch, "CRC must cover header, padding and payload");
    }
    for (const auto& [pos, value, error] : std::array{
             std::tuple{2U, Byte{218}, PacketError::invalid_payload_length},
             std::tuple{3U, Byte{0}, PacketError::invalid_session_type},
             std::tuple{4U, Byte{0xFF}, PacketError::invalid_content_type},
             std::tuple{5U, Byte{1}, PacketError::invalid_padding}}) {
        auto block = valid;
        block[pos] = value;
        refresh_crc(block);
        const auto result = unpack(block);
        require(!result && result.error == error, "Reject malformed block with valid CRC");
    }
    auto invalid_crc = valid;
    invalid_crc.back() ^= 1;
    const auto invalid_packet = decode_packet(ReedSolomon::encode(invalid_crc));
    require(!invalid_packet && invalid_packet.error == PacketError::crc_mismatch,
            "RS-valid packet must still pass CRC");
    std::array<Byte, 512> bytes{};
    for (std::size_t size = 0; size <= bytes.size(); ++size) {
        const auto input = std::span<const Byte>(bytes).first(size);
        if (size != kBlockSize) require(unpack(input).error == PacketError::invalid_size, "Block size check");
        if (size != kCodewordSize) {
            require(ReedSolomon::decode(input).error == RsError::invalid_size, "RS size check");
            require(decode_packet(input).error == PacketError::invalid_size, "Wire size check");
        }
    }
    auto too_many = encode_packet(Packet{});
    for (std::size_t i = 0; i < 17; ++i) too_many[i] ^= static_cast<Byte>(i + 1);
    const auto rejected = decode_packet(too_many);
    require(!rejected && rejected.error == PacketError::rs_uncorrectable,
            "This fixed 17-error case must be rejected");
}

void test_rs_patterns() {
    Block block{};
    require(ReedSolomon::encode(block) == Codeword{}, "Zero codeword");
    for (std::size_t i = 0; i < block.size(); ++i) block[i] = static_cast<Byte>(i);
    const auto encoded = ReedSolomon::encode(block);
    check_codeword(block, encoded);
    auto check = [&](const Codeword& damaged, std::size_t count) {
        const auto result = ReedSolomon::decode(damaged);
        require(result && *result.block == block && result.corrected_symbols == count, "RS pattern recovery");
    };
    for (std::size_t pos = 0; pos < encoded.size(); ++pos) {
        for (const Byte mask : {Byte{1}, Byte{0x80}, Byte{0xFF}}) {
            auto damaged = encoded;
            damaged[pos] ^= mask;
            check(damaged, 1);
        }
    }
    // All 16-byte bursts, including data/parity boundary and last parity byte.
    for (std::size_t start = 0; start + 16 <= encoded.size(); ++start) {
        auto damaged = encoded;
        for (std::size_t i = 0; i < 16; ++i) damaged[start + i] ^= 0xFF;
        check(damaged, 16);
    }
    auto zero_first_syndrome = encoded;
    zero_first_syndrome.front() ^= 0xA5;
    zero_first_syndrome.back() ^= 0xA5;
    check(zero_first_syndrome, 2);
    block.fill(0xFF);
    check_codeword(block, ReedSolomon::encode(block));
}

void test_random_errors() {
    std::mt19937 random(0x255223);
    std::uniform_int_distribution<unsigned> byte(0, 255);
    std::uniform_int_distribution<unsigned> difference(1, 255);
    std::uniform_int_distribution<std::size_t> length(0, kPayloadSize);
    std::array<std::size_t, kCodewordSize> positions{};
    std::iota(positions.begin(), positions.end(), 0);
    std::size_t cases = 0;
    for (std::size_t errors = 0; errors <= 16; ++errors) {
        for (std::size_t trial = 0; trial < 100; ++trial) {
            Packet packet;
            packet.sequence = static_cast<std::uint16_t>(random());
            packet.session = static_cast<SessionType>(1 + trial % 4);
            packet.content = static_cast<ContentType>(1 + (trial / 4) % 4);
            packet.payload.resize(length(random));
            for (auto& value : packet.payload) value = static_cast<Byte>(byte(random));
            const auto original = encode_packet(packet);
            if (trial == 0) check_codeword(pack(packet), original);
            auto damaged = original;
            std::shuffle(positions.begin(), positions.end(), random);
            for (std::size_t i = 0; i < errors; ++i) damaged[positions[i]] ^= static_cast<Byte>(difference(random));
            const auto snapshot = damaged;
            const auto result = decode_packet(damaged);
            require(result && *result.packet == packet && result.corrected_symbols == errors,
                    "Random recovery: errors=" + std::to_string(errors) + ", trial=" + std::to_string(trial));
            require(damaged == snapshot, "Decode must not mutate input");
            ++cases;
        }
    }
    // Exercise decoder rejection paths on arbitrary full-sized input as well.
    for (std::size_t trial = 0; trial < 200; ++trial) {
        Codeword noise{};
        for (auto& value : noise) value = static_cast<Byte>(byte(random));
        const auto result = ReedSolomon::decode(noise);
        if (result) {
            const auto candidate = ReedSolomon::encode(*result.block);
            const auto distance = std::inner_product(noise.begin(), noise.end(), candidate.begin(),
                                                     std::size_t{0}, std::plus<>{}, std::not_equal_to<>{});
            require(distance <= 16 && distance == result.corrected_symbols, "Accepted RS candidate distance");
        } else {
            require(result.error == RsError::uncorrectable, "Noise error classification");
        }
    }
    std::cout << cases << " deterministic random roundtrips (0..16 byte errors): OK\n";
}

} // namespace

int main() {
    try {
        test_crc_and_layout();
        test_rejections();
        test_rs_patterns();
        test_random_errors();
        std::cout << "All protocol tests passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
