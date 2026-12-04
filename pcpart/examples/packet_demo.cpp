#include "optical_link/packet.hpp"
#include <algorithm>
#include <array>
#include <iostream>
#include <numeric>
#include <random>
#include <string>

int main() {
    using namespace optical_link;
    const std::string text = "Optical link: RS(255,223) packet test";
    Packet packet{42, SessionType::data, ContentType::text, {text.begin(), text.end()}};
    const auto original = encode_packet(packet);
    std::mt19937 random(20261204);
    std::array<std::size_t, kCodewordSize> positions{};
    std::iota(positions.begin(), positions.end(), 0);
    std::uniform_int_distribution<unsigned> difference(1, 255);
    for (std::size_t errors = 10; errors <= 16; ++errors) {
        auto damaged = original;
        std::shuffle(positions.begin(), positions.end(), random);
        for (std::size_t i = 0; i < errors; ++i) damaged[positions[i]] ^= static_cast<Byte>(difference(random));
        const auto result = decode_packet(damaged);
        if (!result || *result.packet != packet || result.corrected_symbols != errors) {
            std::cerr << "Recovery failed for " << errors << " byte errors\n";
            return 1;
        }
        std::cout << "Block: " << kBlockSize << ", wire packet: " << original.size()
                  << ", damaged bytes: " << errors << ", corrected: " << result.corrected_symbols
                  << ", CRC8 and payload: OK\n";
    }
    std::cout << "Received: " << text << '\n';
}
