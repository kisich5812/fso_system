#include "optical_link/packet.hpp"
#include "optical_link/serial_transport.hpp"
#include "optical_link/tx_queue.hpp"
#include "optical_link/udp_transport.hpp"
#include <charconv>
#include <chrono>
#include <csignal>
#include <iostream>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

namespace {
using namespace optical_link;
volatile std::sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }

unsigned number(const std::string& value) {
    unsigned result = 0;
    const auto parsed = std::from_chars(value.data(), value.data() + value.size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size()) {
        throw std::invalid_argument("Invalid integer: " + value);
    }
    return result;
}
std::uint16_t port_number(const std::string& value) {
    const auto result = number(value);
    if (result == 0 || result > 65535) throw std::invalid_argument("Port must be 1..65535");
    return static_cast<std::uint16_t>(result);
}
double rate(const std::string& value) {
    std::size_t used = 0;
    const auto result = std::stod(value, &used);
    if (used != value.size()) throw std::invalid_argument("Invalid probability: " + value);
    return result;
}
void usage() {
    std::cout << "Usage:\n"
        "  transport_demo udp --bind 9000 --peer-port 9001 [options]\n"
        "  transport_demo serial --port /dev/ttyUSB0 [options]\n"
        "Common: --send-count N --text TEXT --duration SECONDS --expect N\n"
        "UDP: --loss 0..1 --corrupt 0..1 --error-bytes 1..255 --seed N\n"
        "     --interval-us N (default 16576)\n"
        "Each message is a separate packet, up to 217 payload bytes.\n"
        "No fragmentation, optical ACKs or retransmissions at stage 2.\n";
}
} // namespace

int main(int argc, char** argv) {
    try {
        if (argc < 2 || std::string(argv[1]) == "--help") { usage(); return argc < 2 ? 1 : 0; }
        const std::string mode = argv[1];
        if (mode != "udp" && mode != "serial") throw std::invalid_argument("Transport must be udp or serial");
        UdpConfig udp;
        std::string device;
        std::string text = "Optical link stage 2";
        unsigned count = 0;
        unsigned seconds = 10;
        std::optional<unsigned> expected;
        for (int i = 2; i < argc; ++i) {
            const std::string option = argv[i];
            if (option == "--help") { usage(); return 0; }
            if (++i == argc) throw std::invalid_argument("Missing value for " + option);
            const std::string value = argv[i];
            if (option == "--send-count") count = number(value);
            else if (option == "--text") text = value;
            else if (option == "--duration") seconds = number(value);
            else if (option == "--expect") expected = number(value);
            else if (option == "--port" && mode == "serial") device = value;
            else if (option == "--bind" && mode == "udp") udp.local_port = port_number(value);
            else if (option == "--peer-port" && mode == "udp") udp.peer_port = port_number(value);
            else if (option == "--loss" && mode == "udp") udp.loss_probability = rate(value);
            else if (option == "--corrupt" && mode == "udp") udp.corruption_probability = rate(value);
            else if (option == "--error-bytes" && mode == "udp") udp.corrupted_bytes = number(value);
            else if (option == "--seed" && mode == "udp") udp.random_seed = number(value);
            else if (option == "--interval-us" && mode == "udp") udp.packet_interval = std::chrono::microseconds(number(value));
            else throw std::invalid_argument("Unknown option for " + mode + ": " + option);
        }
        if (count > 65536 || text.size() > kPayloadSize || seconds == 0 || seconds > 86400) {
            throw std::invalid_argument("send-count <= 65536, text <= 217 bytes, duration 1..86400 seconds required");
        }
        std::unique_ptr<ITransport> transport;
        if (mode == "udp") {
            transport = std::make_unique<UdpTransport>(udp);
            std::cout << "UDP 127.0.0.1:" << udp.local_port << " -> 127.0.0.1:" << udp.peer_port << '\n';
        } else {
            if (device.empty()) throw std::invalid_argument("Serial mode requires --port");
            transport = std::make_unique<SerialTransport>(device);
            std::cout << "Serial " << device << ": 921600 8N1, no flow control\n";
        }
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);
        TxQueue queue(*transport);
        transport->ping(1); // This probes the local controller, not the remote optical station.
        const auto deadline = TransportClock::now() + std::chrono::seconds(seconds);
        unsigned enqueued = 0;
        std::size_t received = 0;
        std::size_t rejected = 0;
        std::size_t corrections = 0;
        std::cout << std::unitbuf;
        while (!stopped && TransportClock::now() < deadline) {
            while (enqueued < count) {
                Packet packet{static_cast<std::uint16_t>(enqueued), SessionType::data,
                              ContentType::text, {text.begin(), text.end()}};
                if (!queue.enqueue(encode_packet(packet))) break;
                ++enqueued;
            }
            for (const auto& event : queue.poll()) {
                if (event.type == TransportEventType::pong) {
                    std::cout << "Local controller PONG id=" << event.request_id << '\n';
                } else if (event.type == TransportEventType::rx_packet) {
                    const auto result = decode_packet(event.packet);
                    if (!result) {
                        ++rejected;
                        std::cout << "RX rejected, error=" << static_cast<int>(result.error) << '\n';
                        continue;
                    }
                    ++received;
                    corrections += result.corrected_symbols;
                    std::cout << "RX seq=" << result.packet->sequence << " corrected=" << result.corrected_symbols
                              << " bytes=" << result.packet->payload.size() << " text="
                              << std::string(result.packet->payload.begin(), result.packet->payload.end()) << '\n';
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        const auto& stats = transport->stats();
        std::cout << "TX submitted=" << queue.stats().submitted_packets << " batches=" << queue.stats().submitted_batches
                  << " pending=" << queue.pending() << " drained=" << queue.drained()
                  << " status_timeouts=" << queue.stats().status_timeouts << '\n'
                  << "RX accepted=" << received << " rejected=" << rejected << " corrected_bytes=" << corrections << '\n';
        if (mode == "udp") {
            std::cout << "Emulator sent=" << stats.transmitted_packets << " dropped=" << stats.simulated_drops
                      << " corrupted=" << stats.simulated_corruptions << " peak_slots=" << stats.peak_occupied_slots << '\n';
        }
        return (queue.drained() && enqueued == count && (!expected || received == *expected)) ? 0 : 2;
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }
}
