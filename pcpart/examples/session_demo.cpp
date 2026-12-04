#include "optical_link/serial_transport.hpp"
#include "optical_link/session.hpp"
#include "optical_link/udp_transport.hpp"
#include <charconv>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <thread>

namespace {
using namespace optical_link;
namespace fs = std::filesystem;
volatile std::sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }
unsigned number(const std::string& text) {
    unsigned result = 0;
    const auto parsed = std::from_chars(text.data(), text.data() + text.size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size()) throw std::invalid_argument("Invalid integer: " + text);
    return result;
}
std::uint16_t port_number(const std::string& text) {
    const auto value = number(text);
    if (value == 0 || value > 65535) throw std::invalid_argument("Port must be 1..65535");
    return static_cast<std::uint16_t>(value);
}
double probability(const std::string& text) {
    std::size_t used = 0;
    const auto result = std::stod(text, &used);
    if (used != text.size()) throw std::invalid_argument("Invalid probability: " + text);
    return result; // UdpTransport checks finiteness and range.
}
std::vector<Byte> read_file(const fs::path& path, std::size_t limit) {
    std::ifstream stream(path, std::ios::binary | std::ios::ate);
    if (!stream) throw std::runtime_error("Cannot open input: " + path.string());
    const auto size = stream.tellg();
    if (size < 0 || static_cast<std::uint64_t>(size) > limit) throw std::runtime_error("Input exceeds message size limit: " + path.string());
    std::vector<Byte> result(static_cast<std::size_t>(size));
    stream.seekg(0);
    if (!result.empty() && !stream.read(reinterpret_cast<char*>(result.data()), static_cast<std::streamsize>(result.size()))) {
        throw std::runtime_error("Cannot read complete input: " + path.string());
    }
    return result;
}
fs::path save_verified(const fs::path& directory, const SessionEvent& message) {
    fs::create_directories(directory);
    std::string name = message.name.empty() ? (message.content == ContentType::text ? "message.txt" : "received.bin") : message.name;
    // The peer supplies metadata, never a filesystem path.
    for (auto& ch : name) {
        const auto byte = static_cast<unsigned char>(ch);
        if (byte < 32 || ch == '/' || ch == '\\' || ch == ':' || ch == '*' || ch == '?' || ch == '"' || ch == '<' || ch == '>' || ch == '|') ch = '_';
    }
    if (name == "." || name == "..") name = "received.bin";
    while (!name.empty() && (name.back() == '.' || name.back() == ' ')) name.pop_back();
    if (name.empty()) name = "received.bin";
    const auto stem = std::to_string(message.transfer_id) + "_";
    fs::path destination;
    fs::path temporary;
    for (unsigned suffix = 0;; ++suffix) {
        destination = directory / (stem + (suffix == 0 ? "" : std::to_string(suffix) + "_") + name);
        temporary = destination;
        temporary += ".part";
        if (!fs::exists(destination) && !fs::exists(temporary)) break;
    }
    try {
        std::ofstream stream(temporary, std::ios::binary);
        if (!stream) throw std::runtime_error("Cannot create received file: " + temporary.string());
        if (!message.data.empty()) stream.write(reinterpret_cast<const char*>(message.data.data()), static_cast<std::streamsize>(message.data.size()));
        stream.close();
        if (!stream) throw std::runtime_error("Cannot write received file: " + temporary.string());
        fs::rename(temporary, destination); // Publish only the fully written, verified object.
    } catch (...) {
        std::error_code ignored;
        fs::remove(temporary, ignored);
        throw;
    }
    return destination;
}
void usage() {
    std::cout << "Usage:\n"
        "  session_demo udp --bind 9000 --peer-port 9001 [options]\n"
        "  session_demo serial --port /dev/ttyUSB0 [options]\n"
        "Messages (repeatable): --text TEXT --text-file PATH --send-file PATH --send-image PATH\n"
        "Common: --duration SECONDS --expect N --out-dir PATH\n"
        "        --rto-ms N --ack-ms N --attempts N --max-bytes N --segment-fragments N\n"
        "UDP: --loss 0..1 --corrupt 0..1 --error-bytes 1..255 --seed N --interval-us N\n"
        "Default: listen 30 seconds, save verified objects in ./received, max object 64 MiB.\n"
        "Optical PING/ACK and retransmissions use the same 255-byte packet transport.\n";
}
struct Input { ContentType content; bool file; std::string value; };
} // namespace

int main(int argc, char** argv) {
    try {
        if (argc < 2 || std::string(argv[1]) == "--help") { usage(); return argc < 2 ? 1 : 0; }
        const std::string mode = argv[1];
        if (mode != "udp" && mode != "serial") throw std::invalid_argument("Transport must be udp or serial");
        UdpConfig udp;
        SessionConfig config;
        std::string device;
        fs::path output = "received";
        unsigned seconds = 30;
        std::optional<unsigned> expected;
        std::vector<Input> inputs;
        for (int i = 2; i < argc; ++i) {
            const std::string option = argv[i];
            if (option == "--help") { usage(); return 0; }
            if (++i == argc) throw std::invalid_argument("Missing value for " + option);
            const std::string value = argv[i];
            if (option == "--text") inputs.push_back({ContentType::text, false, value});
            else if (option == "--text-file") inputs.push_back({ContentType::text, true, value});
            else if (option == "--send-file") inputs.push_back({ContentType::file, true, value});
            else if (option == "--send-image") inputs.push_back({ContentType::image, true, value});
            else if (option == "--duration") seconds = number(value);
            else if (option == "--expect") expected = number(value);
            else if (option == "--out-dir") output = value;
            else if (option == "--rto-ms") config.retransmit_timeout = std::chrono::milliseconds(number(value));
            else if (option == "--ack-ms") config.ack_delay = std::chrono::milliseconds(number(value));
            else if (option == "--attempts") config.max_attempts = number(value);
            else if (option == "--max-bytes") config.max_message_bytes = config.max_queued_bytes = number(value);
            else if (option == "--segment-fragments") config.segment_fragments = number(value);
            else if (option == "--port" && mode == "serial") device = value;
            else if (option == "--bind" && mode == "udp") udp.local_port = port_number(value);
            else if (option == "--peer-port" && mode == "udp") udp.peer_port = port_number(value);
            else if (option == "--loss" && mode == "udp") udp.loss_probability = probability(value);
            else if (option == "--corrupt" && mode == "udp") udp.corruption_probability = probability(value);
            else if (option == "--error-bytes" && mode == "udp") udp.corrupted_bytes = number(value);
            else if (option == "--seed" && mode == "udp") udp.random_seed = number(value);
            else if (option == "--interval-us" && mode == "udp") udp.packet_interval = std::chrono::microseconds(number(value));
            else throw std::invalid_argument("Unknown option for " + mode + ": " + option);
        }
        if (seconds == 0 || seconds > 86400) throw std::invalid_argument("Duration must be 1..86400 seconds");
        std::unique_ptr<ITransport> transport;
        if (mode == "udp") transport = std::make_unique<UdpTransport>(udp);
        else {
            if (device.empty()) throw std::invalid_argument("Serial mode requires --port");
            transport = std::make_unique<SerialTransport>(device);
        }
        ReliableSession session(*transport, config);
        for (const auto& input : inputs) {
            const auto bytes = input.file ? read_file(input.value, config.max_message_bytes) : std::vector<Byte>(input.value.begin(), input.value.end());
            const auto name = input.file ? fs::path(input.value).filename().string() : std::string{};
            const auto id = session.send(input.content, bytes, name);
            std::cout << "QUEUED id=" << id << " bytes=" << bytes.size() << " sha256=" << hex_digest(sha256(bytes)) << '\n';
        }
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);
        std::cout << std::unitbuf;
        const auto deadline = TransportClock::now() + std::chrono::seconds(seconds);
        std::size_t received = 0;
        std::size_t failed = 0;
        while (!stopped && TransportClock::now() < deadline) {
            for (const auto& event : session.poll()) {
                switch (event.type) {
                case SessionEventType::send_started:
                    std::cout << "OPEN id=" << event.transfer_id << " bytes=" << event.total << '\n'; break;
                case SessionEventType::send_complete:
                    std::cout << "SENT id=" << event.transfer_id << " bytes=" << event.total << '\n'; break;
                case SessionEventType::message_received: {
                    const auto path = save_verified(output, event);
                    ++received;
                    std::cout << "RECEIVED id=" << event.transfer_id << " bytes=" << event.data.size()
                              << " sha256=" << hex_digest(sha256(event.data)) << " saved=" << path.string() << '\n';
                    if (event.content == ContentType::text) {
                        std::cout << "TEXT ";
                        std::cout.write(reinterpret_cast<const char*>(event.data.data()),
                                        static_cast<std::streamsize>(std::min<std::size_t>(event.data.size(), 4096)));
                        std::cout << '\n';
                    }
                    break;
                }
                case SessionEventType::send_failed: case SessionEventType::receive_failed:
                    ++failed;
                    std::cout << "FAILED id=" << event.transfer_id << " reason=" << event.error << '\n'; break;
                case SessionEventType::peer_up: std::cout << "PEER up\n"; break;
                case SessionEventType::peer_down: std::cout << "PEER timeout\n"; break;
                default: break;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        const auto& stats = session.stats();
        std::cout << "SESSION sent=" << stats.completed_sends << " received=" << received << " failures=" << failed
                  << " retransmissions=" << stats.retransmissions << " corrected_bytes=" << stats.corrected_symbols
                  << " decode_failures=" << stats.decode_failures << " drained=" << session.drained() << '\n';
        const auto& wire = transport->stats();
        std::cout << "TRANSPORT submitted=" << wire.submitted_packets << " optical_sent=" << wire.transmitted_packets
                  << " dropped=" << wire.simulated_drops << " corrupted=" << wire.simulated_corruptions << '\n';
        return failed == 0 && stats.completed_sends == inputs.size() && session.drained() && !session.receiving() &&
               (!expected || received == *expected) ? 0 : 2;
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }
}
