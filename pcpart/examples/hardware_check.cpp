#include "optical_link/hardware_check.hpp"
#include "optical_link/serial_transport.hpp"
#include <charconv>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string_view>
#include <thread>

namespace {
using namespace optical_link;
namespace fs = std::filesystem;
std::uint64_t number(const std::string& value) {
    std::uint64_t result = 0;
    const auto parsed = std::from_chars(value.data(), value.data() + value.size(), result);
    if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size()) throw std::invalid_argument("Invalid unsigned decimal: " + value);
    return result;
}
std::string field(const fs::path& path) {
    std::ifstream stream(path);
    std::string value;
    std::getline(stream, value);
    return value;
}
bool list_ports() {
#ifdef __linux__
    bool found = false;
    std::error_code error;
    for (const auto& entry : fs::directory_iterator("/sys/class/tty", error)) {
        const auto name = entry.path().filename().string();
        if (!name.starts_with("ttyUSB") && !name.starts_with("ttyACM")) continue;
        const auto port = fs::path("/dev") / name;
        auto parent = fs::canonical(entry.path() / "device", error);
        if (error) { error.clear(); continue; }
        while (!parent.empty() && parent != parent.root_path()) {
            const auto vendor = field(parent / "idVendor");
            const auto product = field(parent / "idProduct");
            if (!vendor.empty() && !product.empty()) {
                std::cout << port.string() << " VID:PID=" << vendor << ':' << product
                          << " CH343=" << (vendor == "1a86" && product == "55d3" ? "yes" : "no")
                          << " product=" << field(parent / "product") << " serial=" << field(parent / "serial") << '\n';
                found = true;
                break;
            }
            parent = parent.parent_path();
        }
    }
    if (!found) std::cout << "No USB serial ports visible. CH343 1a86:55d3 not found.\n";
    return found;
#else
    std::cout << "Automatic USB inventory is available on Linux; specify --port COMx on Windows.\n";
    return false;
#endif
}
std::string json_string(std::string_view text) {
    constexpr char hex[] = "0123456789abcdef";
    std::string result = "\"";
    for (unsigned char ch : text) {
        if (ch == '"' || ch == '\\') { result.push_back('\\'); result.push_back(static_cast<char>(ch)); }
        else if (ch < 32) { result += "\\u00"; result.push_back(hex[ch >> 4]); result.push_back(hex[ch & 15]); }
        else result.push_back(static_cast<char>(ch));
    }
    return result + '"';
}
void report(std::ostream& stream, const std::string& device, const HardwareCheckConfig& config,
            const HardwareCheckReport& result, const ParserStats& parser, const std::string& error = {}) {
    stream << std::boolalpha << "{\n  \"device\": " << json_string(device)
           << ",\n  \"source\": \"serial\",\n  \"baud\": 921600,\n  \"run_id\": " << json_string(std::to_string(config.run_id))
           << ",\n  \"node\": " << unsigned(config.local_node) << ",\n  \"peer_node\": " << unsigned(config.peer_node)
           << ",\n  \"finished\": " << result.finished << ",\n  \"passed\": " << (result.passed && error.empty())
           << ",\n  \"uart_pong\": " << result.uart_pong << ",\n  \"buffer_status\": " << result.buffer_status
           << ",\n  \"status_samples\": " << result.status_samples << ",\n  \"observed_free_mask\": " << result.observed_free_mask
           << ",\n  \"log_frames\": " << result.logs << ",\n  \"tx_requested\": " << config.send_packets
           << ",\n  \"tx_submitted\": " << result.tx_submitted << ",\n  \"tx_drained\": " << result.tx_drained
           << ",\n  \"rx_expected\": " << config.expect_packets << ",\n  \"rx_unique\": " << result.rx_unique
           << ",\n  \"rx_duplicates\": " << result.rx_duplicates << ",\n  \"rx_rejected\": " << result.rx_rejected
           << ",\n  \"rx_ignored\": " << result.rx_ignored << ",\n  \"rs_corrected_bytes\": " << result.corrected_symbols
           << ",\n  \"optical_rx_checked\": " << result.optical_rx_checked
           << ",\n  \"uart_crc_failures\": " << parser.invalid_crc << ",\n  \"uart_cobs_failures\": " << parser.invalid_cobs
           << ",\n  \"uart_size_failures\": " << parser.invalid_size << ",\n  \"uart_oversized_frames\": " << parser.oversized_frames
           << ",\n  \"uart_valid_frames\": " << parser.valid_frames
           << ",\n  \"error\": " << json_string(error) << ",\n  \"failures\": [";
    for (std::size_t i = 0; i < result.failures.size(); ++i) {
        if (i != 0) stream << ", ";
        stream << json_string(result.failures[i]);
    }
    stream << "]\n}\n";
}
void usage() {
    std::cout << "Usage:\n  hardware_check --list\n  hardware_check --port DEVICE [options]\n"
        "Options: --duration SECONDS --start-delay SECONDS --report FILE --require-logs --require-full-buffer\n"
        "Optical test: --send N --expect N --run-id N --node 1 --peer-node 2\n"
        "Default: UART-only check for 5 seconds, no optical TX.\n"
        "Both optical endpoints must run this tool with reciprocal node settings.\n";
}
} // namespace

int main(int argc, char** argv) {
    std::string device;
    std::string report_path;
    HardwareCheckConfig config;
    HardwareCheckReport result;
    ParserStats parser;
    try {
        bool inventory = false;
        for (int i = 1; i < argc; ++i) {
            const std::string option = argv[i];
            if (option == "--help") { usage(); return 0; }
            if (option == "--list") { inventory = true; continue; }
            if (option == "--require-logs") { config.require_logs = true; continue; }
            if (option == "--require-full-buffer") { config.require_full_buffer = true; continue; }
            if (++i == argc) throw std::invalid_argument("Missing value for " + option);
            const std::string value = argv[i];
            if (option == "--port") device = value;
            else if (option == "--report") report_path = value;
            else if (option == "--duration") {
                const auto seconds = number(value);
                if (seconds == 0 || seconds > 3600) throw std::invalid_argument("Duration must be 1..3600 seconds");
                config.duration = std::chrono::milliseconds(seconds * 1000);
            } else if (option == "--start-delay") {
                const auto seconds = number(value);
                if (seconds > 3600) throw std::invalid_argument("Start delay must be 0..3600 seconds");
                config.start_delay = std::chrono::milliseconds(seconds * 1000);
            } else if (option == "--send" || option == "--expect") {
                const auto count = number(value);
                if (count > 65535) throw std::invalid_argument("Packet count must be 0..65535");
                (option == "--send" ? config.send_packets : config.expect_packets) = static_cast<std::uint16_t>(count);
            } else if (option == "--run-id") config.run_id = number(value);
            else if (option == "--node" || option == "--peer-node") {
                const auto node = number(value);
                if (node > 255) throw std::invalid_argument("Node must be 0..255");
                (option == "--node" ? config.local_node : config.peer_node) = static_cast<Byte>(node);
            } else throw std::invalid_argument("Unknown option: " + option);
        }
        if (inventory) return list_ports() ? 0 : 2;
        if (device.empty()) { usage(); throw std::invalid_argument("A real serial --port is required"); }
        // Validate before opening or configuring the real device.
        if (config.run_id == 0 || config.local_node == config.peer_node) throw std::invalid_argument("Nonzero run-id and distinct nodes required");
        if (config.send_packets != 0 && config.start_delay >= config.duration) throw std::invalid_argument("Start delay must be shorter than duration");
        SerialTransport transport(device);
        HardwareCheck check(transport, config);
        while (!check.report().finished) {
            check.poll();
            result = check.report();
            parser = transport.parser_stats();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        result = check.report();
        parser = transport.parser_stats();
        report(std::cout, device, config, result, parser);
        if (!report_path.empty()) {
            std::ofstream file(report_path);
            report(file, device, config, result, parser);
            file.close();
            if (!file) throw std::runtime_error("Cannot write report: " + report_path);
        }
        return result.passed ? 0 : 2;
    } catch (const std::exception& error) {
        report(std::cerr, device, config, result, parser, error.what());
        if (!report_path.empty()) {
            std::ofstream file(report_path);
            report(file, device, config, result, parser, error.what());
            if (!file) std::cerr << "Cannot write diagnostic report: " << report_path << '\n';
        }
        return 1;
    }
}
