#include "optical_link/hardware_check.hpp"
#include <algorithm>
#include <deque>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace {
using namespace optical_link;
using namespace std::chrono_literals;
void require(bool value, const std::string& message) { if (!value) throw std::runtime_error(message); }

// Test double only. These tests validate the checker, not real ESP hardware.
class FakeEsp final : public ITransport {
public:
    HardwareCheckConfig config;
    bool pong = true;
    bool status_response = true;
    bool wrong_ids = false;
    bool echo_tx = false;
    bool emit_log = true;
    bool duplicate_rx = false;
    bool foreign_run = false;
    std::size_t rx_errors = 0;
    int skip_sequence = -1;
    std::size_t submitted = 0;
    explicit FakeEsp(HardwareCheckConfig value) : config(value) {}
    void send_packet(const Codeword& packet) override {
        require(slots.size() < 4, "Diagnostic overfilled device slots");
        const auto start = slots.empty() ? now : std::max(now, slots.back().second);
        slots.push_back({packet, start + 10ms});
        ++submitted;
    }
    void request_status(std::uint32_t id) override {
        if (!status_response) return;
        TransportEvent event;
        event.type = TransportEventType::buffer_status;
        event.request_id = wrong_ids ? id + 100 : id;
        event.free_slots = 4 - slots.size();
        events.push_back(event);
    }
    void ping(std::uint32_t id) override {
        if (!pong) return;
        TransportEvent event;
        event.type = TransportEventType::pong;
        event.request_id = wrong_ids ? id + 100 : id;
        events.push_back(event);
    }
    void rx(Codeword word) {
        for (std::size_t i = 0; i < rx_errors; ++i) word[i] ^= static_cast<Byte>(i + 1);
        TransportEvent event;
        event.type = TransportEventType::rx_packet;
        event.packet = word;
        events.push_back(event);
    }
    std::vector<TransportEvent> poll(TransportTime time = TransportClock::now()) override {
        now = time;
        if (!initialized) {
            initialized = true;
            if (emit_log) {
                TransportEvent log;
                log.type = TransportEventType::log;
                log.message = "test double ready";
                events.push_back(log);
            }
        }
        if (!incoming_emitted && now >= TransportTime{} + 15ms && !echo_tx) {
            incoming_emitted = true;
            for (std::uint16_t i = 0; i < config.expect_packets; ++i) {
                if (i == skip_sequence) continue;
                const auto packet = make_hardware_test_packet(config.run_id, config.peer_node, config.local_node, i, config.expect_packets);
                rx(encode_packet(packet));
                if (duplicate_rx && i == 0) rx(encode_packet(packet));
            }
            if (foreign_run) rx(encode_packet(make_hardware_test_packet(config.run_id + 1, 2, 1, 0, config.expect_packets)));
        }
        while (!slots.empty() && slots.front().second <= now) {
            if (echo_tx) rx(slots.front().first);
            slots.pop_front();
        }
        auto result = std::move(events);
        events.clear();
        return result;
    }
    bool tx_idle() const noexcept override { return slots.empty(); }
    const TransportStats& stats() const noexcept override { return counters; }
private:
    bool initialized = false;
    bool incoming_emitted = false;
    TransportTime now{};
    std::deque<std::pair<Codeword, TransportTime>> slots;
    std::vector<TransportEvent> events;
    TransportStats counters;
};

HardwareCheckConfig config() {
    HardwareCheckConfig result;
    result.duration = 300ms;
    result.query_interval = 20ms;
    result.send_packets = result.expect_packets = 12;
    result.run_id = 123456789;
    result.require_full_buffer = true;
    result.require_logs = true;
    return result;
}
HardwareCheckReport run(FakeEsp& esp, const HardwareCheckConfig& settings) {
    HardwareCheck checker(esp, settings);
    for (int i = 0; i <= 400 && !checker.report().finished; ++i) checker.poll(TransportTime{} + std::chrono::milliseconds(i));
    require(checker.report().finished, "Hardware diagnostic must terminate");
    const auto before = esp.submitted;
    checker.poll(TransportTime{} + 1h);
    require(esp.submitted == before, "Finished check must be inert");
    return checker.report();
}

void test_gating() {
    const auto settings = config();
    for (unsigned mode = 0; mode < 3; ++mode) {
        FakeEsp esp(settings);
        if (mode == 0) esp.pong = false;
        if (mode == 1) esp.status_response = false;
        if (mode == 2) esp.wrong_ids = true;
        const auto report = run(esp, settings);
        require(!report.passed && esp.submitted == 0, "No optical TX without correlated UART PONG and status");
    }
}
void test_results() {
    const auto settings = config();
    {
        FakeEsp esp(settings);
        esp.rx_errors = 16;
        esp.foreign_run = true;
        const auto report = run(esp, settings);
        require(report.passed && report.tx_submitted == 12 && report.rx_unique == 12 && report.rx_ignored == 1 &&
                report.corrected_symbols == 13 * 16 && report.logs == 1 && (report.observed_free_mask & 0x11U) == 0x11U,
                "Successful test verifies payloads, RS correction, logs and observed buffer occupancy");
    }
    for (unsigned mode = 0; mode < 4; ++mode) {
        FakeEsp esp(settings);
        if (mode == 0) esp.echo_tx = true;
        if (mode == 1) esp.skip_sequence = 7;
        if (mode == 2) esp.duplicate_rx = true;
        if (mode == 3) esp.rx_errors = 24;
        const auto report = run(esp, settings);
        require(!report.passed, "Echo/loss/duplicate/corruption must not produce a pass");
        if (mode == 0) require(report.rx_unique == 0 && report.rx_rejected == 12, "Own TX echo is not the remote optical station");
        if (mode == 1) require(report.rx_unique == 11, "Missing packet detected");
        if (mode == 2) require(report.rx_duplicates == 1, "Duplicate packet detected");
        if (mode == 3) require(report.rx_rejected == 12, "Uncorrectable RS packets detected");
    }
    {
        FakeEsp esp(settings);
        esp.emit_log = false;
        require(!run(esp, settings).passed, "Required LOG must actually be observed");
    }
}
void test_uart_only() {
    auto settings = config();
    settings.send_packets = settings.expect_packets = 0;
    settings.require_full_buffer = false;
    FakeEsp esp(settings);
    const auto report = run(esp, settings);
    require(report.passed && !report.optical_rx_checked && esp.submitted == 0, "UART-only pass does not claim optical validation");
    const auto packet = make_hardware_test_packet(0x0102030405060708ULL, 1, 2, 65534, 65535);
    require(packet.payload.size() == 217 && packet.payload[5] == 1 && packet.payload[12] == 8 &&
            packet.sequence == 65534 && *decode_packet(encode_packet(packet)).packet == packet, "Diagnostic payload wire boundaries");
}
void test_start_delay() {
    auto settings = config();
    settings.start_delay = 100ms;
    settings.expect_packets = 0;
    FakeEsp esp(settings);
    HardwareCheck checker(esp, settings);
    for (int i = 0; i < 100; ++i) checker.poll(TransportTime{} + std::chrono::milliseconds(i));
    require(esp.submitted == 0 && checker.report().uart_pong, "UART/RX stay active while optical TX waits");
    for (int i = 100; i <= 300; ++i) checker.poll(TransportTime{} + std::chrono::milliseconds(i));
    require(checker.report().passed && esp.submitted == 12, "Delayed optical TX completes within the deadline");
}
} // namespace

int main() {
    try {
        test_gating();
        test_results();
        test_uart_only();
        test_start_delay();
        std::cout << "Hardware checker tests passed using test doubles; real hardware NOT validated\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
