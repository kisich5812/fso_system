#pragma once

#include "optical_link/packet.hpp"
#include "optical_link/tx_queue.hpp"
#include <memory>

namespace optical_link {

struct HardwareCheckConfig {
    std::chrono::milliseconds duration{5000};
    std::chrono::milliseconds query_interval{250};
    std::chrono::milliseconds start_delay{0}; // Keep RX/UART polling active before raw optical TX.
    std::uint16_t send_packets = 0;
    std::uint16_t expect_packets = 0;
    std::uint64_t run_id = 1;
    Byte local_node = 1;
    Byte peer_node = 2;
    bool require_logs = false;
    bool require_full_buffer = false;
};

struct HardwareCheckReport {
    bool finished = false;
    bool passed = false;
    bool uart_pong = false;
    bool buffer_status = false;
    bool optical_rx_checked = false;
    std::uint64_t status_samples = 0;
    unsigned observed_free_mask = 0; // Bit n: the device reported n free slots.
    std::uint64_t logs = 0;
    std::uint64_t tx_submitted = 0;
    std::uint64_t rx_unique = 0;
    std::uint64_t rx_duplicates = 0;
    std::uint64_t rx_rejected = 0;
    std::uint64_t rx_ignored = 0;
    std::uint64_t corrected_symbols = 0;
    bool tx_drained = false;
    std::vector<std::string> failures;
};

// Deterministic 217-byte diagnostic payload, independent of the session protocol.
// Both stations must use the same run_id and reciprocal node/count settings.
[[nodiscard]] Packet make_hardware_test_packet(std::uint64_t run_id, Byte source, Byte destination,
                                               std::uint16_t sequence, std::uint16_t total);

// Works with SerialTransport in production, injected ITransport only in tests.
// Sends no optical packets until correlated UART PONG + BUFFER_STATUS are received.
// No optical ACK/retry: this probe measures the raw optical path and buffer handling.
class HardwareCheck {
public:
    explicit HardwareCheck(ITransport& transport, HardwareCheckConfig config = {});
    ~HardwareCheck();
    HardwareCheck(const HardwareCheck&) = delete;
    HardwareCheck& operator=(const HardwareCheck&) = delete;
    void poll(TransportTime now = TransportClock::now());
    [[nodiscard]] const HardwareCheckReport& report() const noexcept;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace optical_link
