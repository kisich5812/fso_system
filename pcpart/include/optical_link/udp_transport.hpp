#pragma once

#include "optical_link/transport.hpp"
#include <memory>

namespace optical_link {

struct UdpConfig {
    std::uint16_t local_port = 9000; // 0 requests an ephemeral port (useful in tests).
    std::string peer_address = "127.0.0.1";
    std::uint16_t peer_port = 9001;
    double loss_probability = 0.0;
    double corruption_probability = 0.0; // Per optical packet, after RS encoding.
    std::size_t corrupted_bytes = 10;     // Distinct positions, nonzero XOR masks.
    std::uint32_t random_seed = 1;
    std::chrono::microseconds packet_interval{18672}; // (32 + 255*9 + 1 + 6) bits at 125 kbit/s.
};

// Local emulated ESP has four TX slots. Optical datagrams contain exactly 255
// bytes with no UART envelope; PING/status model the local USB controller.
class UdpTransport final : public ITransport {
public:
    explicit UdpTransport(UdpConfig config);
    ~UdpTransport() override;
    UdpTransport(const UdpTransport&) = delete;
    UdpTransport& operator=(const UdpTransport&) = delete;
    void send_packet(const Codeword& packet) override;
    void request_status(std::uint32_t request_id) override;
    void ping(std::uint32_t request_id) override;
    [[nodiscard]] std::vector<TransportEvent> poll(TransportTime now = TransportClock::now()) override;
    [[nodiscard]] bool tx_idle() const noexcept override;
    [[nodiscard]] const TransportStats& stats() const noexcept override;
    [[nodiscard]] std::uint16_t local_port() const noexcept;
    [[nodiscard]] std::size_t occupied_slots() const noexcept;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace optical_link
