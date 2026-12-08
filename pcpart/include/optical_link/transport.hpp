#pragma once

#include "optical_link/types.hpp"
#include <chrono>
#include <string>
#include <vector>

namespace optical_link {

using TransportClock = std::chrono::steady_clock;
using TransportTime = TransportClock::time_point;
inline constexpr std::size_t kDeviceSlots = 4;
inline constexpr std::size_t kRefillBatchSize = 2;

enum class OpticalState : Byte { tracking_disabled = 0, searching = 1, locked = 2, unknown = 255 };
enum class TransportEventType { rx_packet, buffer_status, pong, log, tx_submitted, link_state };
struct TransportEvent {
    TransportEventType type{};
    Codeword packet{};
    std::size_t free_slots = 0;
    std::uint32_t request_id = 0;
    std::uint64_t tx_tag = 0; // TxQueue notification, not an optical delivery ACK.
    std::string message;
    OpticalState optical_state = OpticalState::unknown;
};

struct TransportStats {
    std::uint64_t submitted_packets = 0;
    std::uint64_t received_packets = 0;
    std::uint64_t malformed_messages = 0;
    std::uint64_t transmitted_packets = 0;
    std::uint64_t simulated_drops = 0;
    std::uint64_t simulated_corruptions = 0;
    std::size_t peak_occupied_slots = 0;
};

// Single-threaded, nonblocking interface. poll() must be called frequently.
// Device command ordering: all preceding TX_PACKET commands must be processed
// before the device takes a snapshot for request_status(id). id=0 is unsolicited.
// Transport errors throw; successful submission is not an optical delivery ACK.
class ITransport {
public:
    virtual ~ITransport() = default;
    virtual void send_packet(const Codeword& packet) = 0;
    virtual void request_status(std::uint32_t request_id) = 0;
    virtual void ping(std::uint32_t request_id) = 0;
    [[nodiscard]] virtual std::vector<TransportEvent> poll(TransportTime now = TransportClock::now()) = 0;
    // Try to write queued output without waiting or consuming incoming events.
    virtual void flush_tx() {}
    [[nodiscard]] virtual bool tx_idle() const noexcept = 0;
    [[nodiscard]] virtual const TransportStats& stats() const noexcept = 0;
};

} // namespace optical_link
