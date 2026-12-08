#pragma once

#include "optical_link/transport.hpp"
#include <deque>
#include <optional>

namespace optical_link {

struct TxQueueConfig {
    std::size_t max_queued_packets = 4096;
    std::chrono::milliseconds status_interval{5};
    std::chrono::milliseconds status_timeout{250};
};
struct TxQueueStats {
    std::uint64_t submitted_packets = 0;
    std::uint64_t submitted_batches = 0;
    std::uint64_t status_timeouts = 0;
    std::uint64_t ignored_statuses = 0;
    std::uint64_t empty_buffer_reports = 0; // Status replies or hints received while the PC has packets to send.
};

// Sole owner of transport.send_packet()/request_status(); do not mix direct
// sends/status requests with this queue. RX/PING/LOG continue during TX.
class TxQueue {
public:
    explicit TxQueue(ITransport& transport, TxQueueConfig config = {});
    // false if the bounded PC queue is full. Priority packets are FIFO ahead of data.
    [[nodiscard]] bool enqueue(const Codeword& packet, bool priority = false, std::uint64_t tag = 0);
    // Cancels packets still on the PC; packets already submitted to ESP remain in flight.
    [[nodiscard]] bool cancel(std::uint64_t tag);
    // Also emits tx_submitted events with the caller's tag after handoff to transport.
    [[nodiscard]] std::vector<TransportEvent> poll(TransportTime now = TransportClock::now());
    [[nodiscard]] std::size_t pending() const noexcept { return priority_.size() + data_.size(); }
    [[nodiscard]] bool drained() const noexcept;
    [[nodiscard]] OpticalState optical_state(TransportTime now) const noexcept;
    [[nodiscard]] const TxQueueStats& stats() const noexcept { return stats_; }
private:
    ITransport& transport_;
    TxQueueConfig config_;
    struct Entry { Codeword packet; std::uint64_t tag; };
    std::deque<Entry> priority_;
    std::deque<Entry> data_;
    std::optional<std::uint32_t> awaiting_status_;
    std::uint32_t next_request_id_ = 1;
    TransportTime requested_at_{};
    TransportTime next_query_at_{};
    std::optional<std::size_t> free_slots_;
    OpticalState optical_state_ = OpticalState::unknown;
    TransportTime optical_state_at_{};
    TxQueueStats stats_;
};

} // namespace optical_link
