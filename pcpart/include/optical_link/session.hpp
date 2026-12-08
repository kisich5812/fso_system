#pragma once

#include "optical_link/packet.hpp"
#include "optical_link/sha256.hpp"
#include "optical_link/tx_queue.hpp"
#include <memory>

namespace optical_link {

inline constexpr std::size_t kAckWindow = 16;
inline constexpr std::size_t kMaxSegmentFragments = 65534;
inline constexpr std::size_t kMaxMessageName = 118;

struct SessionConfig {
    std::size_t max_message_bytes = 64 * 1024 * 1024;
    std::size_t max_queued_bytes = 64 * 1024 * 1024;
    std::size_t max_queued_messages = 8;
    std::size_t segment_fragments = kMaxSegmentFragments;
    unsigned max_attempts = 20; // Includes the initial attempt, per packet.
    std::chrono::milliseconds retransmit_timeout{1000};
    std::chrono::milliseconds ack_delay{100};
    std::chrono::milliseconds idle_ping{5000};
    std::chrono::milliseconds peer_timeout{15000};
    std::chrono::milliseconds progress_timeout{30000};
    std::uint64_t id_seed = 0; // 0: choose a random starting ID; nonzero: reproducible tests.
    TxQueueConfig tx_queue;
};

enum class SessionEventType {
    send_started, send_progress, send_complete, send_failed,
    receive_started, receive_progress, message_received, receive_failed,
    peer_up, peer_down
};
struct SessionEvent {
    SessionEventType type{};
    std::uint64_t transfer_id = 0;
    ContentType content = ContentType::service;
    std::string name;
    std::size_t bytes = 0;
    std::size_t total = 0;
    std::string error;
    std::vector<Byte> data; // Only message_received: entire verified object, never partial data.
};
struct SessionStats {
    std::uint64_t submitted_packets = 0;
    std::uint64_t received_packets = 0;
    std::uint64_t retransmissions = 0;
    std::uint64_t corrected_symbols = 0;
    std::uint64_t decode_failures = 0;
    std::uint64_t protocol_errors = 0;
    std::uint64_t duplicate_fragments = 0;
    std::uint64_t acks_sent = 0;
    std::uint64_t acks_received = 0;
    std::uint64_t pings_sent = 0;
    std::uint64_t pongs_received = 0;
    std::uint64_t completed_sends = 0;
    std::uint64_t completed_receives = 0;
    std::uint64_t failed_sends = 0;
};

struct SessionTxStatus {
    TxQueueStats queue;
    std::size_t pending_packets = 0;
    bool waiting_for_window_ack = false; // All remaining DATA in the window has been handed to transport.
};

// One active transfer per direction; both directions progress independently.
// Owns TxQueue; do not send packets directly through the underlying transport.
class ReliableSession {
public:
    explicit ReliableSession(ITransport& transport, SessionConfig config = {});
    ~ReliableSession();
    ReliableSession(const ReliableSession&) = delete;
    ReliableSession& operator=(const ReliableSession&) = delete;
    // Copies bytes. Text is UTF-8 bytes; file/image bytes are opaque.
    // Rejects unsupported type/name/size or a full outgoing queue with an exception.
    [[nodiscard]] std::uint64_t send(ContentType content, std::span<const Byte> bytes, std::string name = {});
    [[nodiscard]] std::vector<SessionEvent> poll(TransportTime now = TransportClock::now());
    [[nodiscard]] bool sending() const noexcept;
    [[nodiscard]] bool receiving() const noexcept;
    [[nodiscard]] bool peer_alive() const noexcept;
    [[nodiscard]] bool drained() const noexcept;
    [[nodiscard]] const SessionStats& stats() const noexcept;
    [[nodiscard]] SessionTxStatus tx_status() const noexcept;
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace optical_link
