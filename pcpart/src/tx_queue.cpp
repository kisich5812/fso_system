#include "optical_link/tx_queue.hpp"
#include <algorithm>
#include <stdexcept>
#include <utility>

namespace optical_link {

TxQueue::TxQueue(ITransport& transport, TxQueueConfig config) : transport_(transport), config_(config) {
    if (config.max_queued_packets == 0 || config.status_interval.count() <= 0 || config.status_timeout.count() <= 0) {
        throw std::invalid_argument("Invalid TX queue configuration");
    }
}
bool TxQueue::enqueue(const Codeword& packet, bool priority, std::uint64_t tag) {
    if (pending() >= config_.max_queued_packets) return false;
    (priority ? priority_ : data_).push_back({packet, tag});
    return true;
}

bool TxQueue::cancel(std::uint64_t tag) {
    if (tag == 0) return false;
    const auto matches = [tag](const Entry& entry) { return entry.tag == tag; };
    const auto removed = std::erase_if(priority_, matches) + std::erase_if(data_, matches);
    return removed != 0;
}

std::vector<TransportEvent> TxQueue::poll(TransportTime now) {
    auto events = transport_.poll(now);
    for (const auto& event : events) {
        if (event.type == TransportEventType::link_state) {
            if (event.optical_state != optical_state_) {
                free_slots_.reset();
                next_query_at_ = now;
            }
            optical_state_ = event.optical_state;
            optical_state_at_ = now;
            continue;
        }
        if (event.type != TransportEventType::buffer_status) continue;
        const bool matches_query = awaiting_status_ && event.request_id == *awaiting_status_;
        if ((matches_query || event.request_id == 0) && event.free_slots == kDeviceSlots &&
            pending() != 0 && optical_state_ != OpticalState::searching) {
            ++stats_.empty_buffer_reports;
        }
        if (!matches_query || event.free_slots > kDeviceSlots) {
            ++stats_.ignored_statuses;
            // Notifications are hints only, never credits. Request a fresh barrier snapshot.
            if (event.request_id == 0 && event.free_slots >= kRefillBatchSize) next_query_at_ = now;
            continue;
        }
        awaiting_status_.reset();
        free_slots_ = event.free_slots;
        next_query_at_ = now + (optical_state_ == OpticalState::searching
            ? std::chrono::milliseconds(100) : config_.status_interval);
    }
    if (awaiting_status_ && now - requested_at_ >= config_.status_timeout) {
        awaiting_status_.reset();
        free_slots_.reset();
        ++stats_.status_timeouts;
        next_query_at_ = now;
    }
    const bool searching = optical_state_ == OpticalState::searching;
    if (!searching && !awaiting_status_ && free_slots_ && *free_slots_ >= kRefillBatchSize && pending() != 0) {
        const auto count = std::min(kRefillBatchSize, pending());
        // Invalidate the snapshot before touching TX; every batch needs a new one.
        free_slots_.reset();
        for (std::size_t i = 0; i < count; ++i) {
            auto& queue = priority_.empty() ? data_ : priority_;
            transport_.send_packet(queue.front().packet);
            TransportEvent submitted;
            submitted.type = TransportEventType::tx_submitted;
            submitted.tx_tag = queue.front().tag;
            events.push_back(std::move(submitted));
            queue.pop_front();
            ++stats_.submitted_packets;
        }
        ++stats_.submitted_batches;
        next_query_at_ = now;
    }
    const bool need_status = searching || pending() != 0 || !free_slots_ || *free_slots_ != kDeviceSlots;
    if (need_status && !awaiting_status_ && now >= next_query_at_) {
        const auto id = next_request_id_;
        transport_.request_status(id); // Serialized after every previously submitted TX frame.
        awaiting_status_ = id;
        requested_at_ = now;
        if (++next_request_id_ == 0) ++next_request_id_;
        // Send the query and any preceding refill in this tick, in UART order.
        transport_.flush_tx();
    }
    return events;
}

OpticalState TxQueue::optical_state(TransportTime now) const noexcept {
    return now - optical_state_at_ < std::chrono::seconds(3) ? optical_state_ : OpticalState::unknown;
}

bool TxQueue::drained() const noexcept {
    return pending() == 0 && !awaiting_status_ && free_slots_ &&
           *free_slots_ == kDeviceSlots && transport_.tx_idle();
}

} // namespace optical_link
