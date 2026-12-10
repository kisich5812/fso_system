#include "optical_link/session.hpp"
#include <algorithm>
#include <deque>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace optical_link {
namespace {
constexpr Byte version = 1;
constexpr std::size_t kMaxInFlight = 128;   // 8 окон по 16 пакетов (~2.1 с конвейера на 125 кбит/с)
constexpr std::size_t kMaxQueuedData = 6;   // Запас в TxQueue: буфер ESP не пустеет, а повторы уходят сразу

enum class Kind : Byte { open = 1, ack = 2, close = 3, ping = 4, pong = 5, abort = 6 };
enum class AckKind : Byte { open = 0, data = 1, close = 2 };
enum class AbortReason : Byte { timeout = 1, invalid = 2, busy = 3, integrity = 4, size_limit = 5 };

void put(std::vector<Byte>& bytes, std::uint64_t value, unsigned count) {
    for (unsigned i = count; i > 0; --i) bytes.push_back(static_cast<Byte>(value >> (8 * (i - 1))));
}
struct Reader {
    std::span<const Byte> input;
    std::size_t position = 0;
    bool valid = true;
    std::span<const Byte> bytes(std::size_t count) {
        if (count > input.size() - position) { valid = false; return {}; }
        const auto result = input.subspan(position, count);
        position += count;
        return result;
    }
    std::uint64_t number(unsigned count) {
        std::uint64_t value = 0;
        for (Byte byte : bytes(count)) value = (value << 8) | byte;
        return value;
    }
    bool done() const { return valid && position == input.size(); }
};
std::vector<Byte> prefix(Kind kind, std::uint64_t id, std::uint32_t segment) {
    std::vector<Byte> result{version, static_cast<Byte>(kind)};
    put(result, id, 8);
    put(result, segment, 4);
    return result;
}
std::uint16_t sequence(std::uint16_t base, std::size_t delta) {
    return static_cast<std::uint16_t>(base + delta);
}
bool user_content(ContentType content) {
    return content == ContentType::text || content == ContentType::image || content == ContentType::file;
}
std::size_t fragments(std::size_t size) { return size / kPayloadSize + (size % kPayloadSize != 0); }
using ControlKey = std::tuple<Kind, std::uint64_t, std::uint32_t, AckKind, std::size_t>;

struct Metadata {
    std::uint64_t id = 0;
    std::uint32_t segment = 0;
    std::uint64_t total = 0;
    std::uint64_t offset = 0;
    std::uint32_t size = 0;
    Sha256 object_hash{};
    Sha256 segment_hash{};
    std::string name;
};
std::optional<Metadata> read_metadata(Reader& reader) {
    Metadata result;
    result.id = reader.number(8);
    result.segment = static_cast<std::uint32_t>(reader.number(4));
    result.total = reader.number(8);
    result.offset = reader.number(8);
    result.size = static_cast<std::uint32_t>(reader.number(4));
    const auto object_hash = reader.bytes(32);
    const auto segment_hash = reader.bytes(32);
    const auto name = reader.bytes(static_cast<std::size_t>(reader.number(1)));
    if (!reader.done() || object_hash.size() != 32 || segment_hash.size() != 32 || name.size() > kMaxMessageName) return std::nullopt;
    std::copy(object_hash.begin(), object_hash.end(), result.object_hash.begin());
    std::copy(segment_hash.begin(), segment_hash.end(), result.segment_hash.begin());
    result.name.assign(name.begin(), name.end());
    return result;
}
} // namespace

struct ReliableSession::Impl {
    struct Message {
        std::uint64_t id;
        ContentType content;
        std::string name;
        std::vector<Byte> data;
        Sha256 hash;
    };
    struct Item {
        std::uint16_t seq = 0;
        std::uint64_t token = 0;
        std::uint64_t last_tx_order = 0;
        bool queued = false;
        bool acked = false;
        bool fast_retransmit = false;
        unsigned attempts = 0;
        std::optional<TransportTime> sent_at;
    };
    enum class Phase { open, data, close };
    struct Outgoing {
        Message message;
        std::uint32_t segment = 0;
        std::size_t offset = 0;
        std::size_t size = 0;
        std::size_t count = 0;
        std::uint16_t base = 0;
        std::size_t base_index = 0;
        std::size_t unacked_count = 0;
        std::uint64_t next_tx_order = 0;
        std::size_t acknowledged_bytes = 0;
        Phase phase = Phase::open;
        Packet open_packet;
        Item control;
        std::vector<Item> items;
        TransportTime progress_at{};
    };
    struct Incoming {
        Metadata metadata;
        ContentType content;
        Packet open_packet;
        std::vector<Byte> data;
        std::vector<bool> received;
        std::size_t segment_received = 0;
        std::size_t total_received = 0;
        bool segment_closed = false;
        std::set<std::size_t> dirty_windows;
        std::size_t packets_since_ack = 0;
        std::optional<TransportTime> ack_at;
        TransportTime progress_at{};
    };
    struct CompletedSegment {
        Packet open_packet;
        std::uint64_t id;
        std::uint32_t segment;
        std::uint16_t close_sequence;
    };

    SessionConfig config;
    TxQueue queue;
    SessionStats counters;
    std::uint64_t next_id;
    std::uint64_t next_token = 1;
    std::uint16_t next_sequence;
    std::deque<Message> waiting;
    std::optional<Outgoing> outgoing;
    std::optional<Incoming> incoming;
    std::deque<CompletedSegment> completed;
    std::map<ControlKey, Packet> controls;
    std::map<std::uint64_t, bool> pending_submissions;
    std::vector<SessionEvent> events;
    std::size_t queued_bytes = 0;
    bool initialized = false;
    bool alive = false;
    TransportTime last_activity{};
    TransportTime last_received{};
    TransportTime last_poll{};
    TransportClock::duration paused_time{};
    std::optional<std::uint64_t> ping_nonce;

    Impl(ITransport& transport, SessionConfig value)
        : config(value), queue(transport, value.tx_queue), next_id(value.id_seed), next_sequence(0) {
        if (config.max_message_bytes == 0 || config.max_queued_bytes == 0 || config.max_queued_messages == 0 ||
            config.segment_fragments == 0 || config.segment_fragments > kMaxSegmentFragments || config.max_attempts == 0 ||
            config.retransmit_timeout.count() <= 0 || config.ack_delay.count() <= 0 || config.idle_ping.count() <= 0 ||
            config.peer_timeout <= config.idle_ping || config.progress_timeout <= config.retransmit_timeout) {
            throw std::invalid_argument("Invalid reliable session configuration");
        }
        if (next_id == 0) {
            std::random_device random;
            next_id = (static_cast<std::uint64_t>(random()) << 32) | random();
            if (next_id == 0) next_id = 1;
        }
        next_sequence = static_cast<std::uint16_t>(next_id);
    }

    SessionEvent& event(SessionEventType type, std::uint64_t id = 0, ContentType content = ContentType::service,
                        const std::string& name = {}, std::size_t bytes = 0, std::size_t total = 0) {
        events.push_back({type, id, content, name, bytes, total, {}, {}});
        return events.back();
    }
    void control(Packet packet, ControlKey key) {
        if (controls.size() < 128 || controls.contains(key)) controls.insert_or_assign(key, std::move(packet));
    }
    void ack(std::uint64_t id, std::uint32_t segment, AckKind kind, std::uint16_t seq,
             std::size_t window = 0, std::span<const std::uint16_t> received = {}) {
        auto payload = prefix(Kind::ack, id, segment);
        payload.push_back(static_cast<Byte>(kind));
        put(payload, window, 2);
        payload.push_back(static_cast<Byte>(received.size()));
        for (auto value : received) put(payload, value, 2);
        control({seq, SessionType::data, ContentType::service, std::move(payload)},
                {Kind::ack, id, segment, kind, window});
    }
    void abort(std::uint64_t id, std::uint32_t segment, AbortReason reason) {
        auto payload = prefix(Kind::abort, id, segment);
        payload.push_back(static_cast<Byte>(reason));
        control({0, SessionType::close, ContentType::service, std::move(payload)},
                {Kind::abort, id, segment, AckKind::open, 0});
    }
    void cancel(Item& item) {
        if (item.queued && queue.cancel(item.token)) pending_submissions.erase(item.token);
        item.token = 0;
        item.queued = false;
    }
    void fail_send(const std::string& reason, bool notify = true) {
        if (!outgoing) return;
        auto& out = *outgoing;
        if (notify) abort(out.message.id, out.segment, AbortReason::timeout);
        cancel(out.control);
        for (auto& item : out.items) cancel(item);
        event(SessionEventType::send_failed, out.message.id, out.message.content, out.message.name,
              out.acknowledged_bytes, out.message.data.size()).error = reason;
        queued_bytes -= out.message.data.size();
        outgoing.reset();
        ++counters.failed_sends;
    }
    void fail_receive(const std::string& reason, AbortReason code, bool notify = true) {
        if (!incoming) return;
        const auto& in = *incoming;
        if (notify) abort(in.metadata.id, in.metadata.segment, code);
        event(SessionEventType::receive_failed, in.metadata.id, in.content, in.metadata.name,
              in.total_received, static_cast<std::size_t>(in.metadata.total)).error = reason;
        incoming.reset();
    }
    void initialize_segment(TransportTime now) {
        auto& out = *outgoing;
        out.size = std::min(out.message.data.size() - out.offset, config.segment_fragments * kPayloadSize);
        out.count = fragments(out.size);
        out.base = next_sequence;
        next_sequence = sequence(out.base, out.count + 2);
        out.phase = Phase::open;
        out.control = {};
        out.control.seq = out.base;
        out.items.clear();
        out.base_index = 0;
        out.unacked_count = out.count;
        out.next_tx_order = 0;
        auto payload = prefix(Kind::open, out.message.id, out.segment);
        put(payload, out.message.data.size(), 8);
        put(payload, out.offset, 8);
        put(payload, out.size, 4);
        payload.insert(payload.end(), out.message.hash.begin(), out.message.hash.end());
        const auto hash = sha256(std::span<const Byte>(out.message.data).subspan(out.offset, out.size));
        payload.insert(payload.end(), hash.begin(), hash.end());
        payload.push_back(static_cast<Byte>(out.message.name.size()));
        payload.insert(payload.end(), out.message.name.begin(), out.message.name.end());
        out.open_packet = {out.base, SessionType::open, out.message.content, std::move(payload)};
        out.progress_at = now;
    }
    void initialize_data() {
        auto& out = *outgoing;
        out.phase = Phase::data;
        out.base_index = 0;
        out.unacked_count = out.count;
        out.next_tx_order = 0;
        out.items.assign(out.count, Item{});
        for (std::size_t i = 0; i < out.count; ++i) {
            out.items[i].seq = sequence(out.base, 1 + i);
        }
    }
    void initialize_close() {
        auto& out = *outgoing;
        out.phase = Phase::close;
        out.items.clear();
        out.control = {};
        out.control.seq = sequence(out.base, out.count + 1);
    }
    void acknowledge(Item& item) {
        cancel(item);
        item.acked = true;
        item.fast_retransmit = false;
    }
    bool window_complete(const Incoming& in, std::size_t start) const {
        const auto end = std::min(start + kAckWindow, in.received.size());
        for (std::size_t i = start; i < end; ++i) {
            if (!in.received[i]) return false;
        }
        return start < end;
    }
    void received_ack(const Packet& packet, Reader& reader, TransportTime now) {
        const auto id = reader.number(8);
        const auto segment = reader.number(4);
        const auto kind = static_cast<AckKind>(reader.number(1));
        const auto start = static_cast<std::size_t>(reader.number(2));
        const auto count = static_cast<std::size_t>(reader.number(1));
        std::array<std::uint16_t, kAckWindow> numbers{};
        if (count > numbers.size()) { ++counters.protocol_errors; return; }
        for (std::size_t i = 0; i < count; ++i) numbers[i] = static_cast<std::uint16_t>(reader.number(2));
        if (!reader.done() || packet.session != SessionType::data || packet.content != ContentType::service ||
            (kind != AckKind::open && kind != AckKind::data && kind != AckKind::close) ||
            (kind != AckKind::data && (count != 0 || start != 0))) { ++counters.protocol_errors; return; }
        if (!outgoing || id != outgoing->message.id || segment != outgoing->segment) return;
        auto& out = *outgoing;
        ++counters.acks_received;
        if (kind == AckKind::open && out.phase == Phase::open && packet.sequence == out.base &&
            (out.control.attempts != 0 || out.control.queued)) {
            acknowledge(out.control);
            out.progress_at = now;
            if (out.count != 0) initialize_data(); else initialize_close();
        } else if (kind == AckKind::close && out.phase == Phase::close && packet.sequence == out.control.seq &&
                   (out.control.attempts != 0 || out.control.queued)) {
            acknowledge(out.control);
            out.offset += out.size;
            if (out.offset < out.message.data.size()) {
                ++out.segment;
                initialize_segment(now);
            } else {
                event(SessionEventType::send_complete, out.message.id, out.message.content, out.message.name,
                      out.message.data.size(), out.message.data.size());
                queued_bytes -= out.message.data.size();
                outgoing.reset();
                ++counters.completed_sends;
            }
        } else if (kind == AckKind::data && out.phase == Phase::data &&
                   start < out.count && (start % kAckWindow == 0) &&
                   packet.sequence == sequence(out.base, 1 + start)) {
            const auto win_len = std::min(kAckWindow, out.count - start);
            std::set<std::uint16_t> unique;
            for (std::size_t i = 0; i < count; ++i) {
                const auto delta = static_cast<std::uint16_t>(numbers[i] - sequence(out.base, 1 + start));
                if (delta >= win_len || !unique.insert(numbers[i]).second) { ++counters.protocol_errors; return; }
            }

            bool changed = false;
            std::uint64_t ack_max_order = 0;
            for (std::size_t i = 0; i < count; ++i) {
                const auto delta = static_cast<std::uint16_t>(numbers[i] - sequence(out.base, 1 + start));
                const auto idx = start + delta;
                auto& item = out.items[idx];
                if (item.last_tx_order > ack_max_order) ack_max_order = item.last_tx_order;
                if (!item.acked && (item.attempts != 0 || item.queued)) {
                    acknowledge(item);
                    --out.unacked_count;
                    out.acknowledged_bytes += std::min(kPayloadSize, out.size - idx * kPayloadSize);
                    changed = true;
                }
            }

            while (out.base_index < out.count && out.items[out.base_index].acked) {
                ++out.base_index;
            }

            if (changed) {
                out.progress_at = now;
                event(SessionEventType::send_progress, out.message.id, out.message.content, out.message.name,
                      out.acknowledged_bytes, out.message.data.size());
            }

            if (out.unacked_count == 0) {
                initialize_close();
            } else if (ack_max_order != 0) {
                // Канал строго FIFO: если подтверждён пакет, отправленный позже item, то item потерялся.
                const auto limit = std::min(out.count, out.base_index + kMaxInFlight);
                const auto first_win = (out.base_index / kAckWindow) * kAckWindow;
                for (std::size_t win = first_win; win < limit; win += kAckWindow) {
                    const auto win_end = std::min(out.count, win + kAckWindow);
                    bool win_has_ack = false;
                    bool win_probe_in_flight = false;
                    for (std::size_t i = win; i < win_end; ++i) {
                        const auto& it = out.items[i];
                        if (it.acked) {
                            win_has_ack = true;
                        } else if (it.queued || it.fast_retransmit || it.last_tx_order > ack_max_order) {
                            win_probe_in_flight = true;
                        }
                    }

                    for (std::size_t i = win; i < win_end; ++i) {
                        auto& it = out.items[i];
                        if (it.acked || it.queued || !it.sent_at || it.last_tx_order == 0) continue;
                        if (it.last_tx_order >= ack_max_order) continue;
                        if (win_has_ack) {
                            it.fast_retransmit = true;
                        } else if (!win_probe_in_flight) {
                            // Если по этому окну вообще не дошёл ACK, шлём 1 зонд, чтобы вытянуть полный ACK окна.
                            it.fast_retransmit = true;
                            win_probe_in_flight = true;
                            break;
                        }
                    }
                }
            }
        }
    }
    void received_open(const Packet& packet, Reader& reader, TransportTime now) {
        auto metadata = read_metadata(reader);
        if (!metadata || packet.session != SessionType::open || !user_content(packet.content) || metadata->id == 0) {
            ++counters.protocol_errors; return;
        }
        const auto& m = *metadata;
        if (m.total > config.max_message_bytes) { abort(m.id, m.segment, AbortReason::size_limit); return; }
        if (m.offset > m.total || m.size > m.total - m.offset || m.size > kMaxSegmentFragments * kPayloadSize ||
            (m.size == 0 && (m.total != 0 || m.offset != 0 || m.segment != 0)) ||
            (m.segment == 0 && m.offset != 0)) {
            ++counters.protocol_errors; abort(m.id, m.segment, AbortReason::invalid); return;
        }
        for (const auto& old : completed) {
            if (m.id == old.id && m.segment == old.segment) {
                if (packet == old.open_packet) ack(m.id, m.segment, AckKind::open, packet.sequence);
                return;
            }
        }
        if (incoming) {
            auto& in = *incoming;
            if (m.id == in.metadata.id && m.segment == in.metadata.segment) {
                if (packet == in.open_packet) ack(m.id, m.segment, AckKind::open, packet.sequence);
                else { ++counters.protocol_errors; abort(m.id, m.segment, AbortReason::invalid); }
                return;
            }
            if (m.id != in.metadata.id || !in.segment_closed) { abort(m.id, m.segment, AbortReason::busy); return; }
            if (m.segment != in.metadata.segment + 1 || m.offset != in.metadata.offset + in.metadata.size ||
                m.total != in.metadata.total || m.object_hash != in.metadata.object_hash || m.name != in.metadata.name ||
                packet.content != in.content) {
                ++counters.protocol_errors; abort(m.id, m.segment, AbortReason::invalid); return;
            }
            in.metadata = m;
            in.open_packet = packet;
            in.received.assign(fragments(m.size), false);
            in.segment_received = 0;
            in.segment_closed = false;
            in.dirty_windows.clear();
            in.ack_at.reset();
            in.packets_since_ack = 0;
            in.progress_at = now;
        } else {
            if (m.segment != 0 || m.offset != 0) { abort(m.id, m.segment, AbortReason::invalid); return; }
            Incoming in;
            in.metadata = m;
            in.content = packet.content;
            in.open_packet = packet;
            in.data.resize(static_cast<std::size_t>(m.total));
            in.received.assign(fragments(m.size), false);
            in.progress_at = now;
            incoming = std::move(in);
            event(SessionEventType::receive_started, m.id, packet.content, m.name, 0, static_cast<std::size_t>(m.total));
        }
        ack(m.id, m.segment, AckKind::open, packet.sequence);
    }
    void ack_window(std::size_t start) {
        auto& in = *incoming;
        std::vector<std::uint16_t> numbers;
        for (std::size_t i = start; i < std::min(start + kAckWindow, in.received.size()); ++i) {
            if (in.received[i]) numbers.push_back(sequence(in.open_packet.sequence, 1 + i));
        }
        ack(in.metadata.id, in.metadata.segment, AckKind::data,
            sequence(in.open_packet.sequence, 1 + start), start, numbers);
        in.dirty_windows.erase(start);
    }
    void received_data(const Packet& packet, TransportTime now) {
        if (!incoming || incoming->segment_closed) return;
        auto& in = *incoming;
        const auto index = static_cast<std::uint16_t>(packet.sequence - sequence(in.open_packet.sequence, 1));
        if (packet.content != in.content || index >= in.received.size()) { ++counters.protocol_errors; return; }
        const auto size = std::min(kPayloadSize, static_cast<std::size_t>(in.metadata.size) - index * kPayloadSize);
        if (packet.payload.size() != size) { ++counters.protocol_errors; return; }
        const auto offset = static_cast<std::size_t>(in.metadata.offset) + index * kPayloadSize;
        if (in.received[index]) {
            ++counters.duplicate_fragments;
            if (!std::equal(packet.payload.begin(), packet.payload.end(), in.data.begin() + static_cast<std::ptrdiff_t>(offset))) {
                fail_receive("Conflicting duplicate fragment", AbortReason::integrity); return;
            }
        } else {
            std::copy(packet.payload.begin(), packet.payload.end(), in.data.begin() + static_cast<std::ptrdiff_t>(offset));
            in.received[index] = true;
            ++in.segment_received;
            in.total_received += size;
            in.progress_at = now;
            event(SessionEventType::receive_progress, in.metadata.id, in.content, in.metadata.name,
                  in.total_received, static_cast<std::size_t>(in.metadata.total));
        }
        const auto start = index / kAckWindow * kAckWindow;
        in.dirty_windows.insert(start);
        if (!in.ack_at) in.ack_at = now + config.ack_delay;
        ++in.packets_since_ack;
        if (window_complete(in, start) || in.packets_since_ack >= kAckWindow) {
            while (!in.dirty_windows.empty()) ack_window(*in.dirty_windows.begin());
            in.packets_since_ack = 0;
            in.ack_at.reset();
        }
    }
    void received_close(const Packet& packet, Reader& reader) {
        const auto id = reader.number(8);
        const auto segment = static_cast<std::uint32_t>(reader.number(4));
        if (!reader.done() || packet.session != SessionType::close || packet.content != ContentType::service) {
            ++counters.protocol_errors; return;
        }
        for (const auto& old : completed) {
            if (old.id == id && old.segment == segment && old.close_sequence == packet.sequence) {
                ack(id, segment, AckKind::close, packet.sequence); return;
            }
        }
        if (!incoming || incoming->metadata.id != id || incoming->metadata.segment != segment) return;
        auto& in = *incoming;
        if (packet.sequence != sequence(in.open_packet.sequence, in.received.size() + 1) ||
            in.segment_received != in.received.size()) {
            ++counters.protocol_errors; fail_receive("CLOSE before all fragments", AbortReason::invalid); return;
        }
        const auto view = std::span<const Byte>(in.data).subspan(static_cast<std::size_t>(in.metadata.offset), in.metadata.size);
        if (sha256(view) != in.metadata.segment_hash) { fail_receive("Segment SHA-256 mismatch", AbortReason::integrity); return; }
        const bool last = in.metadata.offset + in.metadata.size == in.metadata.total;
        if (last && sha256(in.data) != in.metadata.object_hash) { fail_receive("Object SHA-256 mismatch", AbortReason::integrity); return; }
        completed.push_back({in.open_packet, id, segment, packet.sequence});
        if (completed.size() > 64) completed.pop_front();
        ack(id, segment, AckKind::close, packet.sequence);
        in.segment_closed = true;
        in.dirty_windows.clear();
        in.ack_at.reset();
        if (last) {
            auto& received = event(SessionEventType::message_received, id, in.content, in.metadata.name,
                                   in.data.size(), in.data.size());
            received.data = std::move(in.data);
            incoming.reset();
            ++counters.completed_receives;
        }
    }
    void received_packet(const Packet& packet, TransportTime now) {
        if (packet.session == SessionType::data && user_content(packet.content)) {
            received_data(packet, now); return;
        }
        Reader reader{packet.payload};
        if (reader.number(1) != version) { ++counters.protocol_errors; return; }
        const auto kind = static_cast<Kind>(reader.number(1));
        switch (kind) {
        case Kind::open: received_open(packet, reader, now); break;
        case Kind::ack: received_ack(packet, reader, now); break;
        case Kind::close: received_close(packet, reader); break;
        case Kind::ping: case Kind::pong: {
            const auto nonce = reader.number(8);
            if (!reader.done() || packet.session != SessionType::ping || packet.content != ContentType::service) {
                ++counters.protocol_errors; break;
            }
            if (kind == Kind::ping) {
                std::vector<Byte> payload{version, static_cast<Byte>(Kind::pong)};
                put(payload, nonce, 8);
                control({packet.sequence, SessionType::ping, ContentType::service, std::move(payload)},
                        {Kind::pong, nonce, 0, AckKind::open, 0});
            } else if (ping_nonce && nonce == *ping_nonce) {
                ++counters.pongs_received;
                ping_nonce.reset();
            }
            break;
        }
        case Kind::abort: {
            const auto id = reader.number(8);
            const auto segment = reader.number(4);
            const auto reason = reader.number(1);
            if (!reader.done() || packet.session != SessionType::close || packet.content != ContentType::service || reason < 1 || reason > 5) {
                ++counters.protocol_errors; break;
            }
            if (outgoing && outgoing->message.id == id && outgoing->segment == segment) {
                fail_send("Peer aborted transfer (reason " + std::to_string(reason) + ")", false);
            }
            if (incoming && incoming->metadata.id == id && incoming->metadata.segment == segment) {
                fail_receive("Sender aborted transfer", AbortReason::invalid, false);
            }
            break;
        }
        default: ++counters.protocol_errors; break;
        }
    }
    void submitted(std::uint64_t token, TransportTime now) {
        ++counters.submitted_packets;
        last_activity = now;
        const auto pending = pending_submissions.find(token);
        if (pending != pending_submissions.end()) {
            if (pending->second) ++counters.retransmissions;
            pending_submissions.erase(pending);
        }
        if (!outgoing || token == 0) return;
        auto update = [&](Item& item, bool is_data) -> bool {
            if (item.token != token || !item.queued) return false;
            item.queued = false;
            item.fast_retransmit = false;
            item.sent_at = now;
            ++item.attempts;
            if (is_data) item.last_tx_order = ++outgoing->next_tx_order;
            return true;
        };
        if (update(outgoing->control, false)) return;
        const auto limit = std::min(outgoing->count, outgoing->base_index + kMaxInFlight);
        for (std::size_t i = outgoing->base_index; i < limit; ++i) {
            if (update(outgoing->items[i], true)) return;
        }
    }
    bool schedule(Item& item, const Packet& packet, TransportTime now) {
        if (item.acked || item.queued) return true;
        if (item.sent_at && !item.fast_retransmit && now - *item.sent_at < config.retransmit_timeout) return true;
        if (item.attempts >= config.max_attempts) { fail_send("Packet retry limit exceeded"); return false; }
        const auto token = next_token;
        if (!queue.enqueue(encode_packet(packet), false, token)) return true;
        pending_submissions.emplace(token, item.attempts != 0);
        if (++next_token == 0) ++next_token;
        item.token = token;
        item.queued = true;
        item.fast_retransmit = false;
        return true;
    }
    void pump(TransportTime now) {
        if (!outgoing && !waiting.empty()) {
            Outgoing out;
            out.message = std::move(waiting.front());
            waiting.pop_front();
            outgoing = std::move(out);
            initialize_segment(now);
            const auto& message = outgoing->message;
            event(SessionEventType::send_started, message.id, message.content, message.name, 0, message.data.size());
        }
        if (!outgoing) return;
        auto& out = *outgoing;
        if (now - out.progress_at >= config.progress_timeout) { fail_send("Transfer progress timeout"); return; }
        if (out.phase == Phase::open) {
            (void)schedule(out.control, out.open_packet, now);
        } else if (out.phase == Phase::close) {
            Packet close{out.control.seq, SessionType::close, ContentType::service, prefix(Kind::close, out.message.id, out.segment)};
            (void)schedule(out.control, close, now);
        } else {
            const auto limit = std::min(out.count, out.base_index + kMaxInFlight);
            auto enqueue_index = [&](std::size_t idx) -> bool {
                auto& item = out.items[idx];
                const auto offset = idx * kPayloadSize;
                const auto data = std::span<const Byte>(out.message.data).subspan(
                    out.offset + offset, std::min(kPayloadSize, out.size - offset));
                Packet packet{item.seq, SessionType::data, out.message.content, {data.begin(), data.end()}};
                return schedule(item, packet, now);
            };

            // Проход 1: потерянные пакеты (быстрый переповтор или таймаут) встраиваем первыми
            for (std::size_t i = out.base_index; i < limit && queue.pending() < kMaxQueuedData; ++i) {
                auto& item = out.items[i];
                if (item.acked || item.queued || !item.sent_at) continue;
                if (!item.fast_retransmit && now - *item.sent_at < config.retransmit_timeout) continue;
                if (!enqueue_index(i)) return;
            }

            // Проход 2: новые пакеты непрерывно вперёд, пока в TxQueue меньше kMaxQueuedData
            for (std::size_t i = out.base_index; i < limit && queue.pending() < kMaxQueuedData; ++i) {
                auto& item = out.items[i];
                if (item.acked || item.queued || item.sent_at) continue;
                if (!enqueue_index(i)) return;
            }
        }
    }
    std::vector<SessionEvent> poll(TransportTime wall_now) {
        const auto previous_state = queue.optical_state(wall_now);
        auto transport_events = queue.poll(wall_now);
        const auto state = queue.optical_state(wall_now);
        if (initialized && previous_state == OpticalState::searching) paused_time += wall_now - last_poll;
        last_poll = wall_now;
        const auto now = wall_now - paused_time;
        if (!initialized) { last_activity = last_received = now; initialized = true; }
        for (const auto& transport_event : transport_events) {
            if (transport_event.type == TransportEventType::tx_submitted) {
                submitted(transport_event.tx_tag, now);
            } else if (transport_event.type == TransportEventType::rx_packet) {
                ++counters.received_packets;
                auto decoded = decode_packet(transport_event.packet);
                if (!decoded) { ++counters.decode_failures; continue; }
                counters.corrected_symbols += decoded.corrected_symbols;
                last_activity = last_received = now;
                if (!alive && state != OpticalState::searching) { alive = true; event(SessionEventType::peer_up); }
                received_packet(*decoded.packet, now);
            }
        }
        if (alive && (state == OpticalState::searching || now - last_received >= config.peer_timeout)) {
            alive = false;
            event(SessionEventType::peer_down);
        }
        if (incoming && now - incoming->progress_at >= config.progress_timeout) {
            fail_receive("Receive progress timeout", AbortReason::timeout);
        }
        if (incoming && incoming->ack_at && now >= *incoming->ack_at) {
            while (!incoming->dirty_windows.empty()) ack_window(*incoming->dirty_windows.begin());
            incoming->ack_at.reset();
            incoming->packets_since_ack = 0;
        }
        if (state != OpticalState::searching && now - last_activity >= config.idle_ping) {
            const auto nonce = next_token++;
            std::vector<Byte> payload{version, static_cast<Byte>(Kind::ping)};
            put(payload, nonce, 8);
            control({0, SessionType::ping, ContentType::service, std::move(payload)},
                    {Kind::ping, nonce, 0, AckKind::open, 0});
            ping_nonce = nonce;
            last_activity = now;
        }
        while (!controls.empty()) {
            const auto& [key, packet] = *controls.begin();
            if (!queue.enqueue(encode_packet(packet), true)) break;
            if (std::get<0>(key) == Kind::ack) ++counters.acks_sent;
            if (std::get<0>(key) == Kind::ping) ++counters.pings_sent;
            controls.erase(controls.begin());
        }
        pump(now);
        auto result = std::move(events);
        events.clear();
        return result;
    }
};

ReliableSession::ReliableSession(ITransport& transport, SessionConfig config)
    : impl_(std::make_unique<Impl>(transport, config)) {}
ReliableSession::~ReliableSession() = default;

std::uint64_t ReliableSession::send(ContentType content, std::span<const Byte> bytes, std::string name) {
    auto& state = *impl_;
    if (!user_content(content) || name.size() > kMaxMessageName || bytes.size() > state.config.max_message_bytes) {
        throw std::invalid_argument("Invalid message content, name or size");
    }
    if (state.waiting.size() + state.outgoing.has_value() >= state.config.max_queued_messages ||
        bytes.size() > state.config.max_queued_bytes - state.queued_bytes) {
        throw std::length_error("Outgoing message queue is full");
    }
    const auto id = state.next_id;
    state.waiting.push_back({id, content, std::move(name), {bytes.begin(), bytes.end()}, sha256(bytes)});
    state.queued_bytes += bytes.size();
    if (++state.next_id == 0) ++state.next_id;
    return id;
}
std::vector<SessionEvent> ReliableSession::poll(TransportTime now) { return impl_->poll(now); }
bool ReliableSession::sending() const noexcept { return impl_->outgoing.has_value() || !impl_->waiting.empty(); }
bool ReliableSession::receiving() const noexcept { return impl_->incoming.has_value(); }
bool ReliableSession::peer_alive() const noexcept { return impl_->alive; }
bool ReliableSession::drained() const noexcept { return !sending() && impl_->controls.empty() && impl_->queue.drained(); }
const SessionStats& ReliableSession::stats() const noexcept { return impl_->counters; }
SessionTxStatus ReliableSession::tx_status() const noexcept {
    SessionTxStatus status{impl_->queue.stats(), impl_->queue.pending()};
    const auto& out = impl_->outgoing;
    if (out && out->phase == Impl::Phase::data) {
        const auto limit = std::min(out->count, out->base_index + kMaxInFlight);
        bool any_sendable = false;
        for (std::size_t i = out->base_index; i < limit; ++i) {
            const auto& item = out->items[i];
            if (!item.acked && !item.queued && (!item.sent_at || item.fast_retransmit)) {
                any_sendable = true;
                break;
            }
        }
        status.waiting_for_window_ack = !any_sendable && out->unacked_count != 0;
    }
    return status;
}

} // namespace optical_link
