#include "optical_link/session.hpp"
#include <algorithm>
#include <deque>
#include <functional>
#include <iostream>
#include <map>
#include <numeric>
#include <random>
#include <stdexcept>
#include <utility>

namespace {
using namespace optical_link;
using namespace std::chrono_literals;
void require(bool value, const std::string& message) { if (!value) throw std::runtime_error(message); }
std::vector<Byte> data(std::size_t size, unsigned seed = 1) {
    std::mt19937 random(seed);
    std::vector<Byte> result(size);
    for (auto& value : result) value = static_cast<Byte>(random());
    return result;
}
void test_sha256() {
    require(hex_digest(sha256({})) == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855", "SHA256 empty");
    const std::string abc = "abc";
    require(hex_digest(sha256({reinterpret_cast<const Byte*>(abc.data()), abc.size()})) ==
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad", "SHA256 abc");
    const std::string long_vector = "abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq";
    require(hex_digest(sha256({reinterpret_cast<const Byte*>(long_vector.data()), long_vector.size()})) ==
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1", "SHA256 two padding blocks");
    require(hex_digest(sha256(std::vector<Byte>(1000000, 'a'))) ==
            "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0", "SHA256 million a");
}

struct Effect {
    bool drop = false;
    std::size_t errors = 0;
    bool duplicate = false;
    std::chrono::milliseconds delay{0};
    bool change_valid_payload = false;
};
struct Link {
    std::array<std::multimap<TransportTime, Codeword>, 2> inbox;
    std::map<std::pair<unsigned, Codeword>, unsigned> attempts;
    std::vector<std::pair<unsigned, Packet>> sent;
    std::function<Effect(unsigned, const Packet&, unsigned)> effect;
    std::mt19937 random{12345};
    void transmit(unsigned source, Codeword word, TransportTime now) {
        const auto decoded = decode_packet(word);
        require(static_cast<bool>(decoded), "Test source emits a valid packet");
        const auto packet = *decoded.packet;
        const auto attempt = ++attempts[{source, word}];
        sent.push_back({source, packet});
        auto change = effect ? effect(source, packet, attempt) : Effect{};
        if (change.drop) return;
        if (change.change_valid_payload && !packet.payload.empty()) {
            auto changed = packet;
            changed.payload[0] ^= 0x5A;
            word = encode_packet(changed);
        }
        std::array<std::size_t, kCodewordSize> positions{};
        std::iota(positions.begin(), positions.end(), 0);
        std::shuffle(positions.begin(), positions.end(), random);
        for (std::size_t i = 0; i < change.errors; ++i) word[positions[i]] ^= static_cast<Byte>(1 + random() % 255);
        inbox[1 - source].emplace(now + change.delay, word);
        if (change.duplicate) inbox[1 - source].emplace(now + change.delay + 1ms, word);
    }
};

class VirtualTransport final : public ITransport {
public:
    bool status_enabled = true;
    OpticalState optical_state = OpticalState::unknown;
    VirtualTransport(Link& link, unsigned side) : link_(link), side_(side) {}
    void send_packet(const Codeword& packet) override {
        require(slots_.size() < 4, "Virtual ESP overflow");
        const auto start = slots_.empty() ? now_ : std::max(now_, slots_.back().second);
        slots_.push_back({packet, start + 2ms});
        ++stats_.submitted_packets;
        stats_.peak_occupied_slots = std::max(stats_.peak_occupied_slots, slots_.size());
    }
    void request_status(std::uint32_t id) override { if (status_enabled) status(id); }
    void ping(std::uint32_t) override {}
    std::vector<TransportEvent> poll(TransportTime now = TransportClock::now()) override {
        now_ = now;
        while (!slots_.empty() && slots_.front().second <= now) {
            link_.transmit(side_, slots_.front().first, now);
            slots_.pop_front();
            ++stats_.transmitted_packets;
            status(0);
        }
        auto& inbox = link_.inbox[side_];
        while (!inbox.empty() && inbox.begin()->first <= now) {
            TransportEvent event;
            event.type = TransportEventType::rx_packet;
            event.packet = inbox.begin()->second;
            inbox.erase(inbox.begin());
            events_.push_back(event);
        }
        auto result = std::move(events_);
        events_.clear();
        return result;
    }
    bool tx_idle() const noexcept override { return slots_.empty(); }
    const TransportStats& stats() const noexcept override { return stats_; }
private:
    void status(std::uint32_t id) {
        TransportEvent event;
        if (id != 0 && optical_state != OpticalState::unknown) {
            event.type = TransportEventType::link_state;
            event.request_id = id;
            event.optical_state = optical_state;
            events_.push_back(event);
        }
        event.type = TransportEventType::buffer_status;
        event.request_id = id;
        // Real firmware reports zero credits while searching. Keep positive credits here
        // to check that an explicit pause also overrides a stale buffer snapshot.
        event.free_slots = 4 - slots_.size();
        events_.push_back(event);
    }
    Link& link_;
    unsigned side_;
    TransportTime now_{};
    std::deque<std::pair<Codeword, TransportTime>> slots_;
    std::vector<TransportEvent> events_;
    TransportStats stats_;
};

SessionConfig config(std::uint64_t seed) {
    SessionConfig result;
    result.id_seed = seed;
    result.retransmit_timeout = 100ms;
    result.ack_delay = 8ms;
    result.progress_timeout = 2500ms;
    result.idle_ping = 200ms;
    result.peer_timeout = 700ms;
    result.tx_queue.status_interval = 1ms;
    return result;
}
struct Pair {
    Link link;
    VirtualTransport ta{link, 0};
    VirtualTransport tb{link, 1};
    ReliableSession a;
    ReliableSession b;
    TransportTime now{};
    std::vector<SessionEvent> ea;
    std::vector<SessionEvent> eb;
    explicit Pair(SessionConfig ca = config(65530), SessionConfig cb = config(200000)) : a(ta, ca), b(tb, cb) {}
    void step() {
        now += 1ms;
        auto first = a.poll(now);
        auto second = b.poll(now);
        ea.insert(ea.end(), std::make_move_iterator(first.begin()), std::make_move_iterator(first.end()));
        eb.insert(eb.end(), std::make_move_iterator(second.begin()), std::make_move_iterator(second.end()));
    }
    std::size_t count(const std::vector<SessionEvent>& events, SessionEventType type) const {
        return static_cast<std::size_t>(std::count_if(events.begin(), events.end(), [type](const auto& e) { return e.type == type; }));
    }
    void run_until(std::function<bool()> done, unsigned limit = 20000) {
        for (unsigned i = 0; i < limit; ++i) { step(); if (done()) return; }
        throw std::runtime_error("Virtual transfer deadline exceeded");
    }
};
const SessionEvent& received(const std::vector<SessionEvent>& events, std::uint64_t id) {
    const auto found = std::find_if(events.begin(), events.end(), [id](const auto& e) {
        return e.type == SessionEventType::message_received && e.transfer_id == id;
    });
    if (found == events.end()) throw std::runtime_error("Message was not delivered");
    return *found;
}
bool is_data(const Packet& packet) { return packet.session == SessionType::data && packet.content != ContentType::service; }
bool kind(const Packet& packet, Byte opcode) { return !is_data(packet) && packet.payload.size() >= 2 && packet.payload[1] == opcode; }

void test_lengths_and_segments() {
    auto ca = config(65530);
    ca.segment_fragments = 31; // Exercise the same transition as a 65534-fragment segment.
    Pair pair(ca);
    std::vector<std::pair<std::uint64_t, std::vector<Byte>>> messages;
    for (const auto size : {0U, 1U, 216U, 217U, 218U, 3472U, 3473U, 28000U}) {
        auto bytes = data(size, size + 1);
        const auto id = pair.a.send(ContentType::file, bytes, "binary.bin");
        messages.push_back({id, std::move(bytes)});
    }
    pair.run_until([&] { return !pair.a.sending() && pair.count(pair.eb, SessionEventType::message_received) == messages.size(); });
    require(pair.a.stats().failed_sends == 0 && pair.a.stats().completed_sends == messages.size(), "Length transfers complete");
    for (const auto& [id, bytes] : messages) {
        const auto& message = received(pair.eb, id);
        require(message.data == bytes && message.name == "binary.bin" && message.content == ContentType::file, "Exact binary reassembly");
    }
    bool wrapped = false;
    bool full_payload = false;
    bool full_ack = false;
    for (const auto& [side, packet] : pair.link.sent) {
        if (side == 0 && is_data(packet)) {
            wrapped |= packet.sequence == 0;
            full_payload |= packet.payload.size() == 217;
        }
        if (side == 1 && kind(packet, 2) && packet.payload.size() >= 18) full_ack |= packet.payload[17] == 16;
    }
    require(wrapped && full_payload && full_ack, "Sequence wrap, 217-byte payload and 16-number ACK");
}

void test_selective_repeat() {
    Pair pair;
    bool dropped = false;
    std::optional<Codeword> dropped_word;
    pair.link.effect = [&](unsigned side, const Packet& packet, unsigned) {
        Effect effect;
        if (side == 0 && is_data(packet) && !dropped) {
            dropped = true;
            dropped_word = encode_packet(packet);
            effect.drop = true;
        }
        return effect;
    };
    const auto bytes = data(217 * 16);
    const auto id = pair.a.send(ContentType::image, bytes, "image.dat");
    pair.run_until([&] { return pair.a.stats().completed_sends == 1; });
    require(received(pair.eb, id).data == bytes && pair.a.stats().retransmissions == 1, "Only missing fragment retransmitted");
    require(pair.link.attempts.at({0, *dropped_word}) == 2, "Lost fragment sent twice");
    for (const auto& [key, attempts] : pair.link.attempts) {
        const auto packet = decode_packet(key.second);
        if (key.first == 0 && is_data(*packet.packet) && key.second != *dropped_word) require(attempts == 1, "ACKed data is not resent");
    }
}

void test_lost_control_and_tail() {
    Pair pair;
    std::array<bool, 5> dropped{};
    pair.link.effect = [&](unsigned side, const Packet& packet, unsigned) {
        Effect effect;
        const auto lose = [&](std::size_t index) {
            if (!dropped[index]) { dropped[index] = true; return true; }
            return false;
        };
        if (side == 0 && kind(packet, 1)) effect.drop = lose(0);
        if (side == 1 && kind(packet, 2) && packet.payload.size() >= 15 && packet.payload[14] == 0) effect.drop = lose(1);
        if (side == 0 && is_data(packet) && packet.payload.size() == 7) effect.drop = lose(2);
        if (side == 0 && kind(packet, 3)) effect.drop = lose(3);
        if (side == 1 && kind(packet, 2) && packet.payload.size() >= 15 && packet.payload[14] == 2) effect.drop = lose(4);
        effect.duplicate = !effect.drop;
        return effect;
    };
    const auto bytes = data(217 * 17 + 7);
    const auto id = pair.a.send(ContentType::text, bytes);
    pair.run_until([&] { return pair.a.stats().completed_sends == 1; });
    require(std::all_of(dropped.begin(), dropped.end(), [](bool v) { return v; }), "Each targeted packet was dropped");
    require(received(pair.eb, id).data == bytes && pair.count(pair.eb, SessionEventType::message_received) == 1,
            "Lost final CLOSE ACK does not redeliver message");
    require(pair.a.stats().retransmissions >= 3 && pair.b.stats().duplicate_fragments > 0, "Control retry and duplicate suppression");
}

void test_duplex_random_errors() {
    auto ca = config(12345);
    auto cb = config(30000);
    ca.segment_fragments = cb.segment_fragments = 23;
    Pair pair(ca, cb);
    std::mt19937 random(923);
    pair.link.effect = [&](unsigned, const Packet&, unsigned) {
        Effect effect;
        effect.drop = random() % 100 < 20;
        const auto mode = random() % 3;
        effect.errors = mode == 0 ? 0 : mode == 1 ? 16 : 24;
        effect.duplicate = random() % 10 == 0;
        effect.delay = std::chrono::milliseconds(random() % 5);
        return effect;
    };
    const auto bytes_a = data(23000, 11);
    const auto bytes_b = data(19000, 22);
    const auto a_id = pair.a.send(ContentType::file, bytes_a, "from-a.bin");
    const auto b_id = pair.b.send(ContentType::image, bytes_b, "from-b.img");
    pair.run_until([&] { return pair.a.stats().completed_sends == 1 && pair.b.stats().completed_sends == 1; }, 30000);
    require(received(pair.eb, a_id).data == bytes_a && received(pair.ea, b_id).data == bytes_b, "Duplex files survive loss, corruption and reorder");
    require(pair.a.stats().decode_failures > 0 && pair.b.stats().decode_failures > 0 &&
            pair.a.stats().corrected_symbols > 0 && pair.b.stats().corrected_symbols > 0 &&
            pair.a.stats().retransmissions > 0 && pair.b.stats().retransmissions > 0, "Duplex errors and retries exercised");
    require(pair.ta.stats().peak_occupied_slots == 4 && pair.tb.stats().peak_occupied_slots == 4, "Four device slots used in both directions");
}

void test_integrity_and_failures() {
    {
        auto ca = config(1);
        ca.progress_timeout = 500ms;
        ca.tx_queue.status_timeout = 20ms;
        Pair pair(ca);
        pair.ta.status_enabled = false;
        (void)pair.a.send(ContentType::file, data(100));
        pair.run_until([&] { return pair.a.stats().failed_sends == 1; }, 1000);
        require(pair.a.stats().submitted_packets == 0 && !pair.a.sending(), "Missing ESP status cannot hang a queued transfer");
    }
    {
        auto cb = config(2);
        cb.max_message_bytes = 100;
        Pair pair(config(1), cb);
        (void)pair.a.send(ContentType::file, data(101));
        pair.run_until([&] { return pair.a.stats().failed_sends == 1; });
        require(!pair.b.receiving() && pair.count(pair.eb, SessionEventType::receive_started) == 0,
                "Oversized peer metadata rejected before receive allocation");
    }
    {
        Pair pair;
        bool changed = false;
        pair.link.effect = [&](unsigned side, const Packet& packet, unsigned) {
            Effect effect;
            if (side == 0 && is_data(packet) && !changed) { changed = true; effect.change_valid_payload = true; }
            return effect;
        };
        (void)pair.a.send(ContentType::file, data(1000), "bad.bin");
        pair.run_until([&] { return pair.a.stats().failed_sends == 1; });
        require(pair.count(pair.eb, SessionEventType::message_received) == 0 && pair.count(pair.eb, SessionEventType::receive_failed) == 1,
                "Valid RS/CRC with bad object hash is never delivered");
    }
    {
        auto ca = config(1);
        ca.max_attempts = 3;
        Pair pair(ca);
        pair.link.effect = [](unsigned, const Packet&, unsigned) { Effect effect; effect.drop = true; return effect; };
        (void)pair.a.send(ContentType::file, data(100));
        pair.run_until([&] { return pair.a.stats().failed_sends == 1; }, 1000);
        require(!pair.a.sending() && pair.count(pair.eb, SessionEventType::message_received) == 0, "Permanent outage fails within retry bound");
    }
    {
        auto ca = config(1);
        ca.max_attempts = 3;
        auto cb = config(2);
        cb.progress_timeout = 500ms;
        Pair pair(ca, cb);
        pair.link.effect = [](unsigned source, const Packet& packet, unsigned) {
            Effect effect; effect.drop = source == 0 && (is_data(packet) || kind(packet, 6)); return effect;
        };
        (void)pair.a.send(ContentType::file, data(100));
        pair.run_until([&] { return pair.count(pair.eb, SessionEventType::receive_failed) == 1; }, 1500);
        require(!pair.b.receiving() && pair.count(pair.eb, SessionEventType::message_received) == 0, "Abandoned receive buffer expires");
    }
}

void test_keepalive() {
    auto ca = config(1);
    auto cb = config(2);
    ca.idle_ping = cb.idle_ping = 20ms;
    ca.peer_timeout = cb.peer_timeout = 70ms;
    Pair pair(ca, cb);
    for (unsigned i = 0; i < 100; ++i) pair.step();
    require(pair.a.peer_alive() && pair.b.peer_alive() && pair.a.stats().pongs_received > 0 && pair.b.stats().pongs_received > 0,
            "Optical idle PING/PONG probes both peers");
    const auto before = pair.a.stats().submitted_packets + pair.b.stats().submitted_packets;
    pair.link.effect = [](unsigned, const Packet&, unsigned) { Effect effect; effect.drop = true; return effect; };
    for (unsigned i = 0; i < 100; ++i) pair.step();
    require(!pair.a.peer_alive() && !pair.b.peer_alive() && pair.count(pair.ea, SessionEventType::peer_down) == 1,
            "Peer timeout is observable");
    require(pair.a.stats().submitted_packets + pair.b.stats().submitted_packets - before < 20, "PONG does not trigger a ping storm");
}

template<class E, class F> void throws(F operation) {
    try { operation(); } catch (const E&) { return; }
    throw std::runtime_error("Expected exception");
}
void test_limits_and_malformed() {
    auto ca = config(1);
    ca.max_message_bytes = ca.max_queued_bytes = 100;
    ca.max_queued_messages = 1;
    Pair pair(ca);
    throws<std::invalid_argument>([&] { (void)pair.a.send(ContentType::service, {}); });
    throws<std::invalid_argument>([&] { (void)pair.a.send(ContentType::file, data(101)); });
    throws<std::invalid_argument>([&] { (void)pair.a.send(ContentType::file, {}, std::string(119, 'x')); });
    (void)pair.a.send(ContentType::file, data(100));
    throws<std::length_error>([&] { (void)pair.a.send(ContentType::file, {}); });
    // Inject truncated controls, unknown kinds and a known but wrong version.
    for (std::size_t length = 0; length < 99; ++length) {
        Packet packet{0, SessionType::open, ContentType::file, std::vector<Byte>(length, 0)};
        if (length > 0) packet.payload[0] = 1;
        if (length > 1) packet.payload[1] = 1;
        pair.link.inbox[1].emplace(pair.now, encode_packet(packet));
    }
    pair.step();
    require(pair.b.stats().protocol_errors == 99 && !pair.b.receiving(), "Malformed metadata rejected without allocation");
}

void test_alignment_pause() {
    Pair pair;
    pair.ta.optical_state = OpticalState::searching;
    pair.tb.optical_state = OpticalState::searching;
    const auto bytes = data(1024);
    const auto id = pair.a.send(ContentType::file, bytes);
    for (int i = 0; i < 5000; ++i) pair.step();
    require(pair.ta.stats().submitted_packets == 0 && pair.a.sending() && pair.a.stats().failed_sends == 0,
            "Fresh searching state pauses optical TX past ordinary progress timeout");
    pair.ta.optical_state = OpticalState::locked;
    pair.tb.optical_state = OpticalState::locked;
    pair.run_until([&] { return !pair.a.sending(); });
    require(received(pair.eb, id).data == bytes && pair.a.stats().completed_sends == 1,
            "Queued transfer resumes after the beam is locked");

    Pair unplugged;
    unplugged.ta.optical_state = OpticalState::searching;
    (void)unplugged.a.send(ContentType::file, bytes);
    for (int i = 0; i < 300; ++i) unplugged.step();
    unplugged.ta.status_enabled = false;
    unplugged.run_until([&] { return unplugged.a.stats().failed_sends == 1; }, 7000);
    require(!unplugged.a.sending(), "A stale searching status cannot disable timeouts indefinitely");
}
} // namespace

int main() {
    try {
        test_sha256();
        test_lengths_and_segments();
        test_selective_repeat();
        test_lost_control_and_tail();
        test_duplex_random_errors();
        test_integrity_and_failures();
        test_keepalive();
        test_limits_and_malformed();
        test_alignment_pause();
        std::cout << "All session, fragmentation, selective ACK, SHA256 and reliability tests passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
