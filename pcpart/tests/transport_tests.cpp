#include "optical_link/framing.hpp"
#include "optical_link/packet.hpp"
#include "optical_link/serial_transport.hpp"
#include "optical_link/tx_queue.hpp"
#include "optical_link/udp_transport.hpp"
#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

#ifdef __linux__
#include <arpa/inet.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace {
using namespace optical_link;
using namespace std::chrono_literals;
void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}
template<class F> void invalid_argument(F operation) {
    try { operation(); } catch (const std::invalid_argument&) { return; }
    throw std::runtime_error("Expected invalid_argument");
}
void append(std::vector<Byte>& target, const std::vector<Byte>& bytes) { target.insert(target.end(), bytes.begin(), bytes.end()); }
Codeword word(std::uint16_t sequence) {
    Packet packet{sequence, SessionType::data, ContentType::file, {0, 1, 0x80, 0xFF}};
    return encode_packet(packet);
}

void test_framing() {
    const std::array<Byte, 9> digits{'1','2','3','4','5','6','7','8','9'};
    require(crc16(digits) == 0x29B1 && crc16({}) == 0xFFFF, "CRC16 check vectors");
    require(cobs_encode({}) == std::vector<Byte>{1}, "COBS empty vector");
    require(cobs_encode(std::array<Byte, 1>{0}) == std::vector<Byte>({1, 1}), "COBS zero vector");
    require(cobs_encode(std::array<Byte, 4>{0x11, 0x22, 0, 0x33}) == std::vector<Byte>({3, 0x11, 0x22, 2, 0x33}), "COBS mixed vector");
    std::mt19937 random(1234);
    for (std::size_t size = 0; size <= 1024; ++size) {
        for (unsigned pattern = 0; pattern < 3; ++pattern) {
            std::vector<Byte> bytes(size);
            for (auto& byte : bytes) byte = pattern == 0 ? 0 : pattern == 1 ? 0xFF : static_cast<Byte>(random());
            const auto encoded = cobs_encode(bytes);
            require(std::find(encoded.begin(), encoded.end(), 0) == encoded.end(), "COBS contains delimiter");
            const auto decoded = cobs_decode(encoded);
            require(decoded && *decoded == bytes, "COBS roundtrip");
        }
    }
    require(!cobs_decode({}) && !cobs_decode(std::array<Byte, 2>{3, 1}) &&
            !cobs_decode(std::array<Byte, 2>{2, 0}), "Malformed COBS");

    Frame frame{Command::tx_packet, 0x123400FF, {}};
    const auto payload = word(42);
    frame.payload.assign(payload.begin(), payload.end());
    const auto encoded = encode_frame(frame);
    require(encoded.size() <= kMaxEncodedFrameSize + 1 && encoded.back() == 0, "Frame wire size");
    const auto raw = cobs_decode(std::span<const Byte>(encoded).first(encoded.size() - 1));
    require(raw && (*raw)[0] == 1 && (*raw)[1] == 0x12 && (*raw)[2] == 0x34 &&
            (*raw)[3] == 0 && (*raw)[4] == 0xFF, "Frame header big-endian");
    require(raw->at(raw->size() - 2) == static_cast<Byte>(crc16(std::span<const Byte>(*raw).first(raw->size() - 2)) >> 8), "CRC byte order");
    // Split a frame at every possible boundary, also testing the empty first part.
    for (std::size_t split = 0; split <= encoded.size(); ++split) {
        FrameParser parser;
        auto first = parser.feed(std::span<const Byte>(encoded).first(split));
        auto last = parser.feed(std::span<const Byte>(encoded).subspan(split));
        first.insert(first.end(), last.begin(), last.end());
        require(first.size() == 1 && first.front() == frame, "Split frame");
    }
    FrameParser parser;
    std::vector<Byte> noise(100000, 0x58); // No unbounded accumulation of boot garbage.
    noise.push_back(0);
    append(noise, {4, 1, 0}); // Bad COBS.
    auto short_frame = cobs_encode(std::array<Byte, 2>{1, 2});
    short_frame.push_back(0);
    append(noise, short_frame);
    auto bad_crc = *raw;
    bad_crc.back() ^= 1;
    auto bad_frame = cobs_encode(bad_crc);
    bad_frame.push_back(0);
    append(noise, bad_frame);
    append(noise, {0, 0});
    append(noise, encoded);
    append(noise, encoded);
    const auto frames = parser.feed(noise);
    require(frames == std::vector<Frame>({frame, frame}), "Parser recovery after garbage");
    require(parser.stats().oversized_frames == 1 && parser.stats().invalid_cobs == 1 &&
            parser.stats().invalid_size == 1 && parser.stats().invalid_crc == 1, "Parser diagnostics");
    frame.payload.resize(256);
    invalid_argument([&] { (void)encode_frame(frame); });
}

class FakeStream final : public IByteStream {
public:
    std::deque<Byte> input;
    std::vector<Byte> output;
    std::size_t read_limit = 3;
    std::size_t write_limit = 2;
    bool blocked = false;
    void inject(const std::vector<Byte>& bytes) { input.insert(input.end(), bytes.begin(), bytes.end()); }
    std::size_t read_some(std::span<Byte> bytes) override {
        const auto count = std::min({read_limit, bytes.size(), input.size()});
        for (std::size_t i = 0; i < count; ++i) { bytes[i] = input.front(); input.pop_front(); }
        return count;
    }
    std::size_t write_some(std::span<const Byte> bytes) override {
        if (blocked) return 0;
        const auto count = std::min(write_limit, bytes.size());
        output.insert(output.end(), bytes.begin(), bytes.begin() + static_cast<std::ptrdiff_t>(count));
        return count;
    }
};

void test_serial_adapter() {
    auto fake = std::make_unique<FakeStream>();
    auto* stream = fake.get();
    std::ostringstream log;
    SerialTransport transport(std::move(fake), log);
    const auto packet = word(7);
    transport.send_packet(packet);
    transport.request_status(0x123400FF);
    transport.ping(123);
    stream->blocked = true;
    (void)transport.poll();
    require(!transport.tx_idle() && stream->output.empty(), "Backpressure retains serial bytes");
    stream->blocked = false;
    const std::string boot = "ESP-ROM: boot text\r\n";
    stream->inject({boot.begin(), boot.end()});
    stream->inject({0});
    stream->inject(encode_frame({Command::log, 0, {'h', 'e', 'l', 'l', 'o'}}));
    stream->inject(encode_frame({Command::rx_packet, 0, {packet.begin(), packet.end()}}));
    stream->inject(encode_frame({Command::link_state, 0x123400FF, {1}}));
    stream->inject(encode_frame({Command::buffer_status, 0x123400FF, {4}}));
    stream->inject(encode_frame({Command::ping, 123, {}}));
    stream->inject(encode_frame({Command::rx_packet, 0, {1}}));
    stream->inject(encode_frame({Command::buffer_status, 1, {5}}));
    stream->inject(encode_frame({Command::ping, 1, {1}}));
    stream->inject(encode_frame({Command::link_state, 1, {3}}));
    stream->inject(encode_frame({static_cast<Command>(0xFF), 0, {}}));
    std::vector<TransportEvent> events;
    for (unsigned i = 0; i < 200; ++i) {
        auto next = transport.poll();
        events.insert(events.end(), next.begin(), next.end());
    }
    require(events.size() == 5 && events[0].type == TransportEventType::log && events[0].message == "hello" &&
            events[1].packet == packet && events[2].type == TransportEventType::link_state &&
            events[2].optical_state == OpticalState::searching && events[2].request_id == 0x123400FF &&
            events[3].free_slots == 4 && events[3].request_id == 0x123400FF &&
            events[4].type == TransportEventType::pong && events[4].request_id == 123, "Serial event decoding");
    require(log.str() == "[ESP] hello\n", "LOG must be printed");
    require(transport.stats().malformed_messages == 5, "Serial malformed commands");
    require(transport.tx_idle(), "Partial writes finish");
    FrameParser parser;
    const auto sent = parser.feed(stream->output);
    require(sent == std::vector<Frame>({{Command::tx_packet, 0, {packet.begin(), packet.end()}},
                                      {Command::buffer_status, 0x123400FF, {}}, {Command::ping, 123, {}}}), "Ordered serial writes");
    invalid_argument([&] { transport.request_status(0); });
    invalid_argument([&] { transport.ping(0); });
    invalid_argument([&] { SerialTransport invalid(std::unique_ptr<IByteStream>{}); });
}

void test_serial_refill_writes_in_same_poll() {
    auto fake = std::make_unique<FakeStream>();
    auto* stream = fake.get();
    stream->write_limit = 1024;
    SerialTransport transport(std::move(fake));
    TxQueue queue(transport);
    const auto first = word(1);
    const auto second = word(2);
    const auto third = word(3);
    require(queue.enqueue(first) && queue.enqueue(second) && queue.enqueue(third), "Queue serial refill");

    FrameParser parser;
    auto take_output = [&] {
        auto frames = parser.feed(stream->output);
        stream->output.clear();
        return frames;
    };
    const auto now = TransportClock::now();
    (void)queue.poll(now);
    require(take_output() == std::vector<Frame>{{Command::buffer_status, 1, {}}}, "Write initial query immediately");

    stream->inject(encode_frame({Command::buffer_status, 1, {1}}));
    (void)queue.poll(now + 1ms);
    require(take_output().empty(), "One free slot is insufficient for a refill");

    stream->inject(encode_frame({Command::buffer_status, 0, {2}}));
    (void)queue.poll(now + 2ms);
    require(take_output() == std::vector<Frame>{{Command::buffer_status, 2, {}}}, "Write hinted query immediately");

    stream->inject(encode_frame({Command::buffer_status, 2, {2}}));
    (void)queue.poll(now + 3ms);
    require(take_output() == std::vector<Frame>{{Command::tx_packet, 0, {first.begin(), first.end()}},
        {Command::tx_packet, 0, {second.begin(), second.end()}}, {Command::buffer_status, 3, {}}},
        "Write refill and following status query in the same poll");

    stream->inject(encode_frame({Command::buffer_status, 3, {0}}));
    stream->inject(encode_frame({Command::buffer_status, 0, {4}}));
    (void)queue.poll(now + 4ms);
    require(take_output() == std::vector<Frame>{{Command::buffer_status, 4, {}}} && queue.pending() == 1 &&
        queue.stats().empty_buffer_reports == 1, "Count an empty buffer hint without using it as credit");

    stream->inject(encode_frame({Command::buffer_status, 4, {4}}));
    (void)queue.poll(now + 5ms);
    require(take_output() == std::vector<Frame>{{Command::tx_packet, 0, {third.begin(), third.end()}},
        {Command::buffer_status, 5, {}}} && queue.pending() == 0 && queue.stats().empty_buffer_reports == 2,
        "Count an empty buffer reply and write the final packet immediately");
}

class FakeDevice final : public ITransport {
public:
    std::deque<Codeword> slots;
    std::vector<Codeword> sent;
    std::vector<std::uint32_t> requests;
    std::vector<TransportEvent> events;
    bool respond = true;
    TransportStats counters;
    void status(std::uint32_t id, std::size_t free) {
        TransportEvent event;
        event.type = TransportEventType::buffer_status;
        event.request_id = id;
        event.free_slots = free;
        events.push_back(event);
    }
    void complete(std::size_t count) {
        require(count <= slots.size(), "Fake completion count");
        while (count-- != 0) slots.pop_front();
        status(0, kDeviceSlots - slots.size());
    }
    void send_packet(const Codeword& packet) override {
        require(slots.size() < 4, "ESP overflow");
        slots.push_back(packet);
        sent.push_back(packet);
    }
    void request_status(std::uint32_t id) override {
        requests.push_back(id);
        if (respond) status(id, kDeviceSlots - slots.size());
    }
    void ping(std::uint32_t) override {}
    std::vector<TransportEvent> poll(TransportTime = TransportClock::now()) override {
        auto result = std::move(events);
        events.clear();
        return result;
    }
    bool tx_idle() const noexcept override { return slots.empty(); }
    const TransportStats& stats() const noexcept override { return counters; }
};

void test_queue() {
    FakeDevice device;
    TxQueue queue(device, {16, 5ms, 250ms});
    for (std::uint16_t i = 0; i < 9; ++i) require(queue.enqueue(word(i)), "Enqueue data");
    auto now = TransportTime{} + 1s;
    require(!queue.drained(), "Unknown status is not drained");
    (void)queue.poll(now); // Initial query.
    require(device.sent.empty(), "No TX before status");
    (void)queue.poll(now += 1ms); // Two packets, query.
    require(device.sent.size() == 2, "First batch is two");
    // Duplicate and unsolicited stale statuses must not become extra credits.
    device.status(device.requests.front(), 4);
    device.status(0, 4);
    (void)queue.poll(now += 1ms);
    require(device.sent.size() == 4 && device.slots.size() == 4, "Second batch fills four slots");
    (void)queue.poll(now += 1ms);
    require(device.sent.size() == 4, "Full buffer waits");
    require(queue.enqueue(word(99), true), "Enqueue priority service packet");
    device.complete(1);
    for (unsigned i = 0; i < 3; ++i) (void)queue.poll(now += 5ms);
    require(device.sent.size() == 4, "One free slot cannot trigger refill");
    // RX is delivered even while the TX queue is waiting on buffer capacity.
    TransportEvent rx;
    rx.type = TransportEventType::rx_packet;
    rx.packet = word(123);
    device.events.push_back(rx);
    const auto inbound = queue.poll(now += 1ms);
    require(std::any_of(inbound.begin(), inbound.end(), [&](const auto& e) { return e.type == TransportEventType::rx_packet && e.packet == rx.packet; }), "RX during TX");
    device.complete(1);
    for (unsigned i = 0; i < 4; ++i) (void)queue.poll(now += 5ms);
    require(device.sent.size() == 6 && device.sent[4] == word(99) && device.sent[5] == word(4), "Priority precedes remaining data");
    for (unsigned i = 0; i < 50 && !queue.drained(); ++i) {
        if (!device.slots.empty()) device.complete(std::min<std::size_t>(2, device.slots.size()));
        (void)queue.poll(now += 5ms);
    }
    require(queue.drained() && device.sent.size() == 10 && queue.stats().submitted_batches == 5,
            "Queue fully drains in two-packet batches");
    require(queue.stats().ignored_statuses >= 2, "Duplicate status ignored");

    FakeDevice tail;
    TxQueue tail_queue(tail, {3, 5ms, 250ms});
    for (std::uint16_t i = 0; i < 3; ++i) require(tail_queue.enqueue(word(i)), "Tail enqueue");
    require(!tail_queue.enqueue(word(4)), "PC queue is bounded");
    for (unsigned i = 0; i < 30 && !tail_queue.drained(); ++i) {
        if (!tail.slots.empty()) tail.complete(tail.slots.size());
        (void)tail_queue.poll(now += 5ms);
    }
    require(tail_queue.drained() && tail.sent.size() == 3 && tail_queue.stats().submitted_batches == 2, "Odd tail cannot deadlock");
    invalid_argument([&] { TxQueue invalid(tail, {0, 5ms, 250ms}); });
}

void test_status_timeout() {
    FakeDevice device;
    device.respond = false;
    TxQueue queue(device);
    require(queue.enqueue(word(0)), "Timeout enqueue");
    const auto start = TransportTime{} + 1s;
    (void)queue.poll(start);
    (void)queue.poll(start + 251ms);
    require(device.requests.size() == 2 && queue.stats().status_timeouts == 1, "Status retry timeout");
    device.status(device.requests[0], 4);
    (void)queue.poll(start + 252ms);
    require(device.sent.empty(), "Late response cannot authorize TX");
    device.status(device.requests[1], 4);
    (void)queue.poll(start + 253ms);
    require(device.sent.size() == 1 && device.requests.size() == 3, "Current response authorizes tail batch");
    device.status(device.requests[1], 4);
    (void)queue.poll(start + 254ms);
    require(device.sent.size() == 1, "Duplicate response never resubmits TX");
}

#ifdef __linux__
struct Descriptor {
    int fd = -1;
    explicit Descriptor(int value) : fd(value) { require(fd >= 0, "Open native test descriptor: " + std::string(std::strerror(errno))); }
    ~Descriptor() { ::close(fd); }
    Descriptor(const Descriptor&) = delete;
    Descriptor& operator=(const Descriptor&) = delete;
};

void test_native_serial() {
    Descriptor master(posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK));
    require(grantpt(master.fd) == 0 && unlockpt(master.fd) == 0, "Prepare pseudoterminal");
    const auto* name = ptsname(master.fd);
    require(name != nullptr, "Get pseudoterminal path");
    auto port = open_serial_port(name);
    Descriptor observer(::open(name, O_RDWR | O_NOCTTY | O_NONBLOCK));
    termios settings{};
    require(tcgetattr(observer.fd, &settings) == 0 && cfgetispeed(&settings) == B921600 &&
            cfgetospeed(&settings) == B921600 && (settings.c_cflag & CSIZE) == CS8 &&
            (settings.c_cflag & (PARENB | CSTOPB | CRTSCTS)) == 0 &&
            (settings.c_iflag & (IXON | IXOFF | IXANY)) == 0 &&
            (settings.c_lflag & (ECHO | ICANON)) == 0, "Native 921600 raw 8N1, no flow control");
    std::ostringstream log;
    SerialTransport transport(std::move(port), log);
    std::vector<Byte> input{'b', 'o', 'o', 't', '\n', 0};
    const auto packet = word(55);
    append(input, encode_frame({Command::rx_packet, 0, {packet.begin(), packet.end()}}));
    require(::write(master.fd, input.data(), input.size()) == static_cast<ssize_t>(input.size()), "PTY input");
    transport.send_packet(packet);
    transport.ping(42);
    std::vector<TransportEvent> events;
    FrameParser host_parser;
    std::vector<Frame> host_frames;
    const auto deadline = TransportClock::now() + 1s;
    while (TransportClock::now() < deadline && (events.empty() || host_frames.size() < 2)) {
        auto next = transport.poll();
        events.insert(events.end(), next.begin(), next.end());
        std::array<Byte, 1024> buffer{};
        const auto read = ::read(master.fd, buffer.data(), buffer.size());
        if (read > 0) {
            auto frames = host_parser.feed(std::span<const Byte>(buffer).first(static_cast<std::size_t>(read)));
            host_frames.insert(host_frames.end(), frames.begin(), frames.end());
        }
        std::this_thread::sleep_for(1ms);
    }
    require(events.size() == 1 && events[0].packet == packet && host_frames.size() == 2 &&
            host_frames[0].command == Command::tx_packet && host_frames[1].request_id == 42, "Native serial PTY roundtrip");
}

class UdpPeer {
public:
    Descriptor socket{::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)};
    std::uint16_t port = 0;
    UdpPeer() {
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        require(::bind(socket.fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0, "Bind test peer");
        socklen_t size = sizeof(address);
        require(getsockname(socket.fd, reinterpret_cast<sockaddr*>(&address), &size) == 0, "Test peer port");
        port = ntohs(address.sin_port);
        require(fcntl(socket.fd, F_SETFL, O_NONBLOCK) == 0, "Nonblocking test peer");
    }
    void send(std::uint16_t destination, std::span<const Byte> bytes) {
        sockaddr_in address{};
        address.sin_family = AF_INET;
        address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        address.sin_port = htons(destination);
        require(sendto(socket.fd, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) ==
                static_cast<ssize_t>(bytes.size()), "Test UDP send");
    }
    std::vector<Codeword> receive() {
        std::vector<Codeword> result;
        while (true) {
            std::array<Byte, 256> buffer{};
            const auto count = recv(socket.fd, buffer.data(), buffer.size(), 0);
            if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
            require(count == static_cast<ssize_t>(kCodewordSize), "UDP wire datagram must be exactly 255 bytes");
            Codeword packet{};
            std::copy_n(buffer.begin(), packet.size(), packet.begin());
            result.push_back(packet);
        }
        return result;
    }
};

void test_udp(double loss, double corruption, std::size_t errors) {
    UdpPeer peer;
    UdpConfig config;
    config.local_port = 0;
    config.peer_port = peer.port;
    config.loss_probability = loss;
    config.corruption_probability = corruption;
    config.corrupted_bytes = errors;
    config.packet_interval = 1ms;
    UdpTransport transport(config);
    TxQueue queue(transport, {128, 1ms, 250ms});
    constexpr std::size_t count = 64;
    for (std::uint16_t i = 0; i < count; ++i) require(queue.enqueue(word(i)), "UDP enqueue");
    transport.ping(42);
    const auto incoming = word(999);
    peer.send(transport.local_port(), incoming);
    peer.send(transport.local_port(), std::array<Byte, 1>{1});
    peer.send(transport.local_port(), std::vector<Byte>(300, 0));
    UdpPeer stranger;
    stranger.send(transport.local_port(), incoming);
    std::vector<Codeword> packets;
    bool got_ping = false;
    bool got_rx = false;
    const auto deadline = TransportClock::now() + 3s;
    while (TransportClock::now() < deadline) {
        for (const auto& event : queue.poll()) {
            if (event.type == TransportEventType::pong && event.request_id == 42) got_ping = true;
            if (event.type == TransportEventType::rx_packet && event.packet == incoming) got_rx = true;
        }
        require(transport.occupied_slots() <= 4, "UDP slot capacity");
        auto next = peer.receive();
        packets.insert(packets.end(), next.begin(), next.end());
        if (queue.drained()) break;
        std::this_thread::sleep_for(200us);
    }
    require(queue.drained() && got_ping && got_rx, "UDP completion and full duplex");
    const auto stats = transport.stats();
    require(stats.submitted_packets == count && stats.transmitted_packets + stats.simulated_drops == count &&
            stats.malformed_messages == 3 && stats.received_packets == 1 && stats.peak_occupied_slots == 4, "UDP statistics");
    require(packets.size() == stats.transmitted_packets, "UDP delivered packet count");
    if (loss == 1.0) require(packets.empty() && stats.simulated_drops == count, "Complete optical loss still frees slots");
    if (loss == 0.0) require(packets.size() == count, "No-loss delivery");
    std::optional<std::uint16_t> previous_sequence;
    std::size_t corrupted_received = 0;
    for (std::size_t i = 0; i < packets.size(); ++i) {
        const auto decoded = decode_packet(packets[i]);
        if (corruption == 1.0 && errors > 16) {
            require(!decoded, "Fixed seeded excessive corruption rejected");
        } else {
            require(static_cast<bool>(decoded), "UDP RS recovery");
            const auto sequence = decoded.packet->sequence;
            require(sequence < count && (!previous_sequence || sequence > *previous_sequence) &&
                    *decoded.packet == *decode_packet(word(sequence)).packet, "UDP payload and order survive RS correction");
            if (loss == 0.0) require(sequence == i, "No-loss packet sequence");
            previous_sequence = sequence;
            const auto expected = word(sequence);
            std::size_t changed = 0;
            for (std::size_t pos = 0; pos < expected.size(); ++pos) changed += expected[pos] != packets[i][pos];
            require(decoded.corrected_symbols == changed && (changed == 0 || changed == errors), "UDP corruption byte count");
            if (changed != 0) ++corrupted_received;
        }
    }
    if (corruption == 1.0 && loss == 0.0) require(stats.simulated_corruptions == count, "All packets corrupted");
    if (errors <= 16) require(corrupted_received == stats.simulated_corruptions, "Corruption statistics match wire data");
    if (loss > 0 && loss < 1) require(stats.simulated_drops > 0 && stats.simulated_drops < count, "Mixed seeded loss");
    if (corruption > 0 && corruption < 1) require(corrupted_received > 0 && corrupted_received < packets.size(), "Mixed seeded corruption");
}

void test_udp_config_and_capacity() {
    UdpPeer peer;
    UdpConfig config;
    config.local_port = 0;
    config.peer_port = peer.port;
    config.packet_interval = 1s;
    UdpTransport transport(config);
    for (unsigned i = 0; i < 4; ++i) transport.send_packet(word(0));
    bool full = false;
    try { transport.send_packet(word(0)); } catch (const std::length_error&) { full = true; }
    require(full && transport.occupied_slots() == 4, "Fifth device slot rejected");
    invalid_argument([&] { transport.request_status(0); });
    config.loss_probability = -1;
    invalid_argument([&] { UdpTransport invalid(config); });
    config.loss_probability = 0;
    config.corrupted_bytes = 256;
    invalid_argument([&] { UdpTransport invalid(config); });
}
#endif
} // namespace

int main() {
    try {
        test_framing();
        test_serial_adapter();
        test_serial_refill_writes_in_same_poll();
        test_queue();
        test_status_timeout();
#ifdef __linux__
        test_native_serial();
        test_udp_config_and_capacity();
        test_udp(0, 0, 10);
        test_udp(0, 1, 16);
        test_udp(1, 0, 10);
        test_udp(0, 1, 24);
        test_udp(0.25, 0.5, 10);
#endif
        std::cout << "All framing, serial, buffer and UDP transport tests passed\n";
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << '\n';
        return 1;
    }
}
