#include "optical_link/udp_transport.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <numeric>
#include <random>
#include <stdexcept>
#include <system_error>
#include <utility>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace optical_link {
namespace {
#ifdef _WIN32
using Socket = SOCKET;
using AddressLength = int;
constexpr auto invalid_socket = INVALID_SOCKET;
int socket_error() { return WSAGetLastError(); }
bool would_block(int error) { return error == WSAEWOULDBLOCK || error == WSAEINTR; }
void close_socket(Socket socket) { closesocket(socket); }
#else
using Socket = int;
using AddressLength = socklen_t;
constexpr auto invalid_socket = -1;
int socket_error() { return errno; }
bool would_block(int error) { return error == EAGAIN || error == EWOULDBLOCK || error == EINTR; }
void close_socket(Socket socket) { ::close(socket); }
#endif
[[noreturn]] void fail_socket(const char* operation, int error = socket_error()) {
    throw std::system_error(error, std::system_category(), operation);
}
bool probability(double value) { return std::isfinite(value) && value >= 0.0 && value <= 1.0; }
} // namespace

struct UdpTransport::Impl {
    struct Slot {
        Codeword packet;
        TransportTime due;
        bool prepared = false;
        bool dropped = false;
        bool corrupted = false;
    };
    UdpConfig config;
    Socket socket = invalid_socket;
    sockaddr_in peer{};
    std::uint16_t port = 0;
    std::deque<Slot> slots;
    std::vector<TransportEvent> events;
    std::mt19937 random;
    TransportStats stats;
#ifdef _WIN32
    bool winsock_started = false;
#endif
    explicit Impl(UdpConfig value) : config(std::move(value)), random(config.random_seed) {}
    ~Impl() {
        if (socket != invalid_socket) close_socket(socket);
#ifdef _WIN32
        if (winsock_started) WSACleanup();
#endif
    }
    void status(std::uint32_t id) {
        TransportEvent event;
        event.type = TransportEventType::buffer_status;
        event.request_id = id;
        event.free_slots = kDeviceSlots - slots.size();
        events.push_back(std::move(event));
    }
    void prepare(Slot& slot) {
        slot.prepared = true;
        slot.dropped = std::bernoulli_distribution(config.loss_probability)(random);
        if (slot.dropped) return;
        slot.corrupted = std::bernoulli_distribution(config.corruption_probability)(random);
        if (!slot.corrupted) return;
        std::array<std::size_t, kCodewordSize> positions{};
        std::iota(positions.begin(), positions.end(), 0);
        std::shuffle(positions.begin(), positions.end(), random);
        std::uniform_int_distribution<unsigned> mask(1, 255);
        for (std::size_t i = 0; i < config.corrupted_bytes; ++i) {
            slot.packet[positions[i]] ^= static_cast<Byte>(mask(random));
        }
    }
};

UdpTransport::UdpTransport(UdpConfig config) : impl_(std::make_unique<Impl>(std::move(config))) {
    auto& state = *impl_;
    if (state.config.peer_port == 0 || !probability(state.config.loss_probability) ||
        !probability(state.config.corruption_probability) || state.config.corrupted_bytes == 0 ||
        state.config.corrupted_bytes > kCodewordSize || state.config.packet_interval.count() <= 0) {
        throw std::invalid_argument("Invalid UDP emulator configuration");
    }
#ifdef _WIN32
    WSADATA data{};
    const int startup = WSAStartup(MAKEWORD(2, 2), &data);
    if (startup != 0) fail_socket("WSAStartup", startup);
    state.winsock_started = true;
#endif
    state.peer.sin_family = AF_INET;
    state.peer.sin_port = htons(state.config.peer_port);
    if (inet_pton(AF_INET, state.config.peer_address.c_str(), &state.peer.sin_addr) != 1) {
        throw std::invalid_argument("UDP peer must be an IPv4 literal");
    }
    state.socket = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (state.socket == invalid_socket) fail_socket("socket UDP");
#ifdef _WIN32
    u_long nonblocking = 1;
    if (ioctlsocket(state.socket, FIONBIO, &nonblocking) != 0) fail_socket("ioctlsocket UDP");
#else
    const int flags = fcntl(state.socket, F_GETFL, 0);
    if (flags < 0 || fcntl(state.socket, F_SETFL, flags | O_NONBLOCK) < 0 ||
        fcntl(state.socket, F_SETFD, FD_CLOEXEC) < 0) fail_socket("fcntl UDP");
#endif
    sockaddr_in local{};
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    local.sin_port = htons(state.config.local_port);
    if (::bind(state.socket, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) != 0) fail_socket("bind UDP");
    AddressLength size = sizeof(local);
    if (getsockname(state.socket, reinterpret_cast<sockaddr*>(&local), &size) != 0) fail_socket("getsockname UDP");
    state.port = ntohs(local.sin_port);
}
UdpTransport::~UdpTransport() = default;

void UdpTransport::send_packet(const Codeword& packet) {
    auto& state = *impl_;
    if (state.slots.size() == kDeviceSlots) throw std::length_error("Emulated ESP TX buffer is full");
    const auto start = state.slots.empty() ? TransportClock::now() : std::max(TransportClock::now(), state.slots.back().due);
    state.slots.push_back({packet, start + state.config.packet_interval});
    ++state.stats.submitted_packets;
    state.stats.peak_occupied_slots = std::max(state.stats.peak_occupied_slots, state.slots.size());
}
void UdpTransport::request_status(std::uint32_t id) {
    if (id == 0) throw std::invalid_argument("Status request_id must be nonzero");
    if (impl_->events.size() >= 64) throw std::length_error("UDP event queue is full; call poll()");
    impl_->status(id);
}
void UdpTransport::ping(std::uint32_t id) {
    if (id == 0) throw std::invalid_argument("PING request_id must be nonzero");
    if (impl_->events.size() >= 64) throw std::length_error("UDP event queue is full; call poll()");
    TransportEvent event;
    event.type = TransportEventType::pong;
    event.request_id = id;
    impl_->events.push_back(std::move(event));
}

std::vector<TransportEvent> UdpTransport::poll(TransportTime now) {
    auto& state = *impl_;
    while (!state.slots.empty() && state.slots.front().due <= now) {
        auto& slot = state.slots.front();
        if (!slot.prepared) state.prepare(slot);
        if (!slot.dropped) {
            const auto sent = sendto(state.socket, reinterpret_cast<const char*>(slot.packet.data()),
                                     static_cast<int>(slot.packet.size()), 0,
                                     reinterpret_cast<const sockaddr*>(&state.peer), sizeof(state.peer));
            if (sent < 0) {
                const auto error = socket_error();
                if (would_block(error)) break;
                fail_socket("sendto UDP", error);
            }
            if (sent != static_cast<int>(kCodewordSize)) throw std::runtime_error("Partial UDP datagram send");
            ++state.stats.transmitted_packets;
            if (slot.corrupted) ++state.stats.simulated_corruptions;
        } else {
            ++state.stats.simulated_drops;
        }
        state.slots.pop_front(); // An optical loss still consumes airtime and frees a TX slot.
        state.status(0);
    }
    // A 256-byte buffer distinguishes every invalid length from a valid 255-byte
    // datagram, even when a larger datagram is truncated by the socket API.
    std::array<Byte, kCodewordSize + 1> buffer{};
    for (unsigned attempt = 0; attempt < 64; ++attempt) {
        sockaddr_in source{};
        AddressLength size = sizeof(source);
        const auto received = recvfrom(state.socket, reinterpret_cast<char*>(buffer.data()),
                                        static_cast<int>(buffer.size()), 0,
                                        reinterpret_cast<sockaddr*>(&source), &size);
        if (received < 0) {
            const auto error = socket_error();
#ifdef _WIN32
            if (error == WSAEMSGSIZE) { ++state.stats.malformed_messages; continue; }
            // A peer process may not have started yet; treat port-unreachable as loss.
            if (error == WSAECONNRESET) break;
#endif
            if (would_block(error)) break;
            fail_socket("recvfrom UDP", error);
        }
        if (received != static_cast<int>(kCodewordSize) || source.sin_family != AF_INET ||
            source.sin_port != state.peer.sin_port || source.sin_addr.s_addr != state.peer.sin_addr.s_addr) {
            ++state.stats.malformed_messages;
            continue;
        }
        TransportEvent event;
        event.type = TransportEventType::rx_packet;
        std::copy_n(buffer.begin(), kCodewordSize, event.packet.begin());
        state.events.push_back(std::move(event));
        ++state.stats.received_packets;
    }
    auto events = std::move(state.events);
    state.events.clear();
    return events;
}

bool UdpTransport::tx_idle() const noexcept { return impl_->slots.empty(); }
const TransportStats& UdpTransport::stats() const noexcept { return impl_->stats; }
std::uint16_t UdpTransport::local_port() const noexcept { return impl_->port; }
std::size_t UdpTransport::occupied_slots() const noexcept { return impl_->slots.size(); }

} // namespace optical_link
