#include "optical_link/hardware_check.hpp"
#include <algorithm>
#include <optional>
#include <stdexcept>

namespace optical_link {

Packet make_hardware_test_packet(std::uint64_t run_id, Byte source, Byte destination,
                                 std::uint16_t number, std::uint16_t total) {
    Packet packet{number, SessionType::data, ContentType::service, std::vector<Byte>(kPayloadSize)};
    auto& payload = packet.payload;
    payload[0] = 'O'; payload[1] = 'P'; payload[2] = 'T'; payload[3] = '4'; payload[4] = 1;
    for (std::size_t i = 0; i < 8; ++i) payload[5 + i] = static_cast<Byte>(run_id >> (56 - i * 8));
    payload[13] = source;
    payload[14] = destination;
    payload[15] = static_cast<Byte>(total >> 8);
    payload[16] = static_cast<Byte>(total);
    std::uint32_t pattern = static_cast<std::uint32_t>(run_id ^ (run_id >> 32)) ^ number ^
                            (static_cast<std::uint32_t>(source) << 16) ^ (static_cast<std::uint32_t>(destination) << 24) ^ 0x9E3779B9U;
    for (std::size_t i = 17; i < payload.size(); ++i) {
        pattern ^= pattern << 13;
        pattern ^= pattern >> 17;
        pattern ^= pattern << 5;
        payload[i] = static_cast<Byte>(pattern);
    }
    return packet;
}

struct HardwareCheck::Impl {
    ITransport& transport;
    HardwareCheckConfig config;
    HardwareCheckReport result;
    std::unique_ptr<TxQueue> queue;
    std::vector<bool> received;
    std::uint16_t next_packet = 0;
    std::uint32_t next_id = 0x80000000U;
    std::optional<std::uint32_t> ping_id;
    std::optional<std::uint32_t> status_id;
    OpticalState optical_state = OpticalState::unknown;
    std::optional<TransportTime> started;
    TransportTime next_query{};

    Impl(ITransport& value, HardwareCheckConfig options)
        : transport(value), config(options), received(options.expect_packets, false) {
        if (config.duration.count() <= 0 || config.query_interval.count() <= 0 ||
            config.duration <= config.query_interval || config.run_id == 0 || config.local_node == config.peer_node) {
            throw std::invalid_argument("Invalid hardware check configuration");
        }
        if (config.start_delay.count() < 0 || (config.send_packets != 0 && config.start_delay >= config.duration)) {
            throw std::invalid_argument("Optical start delay must be shorter than check duration");
        }
        result.optical_rx_checked = config.expect_packets != 0;
    }
    std::uint32_t id() {
        const auto value = next_id++;
        if (next_id == 0) next_id = 0x80000000U;
        return value;
    }
    void status(std::size_t free) {
        if (free > kDeviceSlots) return;
        result.buffer_status = true;
        ++result.status_samples;
        if (optical_state != OpticalState::searching) result.observed_free_mask |= 1U << free;
    }
    void rx(const Codeword& word) {
        const auto decoded = decode_packet(word);
        if (!decoded) { ++result.rx_rejected; return; }
        result.corrected_symbols += decoded.corrected_symbols;
        const auto& packet = *decoded.packet;
        const auto& payload = packet.payload;
        if (config.expect_packets == 0 || packet.session != SessionType::data || packet.content != ContentType::service ||
            payload.size() < 13 || payload[0] != 'O' || payload[1] != 'P' || payload[2] != 'T' || payload[3] != '4' || payload[4] != 1) {
            ++result.rx_ignored; return;
        }
        std::uint64_t run = 0;
        for (std::size_t i = 5; i < 13; ++i) run = (run << 8) | payload[i];
        if (run != config.run_id) { ++result.rx_ignored; return; }
        if (packet.sequence >= config.expect_packets || packet != make_hardware_test_packet(
                config.run_id, config.peer_node, config.local_node, packet.sequence, config.expect_packets)) {
            ++result.rx_rejected; return;
        }
        if (received[packet.sequence]) ++result.rx_duplicates;
        else { received[packet.sequence] = true; ++result.rx_unique; }
    }
    void finish() {
        result.finished = true;
        result.tx_submitted = queue ? queue->stats().submitted_packets : 0;
        result.tx_drained = queue ? queue->drained() : transport.tx_idle();
        if (!result.uart_pong) result.failures.push_back("No correlated UART PONG");
        if (!result.buffer_status) result.failures.push_back("No correlated BUFFER_STATUS");
        if (config.require_logs && result.logs == 0) result.failures.push_back("No LOG frame observed");
        if (config.require_full_buffer && (result.observed_free_mask & 0x11U) != 0x11U) {
            result.failures.push_back("Did not observe both 0 and 4 free slots");
        }
        if (result.tx_submitted != config.send_packets) result.failures.push_back("Not all requested packets were submitted");
        if (!result.tx_drained) result.failures.push_back("Local TX queue/device did not drain");
        if (result.rx_unique != config.expect_packets) result.failures.push_back("Expected optical packets are missing");
        if (config.expect_packets != 0 && (result.rx_duplicates != 0 || result.rx_rejected != 0)) {
            result.failures.push_back("Optical receive contained duplicate or invalid packets");
        }
        result.passed = result.failures.empty();
    }
    void poll(TransportTime now) {
        if (result.finished) return;
        if (!started) { started = now; next_query = now; }
        auto events = queue ? queue->poll(now) : transport.poll(now);
        for (const auto& event : events) {
            switch (event.type) {
            case TransportEventType::link_state: optical_state = event.optical_state; break;
            case TransportEventType::pong:
                if (ping_id && event.request_id == *ping_id) { result.uart_pong = true; ping_id.reset(); }
                break;
            case TransportEventType::buffer_status:
                if (!queue && status_id && event.request_id == *status_id) { status(event.free_slots); status_id.reset(); }
                // Queue IDs are distinct from the preflight's upper-half IDs.
                else if (queue && event.request_id != 0 && event.request_id < 0x80000000U) status(event.free_slots);
                break;
            case TransportEventType::log: ++result.logs; break;
            case TransportEventType::rx_packet: rx(event.packet); break;
            default: break;
            }
        }
        if (now - *started >= config.duration) { finish(); return; }
        if (result.uart_pong && result.buffer_status && !queue && config.send_packets != 0) {
            queue = std::make_unique<TxQueue>(transport);
        }
        if (now >= next_query) {
            ping_id = id();
            transport.ping(*ping_id);
            if (!queue) { status_id = id(); transport.request_status(*status_id); }
            next_query = now + config.query_interval;
        }
        if (queue && now - *started >= config.start_delay) {
            for (std::size_t added = 0; added < kRefillBatchSize && next_packet < config.send_packets; ++added) {
                if (!queue->enqueue(encode_packet(make_hardware_test_packet(config.run_id, config.local_node,
                        config.peer_node, next_packet, config.send_packets)))) break;
                ++next_packet;
            }
        }
        result.tx_submitted = queue ? queue->stats().submitted_packets : 0;
        result.tx_drained = queue ? queue->drained() : transport.tx_idle();
    }
};

HardwareCheck::HardwareCheck(ITransport& transport, HardwareCheckConfig config)
    : impl_(std::make_unique<Impl>(transport, config)) {}
HardwareCheck::~HardwareCheck() = default;
void HardwareCheck::poll(TransportTime now) { impl_->poll(now); }
const HardwareCheckReport& HardwareCheck::report() const noexcept { return impl_->result; }

} // namespace optical_link
