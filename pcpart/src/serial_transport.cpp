#include "optical_link/serial_transport.hpp"
#include <algorithm>
#include <array>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace optical_link {

SerialTransport::SerialTransport(const std::string& device) : SerialTransport(open_serial_port(device)) {}
SerialTransport::SerialTransport(std::unique_ptr<IByteStream> stream) : SerialTransport(std::move(stream), std::clog) {}
SerialTransport::SerialTransport(std::unique_ptr<IByteStream> stream, std::ostream& log_output)
    : stream_(std::move(stream)), log_output_(&log_output) {
    if (!stream_) throw std::invalid_argument("Serial byte stream is null");
    outgoing_.push_back({0}); // Let the ESP discard any partial command from before reconnect.
}

void SerialTransport::queue_frame(Frame frame) {
    if (outgoing_.size() >= 64) throw std::length_error("Serial command queue is full; call poll()");
    outgoing_.push_back(encode_frame(frame));
}

void SerialTransport::send_packet(const Codeword& packet) {
    queue_frame({Command::tx_packet, 0, {packet.begin(), packet.end()}});
    ++stats_.submitted_packets;
}
void SerialTransport::request_status(std::uint32_t id) {
    if (id == 0) throw std::invalid_argument("Status request_id must be nonzero");
    queue_frame({Command::buffer_status, id, {}});
}
void SerialTransport::ping(std::uint32_t id) {
    if (id == 0) throw std::invalid_argument("PING request_id must be nonzero");
    queue_frame({Command::ping, id, {}});
}

void SerialTransport::flush_tx() {
    // Bound work per call to allow reception and the caller's event loop to run.
    for (unsigned attempt = 0; attempt < 64 && !outgoing_.empty(); ++attempt) {
        const auto bytes = std::span<const Byte>(outgoing_.front()).subspan(write_offset_);
        const auto written = stream_->write_some(bytes);
        if (written > bytes.size()) throw std::runtime_error("Byte stream returned invalid write size");
        if (written == 0) break;
        write_offset_ += written;
        if (write_offset_ == outgoing_.front().size()) {
            outgoing_.pop_front();
            write_offset_ = 0;
        }
    }
}

std::vector<TransportEvent> SerialTransport::poll(TransportTime /*now*/) {
    flush_tx();
    std::vector<TransportEvent> events;
    std::array<Byte, 1024> buffer{};
    for (unsigned attempt = 0; attempt < 16; ++attempt) {
        const auto read = stream_->read_some(buffer);
        if (read > buffer.size()) throw std::runtime_error("Byte stream returned invalid read size");
        if (read == 0) break;
        for (auto& frame : parser_.feed(std::span<const Byte>(buffer).first(read))) {
            TransportEvent event;
            event.request_id = frame.request_id;
            switch (frame.command) {
            case Command::rx_packet:
                if (frame.payload.size() != kCodewordSize) { ++stats_.malformed_messages; continue; }
                event.type = TransportEventType::rx_packet;
                std::copy(frame.payload.begin(), frame.payload.end(), event.packet.begin());
                ++stats_.received_packets;
                break;
            case Command::buffer_status:
                if (frame.payload.size() != 1 || frame.payload[0] > kDeviceSlots) { ++stats_.malformed_messages; continue; }
                event.type = TransportEventType::buffer_status;
                event.free_slots = frame.payload[0];
                break;
            case Command::ping:
                if (!frame.payload.empty() || frame.request_id == 0) { ++stats_.malformed_messages; continue; }
                event.type = TransportEventType::pong;
                break;
            case Command::link_state:
                if (frame.payload.size() != 1 || frame.payload[0] > static_cast<Byte>(OpticalState::locked)) {
                    ++stats_.malformed_messages;
                    continue;
                }
                event.type = TransportEventType::link_state;
                event.optical_state = static_cast<OpticalState>(frame.payload[0]);
                break;
            case Command::log:
                event.type = TransportEventType::log;
                event.message.assign(frame.payload.begin(), frame.payload.end());
                *log_output_ << "[ESP] " << event.message << '\n';
                break;
            default:
                ++stats_.malformed_messages;
                continue;
            }
            events.push_back(std::move(event));
        }
    }
    return events;
}

} // namespace optical_link
