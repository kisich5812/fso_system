#pragma once

#include "optical_link/framing.hpp"
#include "optical_link/transport.hpp"
#include <deque>
#include <iosfwd>
#include <memory>

namespace optical_link {

// 0 means "would block"; OS errors/disconnection throw. Allows tests without hardware.
class IByteStream {
public:
    virtual ~IByteStream() = default;
    virtual std::size_t read_some(std::span<Byte> bytes) = 0;
    virtual std::size_t write_some(std::span<const Byte> bytes) = 0;
};

// Opens a native Linux/Windows serial port: 921600 baud, raw 8N1, no flow control.
[[nodiscard]] std::unique_ptr<IByteStream> open_serial_port(const std::string& device);

class SerialTransport final : public ITransport {
public:
    explicit SerialTransport(const std::string& device);
    explicit SerialTransport(std::unique_ptr<IByteStream> stream);
    SerialTransport(std::unique_ptr<IByteStream> stream, std::ostream& log_output);
    void send_packet(const Codeword& packet) override;
    void request_status(std::uint32_t request_id) override;
    void ping(std::uint32_t request_id) override;
    [[nodiscard]] std::vector<TransportEvent> poll(TransportTime now = TransportClock::now()) override;
    void flush_tx() override;
    [[nodiscard]] bool tx_idle() const noexcept override { return outgoing_.empty(); }
    [[nodiscard]] const TransportStats& stats() const noexcept override { return stats_; }
    [[nodiscard]] const ParserStats& parser_stats() const noexcept { return parser_.stats(); }
private:
    void queue_frame(Frame frame);
    std::unique_ptr<IByteStream> stream_;
    std::ostream* log_output_;
    FrameParser parser_;
    std::deque<std::vector<Byte>> outgoing_;
    std::size_t write_offset_ = 0;
    TransportStats stats_;
};

} // namespace optical_link
