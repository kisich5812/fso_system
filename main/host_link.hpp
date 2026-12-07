#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdarg>

#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace host {

constexpr size_t kMaxPayloadSize = 255;
constexpr uint32_t kDefaultUartBaud = 921'600;

enum class Command : uint8_t {
    TxPacket = 0x01,
    RxPacket = 0x02,
    BufferStatus = 0x03,
    Ping = 0x04,
    Log = 0x05,
    LinkState = 0x06,
};

enum class LinkState : uint8_t { TrackingDisabled = 0, Searching = 1, Locked = 2 };

enum class ActivePort : uint8_t {
    None = 0,
    Uart0 = 1,
    UsbJtag = 2,
};

// Вызывается при получении TX_PACKET (255 байт). Должен вернуть число свободных слотов (0..4).
using TxPacketCallback = uint8_t (*)(const uint8_t *data, size_t len, uint32_t req_id, void *ctx);

// Вызывается при запросе BUFFER_STATUS. Должен вернуть число свободных слотов (0..4).
using FreeSlotsCallback = uint8_t (*)(void *ctx);
using LinkStateCallback = LinkState (*)(void *ctx);

struct Config {
    uint32_t uart_baud_rate = kDefaultUartBaud;
    bool redirect_esp_log = true;
    ActivePort port = ActivePort::Uart0;
    TxPacketCallback on_tx_packet = nullptr;
    FreeSlotsCallback on_free_slots = nullptr;
    LinkStateCallback on_link_state = nullptr;
    void *cb_ctx = nullptr;
};

class HostLink final {
public:
    HostLink() = default;
    ~HostLink();

    HostLink(const HostLink &) = delete;
    HostLink &operator=(const HostLink &) = delete;

    [[nodiscard]] esp_err_t begin(const Config &cfg);
    void deinit();

    bool is_initialized() const { return rx_task_ != nullptr; }
    ActivePort active_port() const { return active_port_.load(std::memory_order_relaxed); }

    esp_err_t send_rx_packet(const uint8_t *data, size_t len, uint32_t req_id = 0);
    esp_err_t send_buffer_status(uint8_t free_slots, uint32_t req_id = 0);
    esp_err_t send_log(const char *text, size_t len);

private:
    static constexpr size_t kHeaderSize = 1 + 4;   // cmd + request_id
    static constexpr size_t kCrcSize = 2;
    static constexpr size_t kMaxRawFrame = kHeaderSize + kMaxPayloadSize + kCrcSize;  // 262
    static constexpr size_t kMaxCobsFrame = kMaxRawFrame + 2;                         // 264

    struct PortParser {
        uint8_t buf[kMaxCobsFrame] = {};
        size_t len = 0;
        bool overflow = false;
    };

    static void rx_task_entry(void *arg);
    void rx_task();
    void feed_bytes(ActivePort port, PortParser &parser, const uint8_t *data, size_t n);
    void handle_cobs_frame(ActivePort port, const uint8_t *encoded, size_t len);

    esp_err_t send_frame(Command cmd, uint32_t req_id, const uint8_t *payload, size_t payload_len,
                         TickType_t timeout = pdMS_TO_TICKS(50));
    esp_err_t write_port_bytes(ActivePort port, const uint8_t *data, size_t len, TickType_t timeout);
    void send_link_state(uint32_t req_id);

    static int log_vprintf_hook(const char *fmt, va_list args);

    Config cfg_{};
    TaskHandle_t rx_task_ = nullptr;
    SemaphoreHandle_t tx_mutex_ = nullptr;
    std::atomic<ActivePort> active_port_{ActivePort::None};

    PortParser parser_{};
    uint8_t tx_raw_[kMaxRawFrame] = {};
    uint8_t tx_cobs_[kMaxCobsFrame + 2] = {}; // Delimiter before and after each frame.

    vprintf_like_t prev_vprintf_ = nullptr;
    static HostLink *s_log_instance_;
};

}  // namespace host
