#include "host_link.hpp"

#include <cstdarg>
#include <cstdio>
#include <cstring>

#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "esp_check.h"
#include "esp_log.h"

namespace host {
namespace {

constexpr const char *TAG = "host_link";
constexpr size_t kDriverBufSize = 2048;

uint16_t crc16_ccitt_false(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc = static_cast<uint16_t>(crc ^ (static_cast<uint16_t>(data[i]) << 8));
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000U) ? static_cast<uint16_t>((crc << 1) ^ 0x1021U)
                                  : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

uint32_t read_be32(const uint8_t *p)
{
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

void write_be32(uint8_t *p, uint32_t v)
{
    p[0] = static_cast<uint8_t>((v >> 24) & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 16) & 0xFFU);
    p[2] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    p[3] = static_cast<uint8_t>(v & 0xFFU);
}

uint16_t read_be16(const uint8_t *p)
{
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

void write_be16(uint8_t *p, uint16_t v)
{
    p[0] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    p[1] = static_cast<uint8_t>(v & 0xFFU);
}

// Каноническое COBS-кодирование (совместимо с Python-библиотекой cobs).
size_t cobs_encode(const uint8_t *in, size_t len, uint8_t *out)
{
    size_t code_idx = 0;
    size_t write_idx = 1;
    uint8_t code = 1;

    for (size_t i = 0; i < len; ++i) {
        if (in[i] == 0x00) {
            out[code_idx] = code;
            code_idx = write_idx++;
            code = 1;
        } else {
            out[write_idx++] = in[i];
            ++code;
            if (code == 0xFF && i + 1 < len) {
                out[code_idx] = code;
                code_idx = write_idx++;
                code = 1;
            }
        }
    }
    out[code_idx] = code;
    return write_idx;
}

int cobs_decode(const uint8_t *in, size_t len, uint8_t *out, size_t out_cap)
{
    size_t read_idx = 0;
    size_t write_idx = 0;

    while (read_idx < len) {
        const uint8_t code = in[read_idx++];
        if (code == 0x00) {
            return -1;
        }
        const size_t copy_len = static_cast<size_t>(code - 1);
        if (read_idx + copy_len > len || write_idx + copy_len > out_cap) {
            return -1;
        }
        for (size_t i = 0; i < copy_len; ++i) {
            const uint8_t b = in[read_idx++];
            if (b == 0x00) {
                return -1;
            }
            out[write_idx++] = b;
        }
        if (code < 0xFF && read_idx < len) {
            if (write_idx >= out_cap) {
                return -1;
            }
            out[write_idx++] = 0x00;
        }
    }
    return static_cast<int>(write_idx);
}

}  // namespace

HostLink *HostLink::s_log_instance_ = nullptr;

HostLink::~HostLink()
{
    deinit();
}

esp_err_t HostLink::begin(const Config &cfg)
{
    deinit();
    cfg_ = cfg;

    tx_mutex_ = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(tx_mutex_ != nullptr, ESP_ERR_NO_MEM, TAG, "tx_mutex alloc failed");

    if (cfg_.port == ActivePort::Uart0) {
        if (!uart_is_driver_installed(UART_NUM_0)) {
            ESP_RETURN_ON_ERROR(uart_driver_install(UART_NUM_0, kDriverBufSize, kDriverBufSize, 0, nullptr, 0),
                                TAG, "uart_driver_install failed");
        }
        uart_config_t uart_cfg = {};
        uart_cfg.baud_rate = static_cast<int>(cfg_.uart_baud_rate);
        uart_cfg.data_bits = UART_DATA_8_BITS;
        uart_cfg.parity = UART_PARITY_DISABLE;
        uart_cfg.stop_bits = UART_STOP_BITS_1;
        uart_cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
        uart_cfg.source_clk = UART_SCLK_DEFAULT;
        ESP_RETURN_ON_ERROR(uart_param_config(UART_NUM_0, &uart_cfg), TAG, "uart_param_config failed");
    } else if (cfg_.port == ActivePort::UsbJtag) {
        usb_serial_jtag_driver_config_t usb_cfg = {};
        usb_cfg.rx_buffer_size = kDriverBufSize;
        usb_cfg.tx_buffer_size = kDriverBufSize;
        const auto err = usb_serial_jtag_driver_install(&usb_cfg);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) return err;
    } else {
        return ESP_ERR_INVALID_ARG;
    }

    if (cfg_.redirect_esp_log) {
        s_log_instance_ = this;
        prev_vprintf_ = esp_log_set_vprintf(&HostLink::log_vprintf_hook);
    }

    if (xTaskCreatePinnedToCore(rx_task_entry, "host_rx", 4096, this, 8, &rx_task_, 0) != pdPASS) {
        deinit();
        return ESP_ERR_NO_MEM;
    }

    return ESP_OK;
}

void HostLink::deinit()
{
    if (prev_vprintf_ != nullptr) {
        esp_log_set_vprintf(prev_vprintf_);
        prev_vprintf_ = nullptr;
        s_log_instance_ = nullptr;
    }
    if (rx_task_ != nullptr) {
        vTaskDelete(rx_task_);
        rx_task_ = nullptr;
    }
    if (tx_mutex_ != nullptr) {
        vSemaphoreDelete(tx_mutex_);
        tx_mutex_ = nullptr;
    }
    active_port_.store(ActivePort::None, std::memory_order_relaxed);
    parser_ = {};
}

esp_err_t HostLink::send_rx_packet(const uint8_t *data, size_t len, uint32_t req_id)
{
    if (!data || len != kMaxPayloadSize) {
        return ESP_ERR_INVALID_ARG;
    }
    return send_frame(Command::RxPacket, req_id, data, len);
}

esp_err_t HostLink::send_buffer_status(uint8_t free_slots, uint32_t req_id)
{
    return send_frame(Command::BufferStatus, req_id, &free_slots, 1);
}

esp_err_t HostLink::send_log(const char *text, size_t len)
{
    if (!text || len == 0) {
        return ESP_OK;
    }
    if (len > kMaxPayloadSize) {
        len = kMaxPayloadSize;
    }
    return send_frame(Command::Log, 0, reinterpret_cast<const uint8_t *>(text), len, pdMS_TO_TICKS(10));
}

esp_err_t HostLink::send_frame(Command cmd, uint32_t req_id, const uint8_t *payload, size_t payload_len,
                               TickType_t timeout)
{
    const ActivePort port = active_port_.load(std::memory_order_relaxed);
    if (port == ActivePort::None || tx_mutex_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (payload_len > kMaxPayloadSize) {
        return ESP_ERR_INVALID_ARG;
    }
    // Защита от рекурсивного вызова из ESP_LOG внутри самого драйвера порта
    if (xSemaphoreGetMutexHolder(tx_mutex_) == xTaskGetCurrentTaskHandle()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (xSemaphoreTake(tx_mutex_, timeout) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    tx_raw_[0] = static_cast<uint8_t>(cmd);
    write_be32(&tx_raw_[1], req_id);
    if (payload_len > 0 && payload != nullptr) {
        std::memcpy(&tx_raw_[kHeaderSize], payload, payload_len);
    }
    const size_t body_len = kHeaderSize + payload_len;
    const uint16_t crc = crc16_ccitt_false(tx_raw_, body_len);
    write_be16(&tx_raw_[body_len], crc);

    tx_cobs_[0] = 0;
    const size_t enc_len = cobs_encode(tx_raw_, body_len + kCrcSize, tx_cobs_ + 1);
    tx_cobs_[enc_len + 1] = 0;

    const esp_err_t err = write_port_bytes(port, tx_cobs_, enc_len + 2, timeout);
    xSemaphoreGive(tx_mutex_);
    return err;
}

esp_err_t HostLink::write_port_bytes(ActivePort port, const uint8_t *data, size_t len, TickType_t timeout)
{
    if (port == ActivePort::Uart0) {
        const int written = uart_write_bytes(UART_NUM_0, data, len);
        return (written == static_cast<int>(len)) ? ESP_OK : ESP_FAIL;
    }
    if (port == ActivePort::UsbJtag) {
        const int written = usb_serial_jtag_write_bytes(data, len, timeout);
        return (written == static_cast<int>(len)) ? ESP_OK : ESP_ERR_TIMEOUT;
    }
    return ESP_ERR_INVALID_STATE;
}

void HostLink::rx_task_entry(void *arg)
{
    static_cast<HostLink *>(arg)->rx_task();
}

void HostLink::rx_task()
{
    uint8_t chunk[256];

    for (;;) {
        int count = 0;
        if (cfg_.port == ActivePort::Uart0) {
            size_t avail = 0;
            if (uart_get_buffered_data_len(UART_NUM_0, &avail) == ESP_OK && avail > 0) {
                const size_t to_read = (avail < sizeof(chunk)) ? avail : sizeof(chunk);
                count = uart_read_bytes(UART_NUM_0, chunk, to_read, 0);
            } else {
                // Ждём первый байт (0% CPU в простое), затем сразу добираем всё, что уже в буфере
                count = uart_read_bytes(UART_NUM_0, chunk, 1, 1);
                if (count == 1 && uart_get_buffered_data_len(UART_NUM_0, &avail) == ESP_OK && avail > 0) {
                    const size_t extra = (avail < sizeof(chunk) - 1) ? avail : (sizeof(chunk) - 1);
                    const int more = uart_read_bytes(UART_NUM_0, chunk + 1, extra, 0);
                    if (more > 0) {
                        count += more;
                    }
                }
            }
        } else {
            count = usb_serial_jtag_read_bytes(chunk, sizeof(chunk), 1);
        }

        if (count > 0) {
            feed_bytes(cfg_.port, parser_, chunk, static_cast<size_t>(count));
        } else if (count < 0) {
            vTaskDelay(1);
        }
    }
}

void HostLink::feed_bytes(ActivePort port, PortParser &parser, const uint8_t *data, size_t n)
{
    for (size_t i = 0; i < n; ++i) {
        const uint8_t b = data[i];
        if (b == 0x00) {
            if (!parser.overflow && parser.len > 0) {
                handle_cobs_frame(port, parser.buf, parser.len);
            }
            parser.len = 0;
            parser.overflow = false;
            continue;
        }
        if (parser.len < kMaxCobsFrame) {
            parser.buf[parser.len++] = b;
        } else {
            parser.overflow = true;
        }
    }
}

void HostLink::handle_cobs_frame(ActivePort port, const uint8_t *encoded, size_t len)
{
    uint8_t raw[kMaxRawFrame];
    const int raw_len = cobs_decode(encoded, len, raw, sizeof(raw));
    if (raw_len < static_cast<int>(kHeaderSize + kCrcSize)) {
        return;
    }

    const size_t body_len = static_cast<size_t>(raw_len) - kCrcSize;
    const uint16_t rx_crc = read_be16(&raw[body_len]);
    if (crc16_ccitt_false(raw, body_len) != rx_crc) {
        return;
    }

    const auto cmd = static_cast<Command>(raw[0]);
    const uint32_t req_id = read_be32(&raw[1]);
    const uint8_t *payload = &raw[kHeaderSize];
    const size_t payload_len = body_len - kHeaderSize;

    const bool query = (cmd == Command::Ping || cmd == Command::BufferStatus) &&
                       req_id != 0 && payload_len == 0;
    const bool packet = cmd == Command::TxPacket && payload_len == kMaxPayloadSize;
    if (!query && !packet) return;
    active_port_.store(port, std::memory_order_release);

    switch (cmd) {
        case Command::Ping:
            send_link_state(req_id);
            send_frame(Command::Ping, req_id, nullptr, 0);
            break;

        case Command::BufferStatus: {
            send_link_state(req_id);
            const uint8_t free_slots = cfg_.on_free_slots ? cfg_.on_free_slots(cfg_.cb_ctx) : 0;
            send_buffer_status(free_slots, req_id);
            break;
        }

	case Command::TxPacket: {
            if (payload_len == kMaxPayloadSize && cfg_.on_tx_packet != nullptr) {
                const uint8_t free_slots = cfg_.on_tx_packet(payload, payload_len, req_id, cfg_.cb_ctx);
                if (req_id != 0) {
                    send_buffer_status(free_slots, req_id);
                }
            }
            break;
        }

        case Command::RxPacket:
        case Command::Log:
        case Command::LinkState:
        default:
            break;
    }
}

void HostLink::send_link_state(uint32_t req_id)
{
    if (cfg_.on_link_state == nullptr) return;
    const auto state = static_cast<uint8_t>(cfg_.on_link_state(cfg_.cb_ctx));
    send_frame(Command::LinkState, req_id, &state, 1);
}

int HostLink::log_vprintf_hook(const char *fmt, va_list args)
{
    HostLink *self = s_log_instance_;
    if (self == nullptr || self->active_port_.load(std::memory_order_relaxed) == ActivePort::None) {
        return (self && self->prev_vprintf_) ? self->prev_vprintf_(fmt, args) : 0;
    }

    char line[220];
    const int n = std::vsnprintf(line, sizeof(line), fmt, args);
    if (n <= 0) {
        return n;
    }

    size_t len = (static_cast<size_t>(n) < sizeof(line)) ? static_cast<size_t>(n) : (sizeof(line) - 1);
    while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r')) {
        --len;
    }
    if (len > 0) {
        self->send_log(line, len);
    }
    return n;
}

}  // namespace host
