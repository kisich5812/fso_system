#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "driver/gpio.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_tx.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

namespace optical {

constexpr size_t PACKET_SIZE = 255;
constexpr size_t TX_SLOTS = 4;
constexpr uint16_t SYNC_WORD = 0xD391;        // Основной 255-байтовый пакет L2
constexpr uint16_t PROBE_SYNC_WORD = 0xA55A;  // Короткий зонд наведения L1 (X, Y)
constexpr uint32_t RMT_RESOLUTION_HZ = 4'000'000;

enum class Rate : uint32_t {
    Kbps20 = 20'000,
    Kbps50 = 50'000,
    Kbps80 = 80'000,
    Kbps100 = 100'000,
    Kbps125 = 125'000,
    Kbps133 = 133'333,
};

struct RateSpec {
    Rate rate;
    uint32_t bps;
    float bit_us;
    uint32_t bit_ticks;
};

inline constexpr RateSpec kSpeedTable[] = {
    {Rate::Kbps133, 133'333, 7.5f,  30},
    {Rate::Kbps125, 125'000, 8.0f,  32},
    {Rate::Kbps100, 100'000, 10.0f, 40},
    {Rate::Kbps80,  80'000,  12.5f, 50},
    {Rate::Kbps50,  50'000,  20.0f, 80},
    {Rate::Kbps20,  20'000,  50.0f, 200},
};

using TxSpaceCallback = void (*)(uint8_t free_slots, void *ctx);

struct Config {
    gpio_num_t tx_gpio = GPIO_NUM_NC;
    gpio_num_t rx_gpio = GPIO_NUM_NC;
    Rate rate = Rate::Kbps125;
    bool auto_rx_rate = true;
    bool rx_invert = false;
    TxSpaceCallback on_tx_space = nullptr;
    void *on_tx_space_ctx = nullptr;
};

struct Frame {
    uint8_t data[PACKET_SIZE] = {};
    Rate rate = Rate::Kbps125;
};

struct Probe {
    uint16_t x = 0;  // 0..65535 -> [0.0f, 1.0f]
    uint16_t y = 0;
};

class Link final {
public:
    Link() = default;
    ~Link();

    Link(const Link &) = delete;
    Link &operator=(const Link &) = delete;

    [[nodiscard]] esp_err_t begin(const Config &cfg);
    void deinit();

    bool is_initialized() const { return tx_chan_ != nullptr && rx_chan_ != nullptr; }

    [[nodiscard]] esp_err_t enqueue_tx(const uint8_t data[PACKET_SIZE], TickType_t timeout = 0);
    uint8_t free_tx_slots() const;
    bool receive(Frame &out, TickType_t timeout);

    // L1-наведение: отправка и приём короткого зонда (X, Y) на текущей частоте канала
    [[nodiscard]] esp_err_t send_probe(uint16_t x, uint16_t y, uint8_t repeats = 1,
                                       TickType_t timeout = pdMS_TO_TICKS(50));
    bool receive_probe(Probe &out, TickType_t timeout);
    void flush_probes();

    uint32_t frames_ok() const { return frames_ok_.load(std::memory_order_relaxed); }
    uint32_t rx_overflows() const { return rx_overflows_.load(std::memory_order_relaxed); }
    uint32_t rx_queue_drops() const { return rx_queue_drops_.load(std::memory_order_relaxed); }

    void set_idle_carrier(bool enable);
    bool idle_carrier() const { return idle_carrier_.load(std::memory_order_relaxed); }

    bool has_signal(uint32_t max_age_ms = 500) const;
    void reset_signal_timer();

private:
    static constexpr size_t kRxDmaSymbols = 256;
    static constexpr size_t kRxRingSymbols = 4096;
    static constexpr size_t kRxRingMask = kRxRingSymbols - 1;

    struct TxSlot {
        uint8_t data[PACKET_SIZE];
    };

    static void rx_task_entry(void *arg);
    static void tx_task_entry(void *arg);

    void rx_task();
    void tx_task();
    [[nodiscard]] esp_err_t arm_receiver();

    static bool on_rx_done(rmt_channel_handle_t chan, const rmt_rx_done_event_data_t *event, void *user);
    static bool on_tx_done(rmt_channel_handle_t chan, const rmt_tx_done_event_data_t *event, void *user);

    Config cfg_{};
    rmt_channel_handle_t tx_chan_ = nullptr;
    rmt_channel_handle_t rx_chan_ = nullptr;
    rmt_encoder_handle_t encoder_ = nullptr;

    TaskHandle_t rx_task_handle_ = nullptr;
    TaskHandle_t tx_task_handle_ = nullptr;
    QueueHandle_t tx_slot_q_ = nullptr;
    QueueHandle_t rx_frame_q_ = nullptr;
    QueueHandle_t rx_probe_q_ = nullptr;
    SemaphoreHandle_t tx_mutex_ = nullptr;
    SemaphoreHandle_t tx_credits_ = nullptr;

    uint32_t tx_bit_ticks_ = 32;
    uint32_t idle_ticks_ = 4800;
    rmt_receive_config_t rx_cfg_ = {};
    rmt_symbol_word_t rx_dma_buf_[kRxDmaSymbols] = {};

    rmt_symbol_word_t rx_ring_[kRxRingSymbols] = {};
    std::atomic<uint32_t> rx_ring_head_{0};
    std::atomic<uint32_t> rx_ring_tail_{0};

    std::vector<uint8_t> tx_bits_;
    std::vector<rmt_symbol_word_t> tx_symbols_[2];

    std::atomic<uint32_t> frames_ok_{0};
    std::atomic<uint32_t> rx_overflows_{0};
    std::atomic<uint32_t> rx_queue_drops_{0};
    std::vector<rmt_symbol_word_t> idle_symbols_;
    std::atomic<bool> idle_carrier_{false};
    std::atomic<uint32_t> last_signal_tick_{0};
    std::atomic<bool> signal_seen_{false};
    std::atomic<bool> probe_pending_{false};
    std::atomic<bool> tx_data_mode_{false};
    std::atomic<uint32_t> tx_data_done_cnt_{0};
};

}  // namespace optical
