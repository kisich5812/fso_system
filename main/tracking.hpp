#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "GalvoSystem.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "optical_link.h"

namespace tracking {

// ============================ SX1262 (LoRa) ============================

struct LoraRxPacket {
    static constexpr size_t kMaxLen = 64;
    uint8_t data[kMaxLen] = {};
    uint8_t len = 0;
    int16_t rssi_dbm = 0;
    int8_t snr_db = 0;
};

class LoraRadio final {
public:
    struct Config {
        spi_host_device_t spi_host = SPI2_HOST;
        gpio_num_t mosi = GPIO_NUM_NC;
        gpio_num_t miso = GPIO_NUM_NC;
        gpio_num_t sclk = GPIO_NUM_NC;
        gpio_num_t cs = GPIO_NUM_NC;
        gpio_num_t rst = GPIO_NUM_NC;
        gpio_num_t busy = GPIO_NUM_NC;
        gpio_num_t dio1 = GPIO_NUM_NC;
        uint32_t spi_clock_hz = 4'000'000;
        uint32_t freq_hz = 868'900'000;  // 868 МГц (для 433 поменять на 433'000'000)
	uint16_t sync_word = 0xF454;     // Кастомное Sync Word SX1262 (формат 0xY4Z4)
        int8_t tx_power_dbm = 14;        // -9..+22 дБм
        bool use_dio3_tcxo = true;       // true для модулей E22 / Wio-SX1262 с TCXO
        bool use_dio2_rf_switch = true;
    };

    LoraRadio() = default;
    ~LoraRadio();

    LoraRadio(const LoraRadio &) = delete;
    LoraRadio &operator=(const LoraRadio &) = delete;

    [[nodiscard]] esp_err_t init(const Config &cfg);
    void deinit();

    bool is_ready() const { return spi_ != nullptr; }

    [[nodiscard]] esp_err_t send(const uint8_t *data, size_t len, uint32_t timeout_ms = 500);
    bool receive(LoraRxPacket &out, uint32_t timeout_ms);

    [[nodiscard]] esp_err_t set_standby();
    [[nodiscard]] esp_err_t start_rx();
    bool poll_rx(LoraRxPacket &out, uint32_t wait_ms = 0);

private:
    static constexpr size_t kMaxSpiBuf = 80;

    static void dio1_isr(void *arg);

    [[nodiscard]] esp_err_t wait_busy(uint32_t timeout_ms = 100);
    [[nodiscard]] esp_err_t spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len);
    [[nodiscard]] esp_err_t write_cmd(uint8_t opcode, const uint8_t *params, size_t len);
    [[nodiscard]] esp_err_t read_cmd(uint8_t opcode, uint8_t *out, size_t out_len);
    [[nodiscard]] esp_err_t set_packet_params(uint8_t payload_len);
    [[nodiscard]] esp_err_t get_irq_status(uint16_t &irq);
    [[nodiscard]] esp_err_t clear_irq(uint16_t mask);
    [[nodiscard]] esp_err_t start_rx_locked();

    Config cfg_{};
    spi_device_handle_t spi_ = nullptr;
    bool bus_owned_ = false;
    SemaphoreHandle_t dio1_sem_ = nullptr;
    SemaphoreHandle_t mutex_ = nullptr;

    uint8_t tx_buf_[kMaxSpiBuf] = {};
    uint8_t rx_buf_[kMaxSpiBuf] = {};
    bool rx_active_ = false;
};

// ============================ L1 Tracker FSM ============================

enum class TrackState : uint8_t {
    Idle = 0,
    ListenEther,
    WaitToBeFound,
    ScanPeer,
    Locked,
};

class TrackerFsm final {
public:
    struct Config {
        galvo::GalvoSystem *galvo = nullptr;
        LoraRadio *lora = nullptr;
        optical::Link *optical = nullptr;

        // Границы квадрата сканирования [0.0..1.0]
        float scan_min_x = 0.00f;
        float scan_max_x = 1.00f;
        float scan_min_y = 0.00f;
        float scan_max_y = 1.00f;

        // Фаза 1: непрерывный вертикальный меандр полосами с несущей 0xCC
        float meander_band_h = 0.05f;       // Высота полосы (~17 см на 10 м -> 20 полос)
        float meander_dx = 0.015f;          // Шаг между штрихами (~5.2 см на 10 м)
        uint16_t meander_stroke_pts = 5;    // Точек в одном штрихе (~17.5 мс на штрих)
        uint32_t meander_dwell_us = 3000;   // Выдержка на точке (мкс)
        uint32_t carrier_lag_us = 45'000;   // Компенсация задержки LoRa CarrierFound (мкс)

        // Фаза 2: быстрый локальный квадрат вокруг точки захвата (125-кбит зонды + горячее ядро)
        float local_half_size = 0.06f;      // Полуширина квадрата (итого 0.12 x 0.12)
        uint16_t local_grid_steps = 15;     // Сетка 15x15 (шаг ~0.0086, ~1.2 с на весь квадрат)
        uint32_t local_settle_us = 800;     // Успокоение + 0xCC перед пачкой зондов (мкс)
        uint8_t probes_per_point = 5;       // 5 зондов на точку -> выделяем ядро без ореола
        uint32_t scan_reply_wait_ms = 500;
        uint32_t lora_listen_ms = 2000;

        // Контроль потери оптического сигнала в Locked
        uint32_t signal_loss_ms = 600;
        uint32_t lock_grace_ms = 1500;
    };

    TrackerFsm() = default;
    ~TrackerFsm();

    TrackerFsm(const TrackerFsm &) = delete;
    TrackerFsm &operator=(const TrackerFsm &) = delete;

    [[nodiscard]] esp_err_t start(const Config &cfg);
    void stop();

    bool is_running() const { return task_ != nullptr; }
    TrackState state() const { return state_.load(std::memory_order_relaxed); }
    bool is_locked() const { return state() == TrackState::Locked; }

    void request_realign();

private:
    enum class LoraMsgType : uint8_t {
        FindMe = 0x01,
        SignalHit = 0x02,
        LockConfirm = 0x03,
        ScanDone = 0x04,
        SignalLost = 0x05,
        CarrierFound = 0x06,
    };

    struct HistPoint {
        float x;
        float y;
        int64_t ts_us;
    };

    struct CellHit {
        uint16_t x;
        uint16_t y;
        uint8_t count;
    };

    static constexpr size_t kHistSize = 64;
    static constexpr size_t kMaxCells = 256;

    static void task_entry(void *arg);
    void task_loop();

    void run_listen_ether();
    void run_wait_to_be_found();
    void run_scan_peer();
    bool sweep_meander(float &hit_x, float &hit_y);
    bool sweep_local_square_and_wait(float x0, float y0, uint16_t &out_x, uint16_t &out_y);
    void finish_scan_lock(float lock_x, float lock_y);
    void run_locked();
    void enter_locked();

    void send_lora_msg(LoraMsgType type, uint16_t arg1 = 0, uint16_t arg2 = 0, uint8_t flags = 0);
    bool parse_lora_msg(const LoraRxPacket &pkt, LoraMsgType &type, uint32_t &peer_id,
                        uint16_t &arg1, uint16_t &arg2, uint8_t &flags) const;

    static uint16_t norm_to_u16(float v);
    static float u16_to_norm(uint16_t v);

    Config cfg_{};
    TaskHandle_t task_ = nullptr;
    uint32_t node_id_ = 0;

    std::atomic<TrackState> state_{TrackState::Idle};
    std::atomic<bool> realign_req_{false};

    int64_t locked_since_us_ = 0;
    uint16_t scan_seq_ = 0;
    bool self_locked_ = false;  // Наш луч наведён на фотодиод соседа
    bool peer_locked_ = false;  // Луч соседа наведён на наш фотодиод

    HistPoint hist_[kHistSize] = {};
    CellHit cells_[kMaxCells] = {};
};

}  // namespace tracking
