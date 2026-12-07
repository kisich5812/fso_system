#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "GalvoSystem.h"
#include "I2cBus.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lsm6ds3_reg.h"
#include "optical_link.h"

namespace tracking {

// ============================ LSM6DS3 (IMU) ============================

struct ImuSample {
    float accel_mg[3] = {};   // X, Y, Z в милли-g
    float gyro_dps[3] = {};   // X, Y, Z в град/с
};

class ImuSensor final {
public:
    struct Config {
        uint8_t address = 0x6B;
        uint32_t scl_speed_hz = 400'000;
        int timeout_ms = 100;
        gpio_num_t int1_gpio = GPIO_NUM_NC;  // GPIO_NUM_NC, если INT1 не разведён
        uint8_t wakeup_threshold = 2;        // 1 LSB = FS_XL / 64 (~31 mg при ±2g)
    };

    ImuSensor() = default;
    ~ImuSensor();

    ImuSensor(const ImuSensor &) = delete;
    ImuSensor &operator=(const ImuSensor &) = delete;

    [[nodiscard]] esp_err_t init(const bus::I2cBus &i2c_bus, const Config &cfg);
    void deinit();

    bool is_ready() const { return dev_ != nullptr; }

    // Читает текущие показания акселерометра и гироскопа.
    [[nodiscard]] esp_err_t read_sample(ImuSample &out) const;

    // Проверяет событие сдвига (флаг прерывания INT1 и регистр WAKE_UP_SRC).
    bool consume_motion_event();

private:
    static int32_t i2c_write(void *handle, uint8_t reg, const uint8_t *data, uint16_t len);
    static int32_t i2c_read(void *handle, uint8_t reg, uint8_t *data, uint16_t len);
    static void delay_ms(uint32_t ms);
    static void int1_isr(void *arg);

    i2c_master_dev_handle_t dev_ = nullptr;
    stmdev_ctx_t ctx_{};
    int timeout_ms_ = 100;
    gpio_num_t int1_gpio_ = GPIO_NUM_NC;
    std::atomic<bool> motion_flag_{false};
};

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
        uint32_t freq_hz = 868'000'000;  // 868 МГц (для 433 поменять на 433'000'000)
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

    // Отправляет служебный пакет (до 64 байт) и ждёт TxDone.
    [[nodiscard]] esp_err_t send(const uint8_t *data, size_t len, uint32_t timeout_ms = 500);

    // Слушает эфир в течение timeout_ms. Возвращает true при приёме валидного пакета.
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

// Добавить в конец namespace tracking в main/tracking.hpp:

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
        ImuSensor *imu = nullptr;
        LoraRadio *lora = nullptr;
        optical::Link *optical = nullptr;

        // Границы квадрата сканирования в нормализованных координатах [0.0..1.0]
        float scan_min_x = 0.25f;
        float scan_max_x = 0.75f;
        float scan_min_y = 0.25f;
        float scan_max_y = 0.75f;
        uint16_t grid_steps = 21;       // Сетка 21x21 = 441 точка
        uint32_t settle_ms = 3;         // Задержка успокоения зеркал после шага
        uint32_t lora_listen_ms = 2000; // Первичное прослушивание эфира при старте

        // Калибровка компенсации сдвига по гироскопу (подбирается на стенде):
        // сколько нормализованных единиц ЦАП приходится на 1 градус поворота корпуса
        float deg_to_galvo_x = -0.015f;
        float deg_to_galvo_y = -0.015f;
        float max_imu_corr_deg = 5.0f;  // Свыше этого угла -> повторное наведение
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

    // Можно дёрнуть с верхнего уровня при длительной потере пакетов
    void request_realign();
    void note_host_tx() { host_tx_seen_.store(true, std::memory_order_relaxed); }

private:
    enum class LoraMsgType : uint8_t {
        FindMe = 0x01,
        SignalHit = 0x02,
        LockConfirm = 0x03,
        ShiftAlert = 0x04,
        SignalLost = 0x05,
    };

    static void task_entry(void *arg);
    void task_loop();

    void run_listen_ether();
    void run_wait_to_be_found();
    void run_scan_peer();
    void run_locked();
    void enter_locked();

    void handle_imu_shift();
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
    std::atomic<bool> host_tx_seen_{false};
    uint32_t observed_rx_frames_ = 0;
    int64_t optical_rx_deadline_ = 0;

    bool self_locked_ = false;  // Наш луч наведён на фотодиод соседа
    bool peer_locked_ = false;  // Луч соседа наведён на наш фотодиод
};

}  // namespace tracking
