#include <atomic>
#include <cinttypes>
#include <cstddef>
#include <cstdint>

#include "GalvoSystem.h"
#include "I2cBus.h"
#include "config.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "host_link.hpp"
#include "optical_link.h"
#include "tracking.hpp"

namespace {

constexpr const char *TAG = "fso_main";

// Настройки оптического тракта
constexpr optical::Rate kOpticalRate = optical::Rate::Kbps125;
constexpr bool kRxInvert = false;       // true, если приёмник выдаёт LOW на свет

// Настройки блока наведения L1
constexpr bool kEnableTracking = true;  // false — пропустить L1 и сразу гонять пакеты на столе
#ifdef FSO_HOST_USB_JTAG
constexpr host::ActivePort kHostPort = host::ActivePort::UsbJtag;
#else
constexpr host::ActivePort kHostPort = host::ActivePort::Uart0;  // CH343
#endif
constexpr uint32_t kLoraFreqHz = 868'000'000;
constexpr gpio_num_t kImuInt1Gpio = GPIO_NUM_NC;  // Укажи пин, если INT1 LSM6DS3 разведён

// Статические экземпляры (не на стеке задачи)
bus::I2cBus s_i2c;
galvo::GalvoSystem s_galvo;
tracking::ImuSensor s_imu;
tracking::LoraRadio s_lora;
tracking::TrackerFsm s_tracker;
optical::Link s_optical;
host::HostLink s_host;
std::atomic<bool> s_tracking_initializing{kEnableTracking};

host::LinkState on_host_link_state(void *)
{
    if (s_tracking_initializing.load(std::memory_order_acquire)) return host::LinkState::Searching;
    switch (s_tracker.state()) {
        case tracking::TrackState::Idle: return host::LinkState::TrackingDisabled;
        case tracking::TrackState::Locked: return host::LinkState::Locked;
        default: return host::LinkState::Searching;
    }
}

uint8_t on_host_tx_packet(const uint8_t *data, size_t len, uint32_t req_id, void *)
{
    if (len != optical::PACKET_SIZE) {
        ESP_LOGW(TAG, "TX_PACKET req=%" PRIu32 ": bad len=%u", req_id, static_cast<unsigned>(len));
        return s_optical.free_tx_slots();
    }

    // Если наведение активно, но лучи ещё не сведены — не мешаем зондам наведения
    if (on_host_link_state(nullptr) == host::LinkState::Searching) {
        ESP_LOGW(TAG, "TX_PACKET dropped: L1 not locked yet");
        return s_optical.free_tx_slots();
    }

    const esp_err_t err = s_optical.enqueue_tx(data, 0);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "TX buffer full (req=%" PRIu32 ")", req_id);
    } else {
        s_tracker.note_host_tx();
    }
    return s_optical.free_tx_slots();
}

uint8_t on_host_free_slots(void *)
{
    if (on_host_link_state(nullptr) == host::LinkState::Searching) {
        return 0;  // Пока наведение не завершено, держим ПК на паузе
    }
    return s_optical.free_tx_slots();
}

void on_optical_tx_space(uint8_t free_slots, void *)
{
    if (s_host.active_port() != host::ActivePort::None) {
        s_host.send_buffer_status(on_host_link_state(nullptr) == host::LinkState::Searching ? 0 : free_slots, 0);
    }
}

void optical_rx_bridge_task(void *)
{
    optical::Frame frame;
    uint32_t uart_drops = 0;
    uint32_t reported_queue_drops = 0;
    uint32_t reported_ring_overflows = 0;
    uint32_t reported_uart_drops = 0;
    int64_t next_report_at = 0;

    for (;;) {
        if (s_optical.receive(frame, pdMS_TO_TICKS(250))) {
            auto err = s_host.send_rx_packet(frame.data, optical::PACKET_SIZE);
            // Leave persistent loss to the end-to-end protocol instead of blocking RX indefinitely.
            if (err == ESP_ERR_TIMEOUT || err == ESP_FAIL) {
                err = s_host.send_rx_packet(frame.data, optical::PACKET_SIZE);
            }
            if (err != ESP_OK) ++uart_drops;
        }
        const auto queue_drops = s_optical.rx_queue_drops();
        const auto ring_overflows = s_optical.rx_overflows();
        if (s_host.active_port() != host::ActivePort::None &&
            (queue_drops != reported_queue_drops || ring_overflows != reported_ring_overflows ||
             uart_drops != reported_uart_drops) &&
            esp_timer_get_time() >= next_report_at) {
            ESP_LOGW(TAG, "RX losses (cumulative): queue=%" PRIu32 ", RMT ring=%" PRIu32 ", host=%" PRIu32,
                     queue_drops, ring_overflows, uart_drops);
            reported_queue_drops = queue_drops;
            reported_ring_overflows = ring_overflows;
            reported_uart_drops = uart_drops;
            next_report_at = esp_timer_get_time() + 1'000'000;
        }
    }
}

void init_tracking_subsystem()
{
    bus::I2cBus::Config i2c_cfg;
    i2c_cfg.port = I2C_NUM_0;
    i2c_cfg.sda_gpio = board::kSdaGpio;
    i2c_cfg.scl_gpio = board::kSclGpio;
    if (s_i2c.init(i2c_cfg) != ESP_OK) {
        ESP_LOGW(TAG, "I2C init failed -> tracking disabled");
        return;
    }

    galvo::GalvoSystem::Config galvo_cfg;
    galvo_cfg.x_dac_address = board::kDacAddressHigher;
    galvo_cfg.y_dac_address = board::kDacAddressLower;
    if (s_galvo.init(s_i2c, galvo_cfg) != ESP_OK) {
        ESP_LOGW(TAG, "GalvoSystem init failed -> tracking disabled");
        return;
    }

    tracking::ImuSensor::Config imu_cfg;
    imu_cfg.address = board::kLsm6ds3Address;
    imu_cfg.int1_gpio = kImuInt1Gpio;
    if (s_imu.init(s_i2c, imu_cfg) != ESP_OK) {
        ESP_LOGW(TAG, "LSM6DS3 init failed -> continuing without IMU stabilization");
    }

    tracking::LoraRadio::Config lora_cfg;
    lora_cfg.spi_host = board::kSpiHostId;
    lora_cfg.mosi = board::kPinMosi;
    lora_cfg.miso = board::kPinMiso;
    lora_cfg.sclk = board::kPinSclk;
    lora_cfg.cs = board::kPinCs;
    lora_cfg.rst = board::kPinRst;
    lora_cfg.busy = board::kPinBusy;
    lora_cfg.dio1 = board::kPinDio1;
    lora_cfg.freq_hz = kLoraFreqHz;
    if (s_lora.init(lora_cfg) != ESP_OK) {
        ESP_LOGW(TAG, "SX1262 LoRa init failed -> tracking disabled");
        return;
    }

    tracking::TrackerFsm::Config trk_cfg;
    trk_cfg.galvo = &s_galvo;
    trk_cfg.imu = s_imu.is_ready() ? &s_imu : nullptr;
    trk_cfg.lora = &s_lora;
    trk_cfg.optical = &s_optical;
    ESP_ERROR_CHECK(s_tracker.start(trk_cfg));
}

}  // namespace

extern "C" void app_main(void)
{
    // 1. Оптический тракт L2 (RMT TX/RX + 4-слотовый буфер + короткие зонды L1)
    optical::Config opt_cfg;
    opt_cfg.tx_gpio = board::kTxGpio;
    opt_cfg.rx_gpio = board::kRxGpio;
    opt_cfg.rate = kOpticalRate;
    opt_cfg.auto_rx_rate = true;
    opt_cfg.rx_invert = kRxInvert;
    opt_cfg.on_tx_space = &on_optical_tx_space;
    opt_cfg.on_tx_space_ctx = nullptr;
    ESP_ERROR_CHECK(s_optical.begin(opt_cfg));

    // 2. Мост принятых оптических пакетов на ПК
    BaseType_t ok = xTaskCreate(optical_rx_bridge_task, "opt_rx_bridge", 4096, nullptr, 7, nullptr);
    ESP_ERROR_CHECK(ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    // 3. Связь с ПК через выбранный порт.
    host::Config host_cfg;
    host_cfg.uart_baud_rate = host::kDefaultUartBaud;
    host_cfg.redirect_esp_log = true;
    host_cfg.port = kHostPort;
    host_cfg.on_tx_packet = &on_host_tx_packet;
    host_cfg.on_free_slots = &on_host_free_slots;
    host_cfg.on_link_state = &on_host_link_state;
    host_cfg.cb_ctx = nullptr;
    ESP_ERROR_CHECK(s_host.begin(host_cfg));

    // 4. Подсистема наведения L1 (I2C + Galvo + LSM6DS3 + SX1262)
    if (kEnableTracking) {
        init_tracking_subsystem();
    }
    s_tracking_initializing.store(false, std::memory_order_release);

    ESP_LOGI(TAG, "FSO station ready (TX=%d, RX=%d, rate=%u bps, tracking=%d)",
             static_cast<int>(board::kTxGpio),
             static_cast<int>(board::kRxGpio),
             static_cast<unsigned>(kOpticalRate),
             s_tracker.is_running() ? 1 : 0);
}
