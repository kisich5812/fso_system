#include "tracking.hpp"

#include <algorithm>
#include <cstring>
#include <cmath>

#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

namespace tracking {
namespace {

constexpr const char *TAG = "tracking";

// Опкоды SX1262
constexpr uint8_t kCmdSetSleep = 0x84;
constexpr uint8_t kCmdSetStandby = 0x80;
constexpr uint8_t kCmdSetTx = 0x83;
constexpr uint8_t kCmdSetRx = 0x82;
constexpr uint8_t kCmdSetPacketType = 0x8A;
constexpr uint8_t kCmdSetRfFrequency = 0x86;
constexpr uint8_t kCmdSetPaConfig = 0x95;
constexpr uint8_t kCmdSetTxParams = 0x8E;
constexpr uint8_t kCmdSetBufferBaseAddr = 0x8F;
constexpr uint8_t kCmdSetModulationParams = 0x8B;
constexpr uint8_t kCmdSetPacketParams = 0x8C;
constexpr uint8_t kCmdSetDioIrqParams = 0x08;
constexpr uint8_t kCmdGetIrqStatus = 0x12;
constexpr uint8_t kCmdClearIrqStatus = 0x02;
constexpr uint8_t kCmdGetRxBufferStatus = 0x13;
constexpr uint8_t kCmdGetPacketStatus = 0x14;
constexpr uint8_t kCmdWriteBuffer = 0x0E;
constexpr uint8_t kCmdReadBuffer = 0x1E;
constexpr uint8_t kCmdCalibrate = 0x89;
constexpr uint8_t kCmdCalibrateImage = 0x98;
constexpr uint8_t kCmdSetRegulatorMode = 0x96;
constexpr uint8_t kCmdSetDio2RfSwitch = 0x9D;
constexpr uint8_t kCmdSetDio3Tcxo = 0x97;

// Биты IRQ SX1262
constexpr uint16_t kIrqTxDone = 1U << 0;
constexpr uint16_t kIrqRxDone = 1U << 1;
constexpr uint16_t kIrqCrcErr = 1U << 6;
constexpr uint16_t kIrqTimeout = 1U << 9;
constexpr uint16_t kIrqAll = 0x03FF;

// Адреса буфера в SX1262
constexpr uint8_t kTxBaseAddr = 0x00;
constexpr uint8_t kRxBaseAddr = 0x80;

esp_err_t ensure_gpio_isr_service()
{
    esp_err_t err = gpio_install_isr_service(0);
    return (err == ESP_ERR_INVALID_STATE) ? ESP_OK : err;
}

}  // namespace

// ============================ LoraRadio (SX1262) ============================

LoraRadio::~LoraRadio()
{
    deinit();
}

void IRAM_ATTR LoraRadio::dio1_isr(void *arg)
{
    auto *self = static_cast<LoraRadio *>(arg);
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(self->dio1_sem_, &woken);
    if (woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

esp_err_t LoraRadio::wait_busy(uint32_t timeout_ms)
{
    const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000LL;
    while (gpio_get_level(cfg_.busy) != 0) {
        if (esp_timer_get_time() >= deadline) {
            return ESP_ERR_TIMEOUT;
        }
        esp_rom_delay_us(20);
    }
    return ESP_OK;
}

esp_err_t LoraRadio::spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    ESP_RETURN_ON_ERROR(wait_busy(), TAG, "SX1262 BUSY timeout");
    spi_transaction_t t = {};
    t.length = len * 8;
    t.tx_buffer = tx;
    t.rx_buffer = rx;
    return spi_device_polling_transmit(spi_, &t);
}

esp_err_t LoraRadio::write_cmd(uint8_t opcode, const uint8_t *params, size_t len)
{
    if (len + 1 > kMaxSpiBuf) {
        return ESP_ERR_INVALID_ARG;
    }
    tx_buf_[0] = opcode;
    if (len > 0 && params != nullptr) {
        std::memcpy(&tx_buf_[1], params, len);
    }
    return spi_transfer(tx_buf_, nullptr, len + 1);
}

esp_err_t LoraRadio::read_cmd(uint8_t opcode, uint8_t *out, size_t out_len)
{
    if (out_len + 2 > kMaxSpiBuf) {
        return ESP_ERR_INVALID_ARG;
    }
    std::memset(tx_buf_, 0, out_len + 2);
    tx_buf_[0] = opcode;
    ESP_RETURN_ON_ERROR(spi_transfer(tx_buf_, rx_buf_, out_len + 2), TAG, "SX1262 read_cmd failed");
    std::memcpy(out, &rx_buf_[2], out_len);
    return ESP_OK;
}

esp_err_t LoraRadio::set_packet_params(uint8_t payload_len)
{
    const uint8_t params[6] = {
        0x00, 0x08,   // Преамбула 8 символов
        0x00,         // Explicit header
        payload_len,  // Длина полезной нагрузки
        0x01,         // CRC включён
        0x00,         // Стандартная полярность IQ
    };
    return write_cmd(kCmdSetPacketParams, params, sizeof(params));
}

esp_err_t LoraRadio::get_irq_status(uint16_t &irq)
{
    uint8_t raw[2] = {};
    ESP_RETURN_ON_ERROR(read_cmd(kCmdGetIrqStatus, raw, sizeof(raw)), TAG, "GetIrqStatus failed");
    irq = static_cast<uint16_t>((static_cast<uint16_t>(raw[0]) << 8) | raw[1]);
    return ESP_OK;
}

esp_err_t LoraRadio::clear_irq(uint16_t mask)
{
    const uint8_t p[2] = {
        static_cast<uint8_t>((mask >> 8) & 0xFFU),
        static_cast<uint8_t>(mask & 0xFFU),
    };
    return write_cmd(kCmdClearIrqStatus, p, sizeof(p));
}

esp_err_t LoraRadio::init(const Config &cfg)
{
    ESP_RETURN_ON_FALSE(cfg.cs != GPIO_NUM_NC && cfg.rst != GPIO_NUM_NC &&
                            cfg.busy != GPIO_NUM_NC && cfg.dio1 != GPIO_NUM_NC,
                        ESP_ERR_INVALID_ARG, TAG, "Invalid SX1262 GPIO config");
    deinit();
    cfg_ = cfg;

    dio1_sem_ = xSemaphoreCreateBinary();
    mutex_ = xSemaphoreCreateMutex();
    if (!dio1_sem_ || !mutex_) {
        deinit();
        return ESP_ERR_NO_MEM;
    }

    // Пины RST (выход), BUSY (вход), DIO1 (вход с прерыванием по фронту)
    gpio_config_t rst_io = {};
    rst_io.pin_bit_mask = 1ULL << static_cast<uint32_t>(cfg_.rst);
    rst_io.mode = GPIO_MODE_OUTPUT;
    ESP_RETURN_ON_ERROR(gpio_config(&rst_io), TAG, "RST gpio_config failed");

    gpio_config_t busy_io = {};
    busy_io.pin_bit_mask = 1ULL << static_cast<uint32_t>(cfg_.busy);
    busy_io.mode = GPIO_MODE_INPUT;
    ESP_RETURN_ON_ERROR(gpio_config(&busy_io), TAG, "BUSY gpio_config failed");

    gpio_config_t dio1_io = {};
    dio1_io.pin_bit_mask = 1ULL << static_cast<uint32_t>(cfg_.dio1);
    dio1_io.mode = GPIO_MODE_INPUT;
    dio1_io.pull_down_en = GPIO_PULLDOWN_ENABLE;
    dio1_io.intr_type = GPIO_INTR_POSEDGE;
    ESP_RETURN_ON_ERROR(gpio_config(&dio1_io), TAG, "DIO1 gpio_config failed");

    ESP_RETURN_ON_ERROR(ensure_gpio_isr_service(), TAG, "GPIO ISR service failed");
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(cfg_.dio1, &LoraRadio::dio1_isr, this),
                        TAG, "DIO1 isr add failed");

    // SPI шина и устройство
    spi_bus_config_t bus_cfg = {};
    bus_cfg.mosi_io_num = cfg_.mosi;
    bus_cfg.miso_io_num = cfg_.miso;
    bus_cfg.sclk_io_num = cfg_.sclk;
    bus_cfg.quadwp_io_num = -1;
    bus_cfg.quadhd_io_num = -1;
    bus_cfg.max_transfer_sz = kMaxSpiBuf;

    esp_err_t bus_err = spi_bus_initialize(cfg_.spi_host, &bus_cfg, SPI_DMA_CH_AUTO);
    if (bus_err == ESP_OK) {
        bus_owned_ = true;
    } else if (bus_err != ESP_ERR_INVALID_STATE) {
        deinit();
        return bus_err;
    }

    spi_device_interface_config_t dev_cfg = {};
    dev_cfg.clock_speed_hz = static_cast<int>(cfg_.spi_clock_hz);
    dev_cfg.mode = 0;
    dev_cfg.spics_io_num = cfg_.cs;
    dev_cfg.queue_size = 1;
    esp_err_t err = spi_bus_add_device(cfg_.spi_host, &dev_cfg, &spi_);
    if (err != ESP_OK) {
        deinit();
        return err;
    }

    // Аппаратный сброс SX1262
    gpio_set_level(cfg_.rst, 0);
    vTaskDelay(pdMS_TO_TICKS(5));
    gpio_set_level(cfg_.rst, 1);
    vTaskDelay(pdMS_TO_TICKS(15));
    ESP_RETURN_ON_ERROR(wait_busy(200), TAG, "SX1262 did not wake after reset");

    // 1. Standby RC + регулятор DC-DC
    const uint8_t stdby_rc = 0x00;
    ESP_RETURN_ON_ERROR(write_cmd(kCmdSetStandby, &stdby_rc, 1), TAG, "SetStandby failed");

    const uint8_t reg_dcdc = 0x01;
    ESP_RETURN_ON_ERROR(write_cmd(kCmdSetRegulatorMode, &reg_dcdc, 1), TAG, "SetRegulatorMode failed");
    // 2. Опциональные DIO2 (RF switch) и DIO3 (TCXO 1.8В, задержка 5 мс)
    if (cfg_.use_dio2_rf_switch) {
        const uint8_t en = 0x01;
        ESP_RETURN_ON_ERROR(write_cmd(kCmdSetDio2RfSwitch, &en, 1), TAG, "SetDio2RfSwitch failed");
    }
    if (cfg_.use_dio3_tcxo) {
        const uint8_t tcxo[4] = {0x02, 0x00, 0x01, 0x40};  // 1.8V, 320 * 15.625us = 5ms
        ESP_RETURN_ON_ERROR(write_cmd(kCmdSetDio3Tcxo, tcxo, sizeof(tcxo)), TAG, "SetDio3Tcxo failed");
        const uint8_t cal_all = 0x7F;
        ESP_RETURN_ON_ERROR(write_cmd(kCmdCalibrate, &cal_all, 1), TAG, "Calibrate failed");
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    // 3. Калибровка зеркального канала под диапазон частот
    uint8_t cal_img[2] = {0xD7, 0xDB};  // 863-870 МГц по умолчанию
    if (cfg_.freq_hz < 450'000'000) {
        cal_img[0] = 0x6B;
        cal_img[1] = 0x6F;  // 430-440 МГц
    } else if (cfg_.freq_hz > 900'000'000) {
        cal_img[0] = 0xE1;
        cal_img[1] = 0xE9;  // 902-928 МГц
    }
    ESP_RETURN_ON_ERROR(write_cmd(kCmdCalibrateImage, cal_img, sizeof(cal_img)), TAG, "CalibrateImage failed");

    // 4. Режим LoRa + частота
    const uint8_t pkt_lora = 0x01;
    ESP_RETURN_ON_ERROR(write_cmd(kCmdSetPacketType, &pkt_lora, 1), TAG, "SetPacketType failed");

    const uint32_t rf_reg = static_cast<uint32_t>(
        (static_cast<uint64_t>(cfg_.freq_hz) << 25) / 32'000'000ULL);
    const uint8_t rf_bytes[4] = {
        static_cast<uint8_t>((rf_reg >> 24) & 0xFFU),
        static_cast<uint8_t>((rf_reg >> 16) & 0xFFU),
        static_cast<uint8_t>((rf_reg >> 8) & 0xFFU),
        static_cast<uint8_t>(rf_reg & 0xFFU),
    };
    ESP_RETURN_ON_ERROR(write_cmd(kCmdSetRfFrequency, rf_bytes, sizeof(rf_bytes)), TAG, "SetRfFrequency failed");

    // 5. Усилитель мощности (SX1262) и мощность TX
    const int8_t pwr = std::clamp<int8_t>(cfg_.tx_power_dbm, -9, 22);
    uint8_t pa[4];
    if (pwr > 14) {
        pa[0] = 0x04; pa[1] = 0x07; pa[2] = 0x00; pa[3] = 0x01;  // до +22 дБм
    } else {
        pa[0] = 0x02; pa[1] = 0x02; pa[2] = 0x00; pa[3] = 0x01;  // до +14 дБм
    }
    ESP_RETURN_ON_ERROR(write_cmd(kCmdSetPaConfig, pa, sizeof(pa)), TAG, "SetPaConfig failed");

    const uint8_t tx_params[2] = {static_cast<uint8_t>(pwr), 0x04};  // ramp 200 us
    ESP_RETURN_ON_ERROR(write_cmd(kCmdSetTxParams, tx_params, sizeof(tx_params)), TAG, "SetTxParams failed");

    // 6. Адреса буферов, модуляция (SF7, BW 250 кГц, CR 4/5 — быстрый отклик при наведении)
    const uint8_t buf_base[2] = {kTxBaseAddr, kRxBaseAddr};
    ESP_RETURN_ON_ERROR(write_cmd(kCmdSetBufferBaseAddr, buf_base, sizeof(buf_base)), TAG, "SetBufferBase failed");

    const uint8_t mod_params[4] = {
        0x07,  // SF7
        0x05,  // BW 250 кГц (0x04 = 125 кГц)
        0x01,  // CR 4/5
        0x00,  // LDRO выкл
    };
    ESP_RETURN_ON_ERROR(write_cmd(kCmdSetModulationParams, mod_params, sizeof(mod_params)), TAG, "SetModParams failed");
    ESP_RETURN_ON_ERROR(set_packet_params(LoraRxPacket::kMaxLen), TAG, "SetPacketParams failed");

    // 7. Маршрутизация прерываний на DIO1
    const uint16_t mask = kIrqTxDone | kIrqRxDone | kIrqCrcErr | kIrqTimeout;
    const uint8_t irq_cfg[8] = {
        static_cast<uint8_t>(mask >> 8), static_cast<uint8_t>(mask & 0xFFU),  // irqMask
        static_cast<uint8_t>(mask >> 8), static_cast<uint8_t>(mask & 0xFFU),  // dio1Mask
        0x00, 0x00,                                                           // dio2Mask
        0x00, 0x00,                                                           // dio3Mask
    };
    ESP_RETURN_ON_ERROR(write_cmd(kCmdSetDioIrqParams, irq_cfg, sizeof(irq_cfg)), TAG, "SetDioIrqParams failed");
    ESP_RETURN_ON_ERROR(clear_irq(kIrqAll), TAG, "ClearIrq failed");

    ESP_LOGI(TAG, "SX1262 ready (freq=%u Hz, pwr=%d dBm, SF7/BW250)",
             static_cast<unsigned>(cfg_.freq_hz), static_cast<int>(pwr));
    return ESP_OK;
}

esp_err_t LoraRadio::set_standby()
{
    ESP_RETURN_ON_FALSE(spi_ != nullptr, ESP_ERR_INVALID_STATE, TAG, "SX1262 not initialized");
    rx_active_ = false;
    const uint8_t stdby_rc = 0x00;
    return write_cmd(kCmdSetStandby, &stdby_rc, 1);
}

esp_err_t LoraRadio::send(const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(spi_ != nullptr, ESP_ERR_INVALID_STATE, TAG, "SX1262 not initialized");
    ESP_RETURN_ON_FALSE(data != nullptr && len > 0 && len <= LoraRxPacket::kMaxLen,
                        ESP_ERR_INVALID_ARG, TAG, "Invalid LoRa TX len");

    if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    esp_err_t err = set_standby();
    if (err == ESP_OK) {
        err = clear_irq(kIrqAll);
        xSemaphoreTake(dio1_sem_, 0);
    }
    if (err == ESP_OK) {
        err = set_packet_params(static_cast<uint8_t>(len));
    }
    if (err == ESP_OK) {
        tx_buf_[0] = kCmdWriteBuffer;
        tx_buf_[1] = kTxBaseAddr;
        std::memcpy(&tx_buf_[2], data, len);
        err = spi_transfer(tx_buf_, nullptr, len + 2);
    }
    if (err == ESP_OK) {
        // Аппаратный таймаут TX (1 тик = 15.625 мкс => 64 тика/мс)
        const uint32_t hw_to = std::min<uint32_t>(timeout_ms * 64U, 0x00FFFFFEU);
        const uint8_t p[3] = {
            static_cast<uint8_t>((hw_to >> 16) & 0xFFU),
            static_cast<uint8_t>((hw_to >> 8) & 0xFFU),
            static_cast<uint8_t>(hw_to & 0xFFU),
        };
        err = write_cmd(kCmdSetTx, p, sizeof(p));
    }
    if (err == ESP_OK) {
        if (xSemaphoreTake(dio1_sem_, pdMS_TO_TICKS(timeout_ms + 50)) != pdTRUE) {
            (void)set_standby();
            err = ESP_ERR_TIMEOUT;
        } else {
            uint16_t irq = 0;
            err = get_irq_status(irq);
            (void)clear_irq(kIrqAll);
            if (err == ESP_OK) {
                err = (irq & kIrqTxDone) ? ESP_OK : ESP_ERR_TIMEOUT;
            }
        }
    }

    xSemaphoreGive(mutex_);
    return err;
}

bool LoraRadio::receive(LoraRxPacket &out, uint32_t timeout_ms)
{
    if (spi_ == nullptr || xSemaphoreTake(mutex_, pdMS_TO_TICKS(100)) != pdTRUE) {
        return false;
    }

    bool got_packet = false;
    do {
        if (set_standby() != ESP_OK || clear_irq(kIrqAll) != ESP_OK) {
            break;
        }
        xSemaphoreTake(dio1_sem_, 0);

        if (set_packet_params(LoraRxPacket::kMaxLen) != ESP_OK) {
            break;
        }

        // Непрерывный RX в радиочипе, окно ожидания ограничиваем семафором FreeRTOS
        const uint8_t rx_cont[3] = {0xFF, 0xFF, 0xFF};
        if (write_cmd(kCmdSetRx, rx_cont, sizeof(rx_cont)) != ESP_OK) {
            break;
        }

	if (xSemaphoreTake(dio1_sem_, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
            (void)set_standby();
            break;
        }

        uint16_t irq = 0;
        if (get_irq_status(irq) != ESP_OK) {
            (void)set_standby();
            break;
        }
        (void)clear_irq(kIrqAll);
        (void)set_standby();

        if ((irq & kIrqRxDone) == 0 || (irq & kIrqCrcErr) != 0) {
            break;
        }

        uint8_t rx_stat[2] = {};
        if (read_cmd(kCmdGetRxBufferStatus, rx_stat, sizeof(rx_stat)) != ESP_OK) {
            break;
        }
        const uint8_t payload_len = rx_stat[0];
        const uint8_t start_ptr = rx_stat[1];
        if (payload_len == 0 || payload_len > LoraRxPacket::kMaxLen) {
            break;
        }

        std::memset(tx_buf_, 0, static_cast<size_t>(payload_len) + 3);
        tx_buf_[0] = kCmdReadBuffer;
        tx_buf_[1] = start_ptr;
        tx_buf_[2] = 0x00;  // NOP
        if (spi_transfer(tx_buf_, rx_buf_, static_cast<size_t>(payload_len) + 3) != ESP_OK) {
            break;
        }
        std::memcpy(out.data, &rx_buf_[3], payload_len);
        out.len = payload_len;

        uint8_t pkt_stat[3] = {};
        if (read_cmd(kCmdGetPacketStatus, pkt_stat, sizeof(pkt_stat)) == ESP_OK) {
            out.rssi_dbm = -static_cast<int16_t>(pkt_stat[0]) / 2;
            out.snr_db = static_cast<int8_t>(pkt_stat[1]) / 4;
        }
        got_packet = true;
    } while (false);

    xSemaphoreGive(mutex_);
    return got_packet;
}

esp_err_t LoraRadio::start_rx_locked()
{
    ESP_RETURN_ON_ERROR(set_standby(), TAG, "start_rx standby failed");
    ESP_RETURN_ON_ERROR(clear_irq(kIrqAll), TAG, "start_rx clear_irq failed");
    xSemaphoreTake(dio1_sem_, 0);
    ESP_RETURN_ON_ERROR(set_packet_params(LoraRxPacket::kMaxLen), TAG, "start_rx pkt_params failed");

    const uint8_t rx_cont[3] = {0xFF, 0xFF, 0xFF};
    ESP_RETURN_ON_ERROR(write_cmd(kCmdSetRx, rx_cont, sizeof(rx_cont)), TAG, "start_rx SetRx failed");
    rx_active_ = true;
    return ESP_OK;
}

esp_err_t LoraRadio::start_rx()
{
    ESP_RETURN_ON_FALSE(spi_ != nullptr, ESP_ERR_INVALID_STATE, TAG, "SX1262 not initialized");
    if (xSemaphoreTake(mutex_, pdMS_TO_TICKS(100)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    const esp_err_t err = start_rx_locked();
    xSemaphoreGive(mutex_);
    return err;
}

bool LoraRadio::poll_rx(LoraRxPacket &out, uint32_t wait_ms)
{
    if (spi_ == nullptr || xSemaphoreTake(mutex_, pdMS_TO_TICKS(100)) != pdTRUE) {
        return false;
    }

    bool got_packet = false;
    do {
        if (!rx_active_ && start_rx_locked() != ESP_OK) {
            break;
        }

        // Если пакет ещё не дошёл — НЕ уходим в standby, оставляем SX1262 дослушивать эфир
        if (xSemaphoreTake(dio1_sem_, pdMS_TO_TICKS(wait_ms)) != pdTRUE) {
            break;
        }

        uint16_t irq = 0;
        if (get_irq_status(irq) != ESP_OK) {
            rx_active_ = false;
            break;
        }
        (void)clear_irq(kIrqAll);

        if ((irq & kIrqRxDone) == 0 || (irq & kIrqCrcErr) != 0) {
            break;
        }

        uint8_t rx_stat[2] = {};
        if (read_cmd(kCmdGetRxBufferStatus, rx_stat, sizeof(rx_stat)) != ESP_OK) {
            rx_active_ = false;
            break;
        }
        const uint8_t payload_len = rx_stat[0];
        const uint8_t start_ptr = rx_stat[1];
        if (payload_len == 0 || payload_len > LoraRxPacket::kMaxLen) {
            break;
        }

        std::memset(tx_buf_, 0, static_cast<size_t>(payload_len) + 3);
        tx_buf_[0] = kCmdReadBuffer;
        tx_buf_[1] = start_ptr;
        tx_buf_[2] = 0x00;
        if (spi_transfer(tx_buf_, rx_buf_, static_cast<size_t>(payload_len) + 3) != ESP_OK) {
            rx_active_ = false;
            break;
        }
        std::memcpy(out.data, &rx_buf_[3], payload_len);
        out.len = payload_len;

        uint8_t pkt_stat[3] = {};
        if (read_cmd(kCmdGetPacketStatus, pkt_stat, sizeof(pkt_stat)) == ESP_OK) {
            out.rssi_dbm = -static_cast<int16_t>(pkt_stat[0]) / 2;
            out.snr_db = static_cast<int8_t>(pkt_stat[1]) / 4;
        }
        got_packet = true;
    } while (false);

    xSemaphoreGive(mutex_);
    return got_packet;
}

void LoraRadio::deinit()
{
    if (cfg_.dio1 != GPIO_NUM_NC && dio1_sem_ != nullptr) {
        gpio_isr_handler_remove(cfg_.dio1);
    }
    if (spi_ != nullptr) {
        spi_bus_remove_device(spi_);
        spi_ = nullptr;
    }
    if (bus_owned_) {
        spi_bus_free(cfg_.spi_host);
        bus_owned_ = false;
    }
    if (dio1_sem_ != nullptr) {
        vSemaphoreDelete(dio1_sem_);
        dio1_sem_ = nullptr;
    }
    if (mutex_ != nullptr) {
        vSemaphoreDelete(mutex_);
        mutex_ = nullptr;
    }
    rx_active_ = false;
}

// ============================ TrackerFsm ============================

namespace {

constexpr uint8_t kLoraMagic = 0xF5;
constexpr size_t kLoraFrameSize = 11;  // [magic:1][type:1][node_id:4][arg1:2][arg2:2][flags:1]

void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = static_cast<uint8_t>((v >> 24) & 0xFFU);
    p[1] = static_cast<uint8_t>((v >> 16) & 0xFFU);
    p[2] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    p[3] = static_cast<uint8_t>(v & 0xFFU);
}

uint32_t get_u32(const uint8_t *p)
{
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) |
           static_cast<uint32_t>(p[3]);
}

void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = static_cast<uint8_t>((v >> 8) & 0xFFU);
    p[1] = static_cast<uint8_t>(v & 0xFFU);
}

uint16_t get_u16(const uint8_t *p)
{
    return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

}  // namespace

TrackerFsm::~TrackerFsm()
{
    stop();
}

uint16_t TrackerFsm::norm_to_u16(float v)
{
    const float clamped = std::clamp(v, 0.0f, 1.0f);
    return static_cast<uint16_t>(std::lround(clamped * 65535.0f));
}

float TrackerFsm::u16_to_norm(uint16_t v)
{
    return static_cast<float>(v) / 65535.0f;
}

esp_err_t TrackerFsm::start(const Config &cfg)
{
    ESP_RETURN_ON_FALSE(cfg.galvo != nullptr && cfg.lora != nullptr && cfg.optical != nullptr,
                        ESP_ERR_INVALID_ARG, TAG, "TrackerFsm missing required peripherals");
    stop();
    cfg_ = cfg;

    // Уникальный ID узла из заводского MAC ESP32-S3 (нужен для разрешения коллизий при старте)
    uint8_t mac[6] = {};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    node_id_ = (static_cast<uint32_t>(mac[2]) << 24) |
               (static_cast<uint32_t>(mac[3]) << 16) |
               (static_cast<uint32_t>(mac[4]) << 8) |
               static_cast<uint32_t>(mac[5]);

    self_locked_ = false;
    peer_locked_ = false;
    scan_seq_ = 0;
    realign_req_.store(false, std::memory_order_relaxed);
    state_.store(TrackState::ListenEther, std::memory_order_relaxed);

    if (xTaskCreatePinnedToCore(task_entry, "l1_tracker", 4096, this, 6, &task_, 0) != pdPASS) {
        state_.store(TrackState::Idle, std::memory_order_relaxed);
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "TrackerFsm started (node_id=0x%08lX)", static_cast<unsigned long>(node_id_));
    return ESP_OK;
}

void TrackerFsm::stop()
{
    if (task_ != nullptr) {
        vTaskDelete(task_);
        task_ = nullptr;
    }
    if (cfg_.optical != nullptr) {
        cfg_.optical->set_idle_carrier(false);
    }
    state_.store(TrackState::Idle, std::memory_order_relaxed);
}

void TrackerFsm::request_realign()
{
    realign_req_.store(true, std::memory_order_release);
}

void TrackerFsm::send_lora_msg(LoraMsgType type, uint16_t arg1, uint16_t arg2, uint8_t flags)
{
    uint8_t buf[kLoraFrameSize];
    buf[0] = kLoraMagic;
    buf[1] = static_cast<uint8_t>(type);
    put_u32(&buf[2], node_id_);
    put_u16(&buf[6], arg1);
    put_u16(&buf[8], arg2);
    buf[10] = flags;
    (void)cfg_.lora->send(buf, sizeof(buf), 250);
}

bool TrackerFsm::parse_lora_msg(const LoraRxPacket &pkt, LoraMsgType &type, uint32_t &peer_id,
                                uint16_t &arg1, uint16_t &arg2, uint8_t &flags) const
{
    if (pkt.len != kLoraFrameSize || pkt.data[0] != kLoraMagic) {
        return false;
    }
    peer_id = get_u32(&pkt.data[2]);
    if (peer_id == node_id_) {
        return false;
    }
    type = static_cast<LoraMsgType>(pkt.data[1]);
    arg1 = get_u16(&pkt.data[6]);
    arg2 = get_u16(&pkt.data[8]);
    flags = pkt.data[10];
    return true;
}

void TrackerFsm::task_entry(void *arg)
{
    static_cast<TrackerFsm *>(arg)->task_loop();
}

void TrackerFsm::task_loop()
{
    for (;;) {
        if (realign_req_.exchange(false, std::memory_order_acq_rel)) {
            ESP_LOGW(TAG, "Realignment requested -> notifying peer and restarting L1");
            self_locked_ = false;
            peer_locked_ = false;
            send_lora_msg(LoraMsgType::SignalLost);
            state_.store(TrackState::ListenEther, std::memory_order_relaxed);
        }

        switch (state_.load(std::memory_order_relaxed)) {
            case TrackState::ListenEther:
                run_listen_ether();
                break;
            case TrackState::WaitToBeFound:
                run_wait_to_be_found();
                break;
            case TrackState::ScanPeer:
                run_scan_peer();
                break;
            case TrackState::Locked:
                run_locked();
                break;
            case TrackState::Idle:
            default:
                vTaskDelay(pdMS_TO_TICKS(50));
                break;
        }
    }
}

void TrackerFsm::run_listen_ether()
{
    cfg_.optical->set_idle_carrier(false);
    // Разброс окна прослушивания по node_id, чтобы две платы не стартовали синхронно
    const uint32_t jitter_ms = (node_id_ & 0x1FFU);
    const uint32_t listen_ms = cfg_.lora_listen_ms + jitter_ms;
    ESP_LOGI(TAG, "L1: listening LoRa ether (%u ms)...", static_cast<unsigned>(listen_ms));

    const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(listen_ms) * 1000LL;
    LoraRxPacket pkt;
    while (esp_timer_get_time() < deadline) {
        const uint32_t remain_ms = static_cast<uint32_t>((deadline - esp_timer_get_time()) / 1000LL);
        if (remain_ms == 0) {
            break;
        }
        if (cfg_.lora->receive(pkt, std::min<uint32_t>(remain_ms, 200))) {
            LoraMsgType type;
            uint32_t peer_id = 0;
            uint16_t a1 = 0, a2 = 0;
            uint8_t fl = 0;
            if (parse_lora_msg(pkt, type, peer_id, a1, a2, fl)) {
                if (type == LoraMsgType::FindMe) {
                    ESP_LOGI(TAG, "L1: heard FIND_ME from 0x%08lX -> starting scan",
                             static_cast<unsigned long>(peer_id));
                    state_.store(TrackState::ScanPeer, std::memory_order_relaxed);
                    return;
                }
            }
        }
    }

    ESP_LOGI(TAG, "L1: ether quiet -> broadcasting FIND_ME");
    cfg_.optical->flush_probes();
    state_.store(TrackState::WaitToBeFound, std::memory_order_relaxed);
}

void TrackerFsm::run_wait_to_be_found()
{
    cfg_.optical->set_idle_carrier(false);
    cfg_.optical->reset_signal_timer();
    const uint8_t find_flags = self_locked_ ? 1U : 0U;

    uint64_t sum_x = 0;
    uint64_t sum_y = 0;
    uint32_t hit_count = 0;
    bool carrier_reported = false;

    bool has_last_reply = false;
    uint16_t last_reply_seq = 0;
    uint16_t last_reply_x = 0;
    uint16_t last_reply_y = 0;

    // Лёгкий разброс периода FindMe по node_id, чтобы две станции не сталкивались в эфире
    const int64_t findme_period_us = 500'000LL + static_cast<int64_t>(node_id_ & 0x7FU) * 1000LL;
    int64_t next_findme_us = 0;

    while (!realign_req_.load(std::memory_order_relaxed)) {
        const int64_t now_us = esp_timer_get_time();
        if (now_us >= next_findme_us) {
            send_lora_msg(LoraMsgType::FindMe, 0, 0, find_flags);
            (void)cfg_.lora->start_rx();
            next_findme_us = esp_timer_get_time() + findme_period_us;
        }

        // Фаза 1: как только поймали устойчивую несущую 0xCC -> один сигнал CarrierFound
        if (!carrier_reported && cfg_.optical->has_signal(80)) {
            ESP_LOGI(TAG, "L1: carrier 0xCC detected -> sending CarrierFound");
            carrier_reported = true;
            send_lora_msg(LoraMsgType::CarrierFound, 0, 0, find_flags);
            (void)cfg_.lora->start_rx();
            next_findme_us = esp_timer_get_time() + 4'000'000LL;
        } else if (carrier_reported && hit_count == 0 && !cfg_.optical->has_signal(600)) {
            // Если CarrierFound потерялся в эфире и Фаза 2 не началась — снова готовы реагировать
            carrier_reported = false;
        }

        // Фаза 2: копим все 125-кбит зонды БЕЗ отсечки дублей (взвешенный центр по стабильности)
        optical::Probe probe;
        while (cfg_.optical->receive_probe(probe, 0)) {
            sum_x += probe.x;
            sum_y += probe.y;
            ++hit_count;
            next_findme_us = esp_timer_get_time() + 4'000'000LL;
        }

        LoraRxPacket pkt;
        if (!cfg_.lora->poll_rx(pkt, 5)) {
            continue;
        }

        LoraMsgType type;
        uint32_t peer_id = 0;
        uint16_t a1 = 0, a2 = 0;
        uint8_t fl = 0;
        if (!parse_lora_msg(pkt, type, peer_id, a1, a2, fl)) {
            continue;
        }

        if (type == LoraMsgType::ScanDone) {
            while (cfg_.optical->receive_probe(probe, 0)) {
                sum_x += probe.x;
                sum_y += probe.y;
                ++hit_count;
            }
            carrier_reported = false;

            if (hit_count > 0) {
                const uint16_t avg_x = static_cast<uint16_t>(sum_x / hit_count);
                const uint16_t avg_y = static_cast<uint16_t>(sum_y / hit_count);
                ESP_LOGI(TAG, "L1: sector #%u done -> sending weighted center (%u, %u) from %lu probes",
                         static_cast<unsigned>(a1),
                         static_cast<unsigned>(avg_x),
                         static_cast<unsigned>(avg_y),
                         static_cast<unsigned long>(hit_count));

                has_last_reply = true;
                last_reply_seq = a1;
                last_reply_x = avg_x;
                last_reply_y = avg_y;
                sum_x = 0;
                sum_y = 0;
                hit_count = 0;

                send_lora_msg(LoraMsgType::SignalHit, avg_x, avg_y, find_flags);
                (void)cfg_.lora->start_rx();
                next_findme_us = esp_timer_get_time() + 1'000'000LL;
            } else if (has_last_reply && a1 == last_reply_seq) {
                ESP_LOGI(TAG, "L1: sector #%u retry -> resending center (%u, %u)",
                         static_cast<unsigned>(a1),
                         static_cast<unsigned>(last_reply_x),
                         static_cast<unsigned>(last_reply_y));
                send_lora_msg(LoraMsgType::SignalHit, last_reply_x, last_reply_y, find_flags);
                (void)cfg_.lora->start_rx();
                next_findme_us = esp_timer_get_time() + 1'000'000LL;
            } else {
                ESP_LOGI(TAG, "L1: sector #%u done with 0 probes -> waiting next scan",
                         static_cast<unsigned>(a1));
                cfg_.optical->reset_signal_timer();
                next_findme_us = esp_timer_get_time() + 2'000'000LL;
            }
            continue;
        }

        if (type == LoraMsgType::LockConfirm) {
            peer_locked_ = true;
            ESP_LOGI(TAG, "L1: peer locked onto us (self_locked=%d)", self_locked_ ? 1 : 0);
            if (self_locked_) {
                send_lora_msg(LoraMsgType::LockConfirm, 0, 0, 3U);
                enter_locked();
            } else {
                state_.store(TrackState::ScanPeer, std::memory_order_relaxed);
            }
            return;
        }

        if (type == LoraMsgType::FindMe) {
            if ((fl & 1U) != 0) {
                peer_locked_ = true;
                if (self_locked_) {
                    send_lora_msg(LoraMsgType::LockConfirm, 0, 0, 3U);
                    enter_locked();
                } else {
                    ESP_LOGI(TAG, "L1: peer already locked (via FIND_ME) -> switching to ScanPeer");
                    state_.store(TrackState::ScanPeer, std::memory_order_relaxed);
                }
                return;
            }
            if (!self_locked_ && node_id_ > peer_id) {
                ESP_LOGI(TAG, "L1: tie-break with 0x%08lX -> switching to ScanPeer",
                         static_cast<unsigned long>(peer_id));
                state_.store(TrackState::ScanPeer, std::memory_order_relaxed);
                return;
            }
        }
    }
}

bool TrackerFsm::sweep_quarter_arcs(float &hit_r, float &hit_phi, float &hit_x, float &hit_y)
{
    constexpr float kHalfPi = 1.57079632679f;
    const float w = std::max(cfg_.scan_max_x - cfg_.scan_min_x, 0.01f);
    const float h = std::max(cfg_.scan_max_y - cfg_.scan_min_y, 0.01f);
    const float r_max = std::hypot(w, h);
    const float dr = std::max(cfg_.arc_dr, 0.005f);
    const float ds = std::max(cfg_.arc_ds, 0.005f);

    // Сдвигаем радиусы на полшага через проход, чтобы мелкая линза не могла попасть в зазор
    const float r_offset = arc_pass_parity_ ? (0.5f * dr) : dr;
    arc_pass_parity_ = !arc_pass_parity_;

    ESP_LOGI(TAG, "L1: Phase 1 quarter-circles from (%.2f, %.2f), dr=%.3f, dwell=%lu us...",
             cfg_.scan_min_x, cfg_.scan_min_y, dr, static_cast<unsigned long>(cfg_.arc_dwell_us));

    struct HistPoint {
        float r;
        float phi;
        float x;
        float y;
        int64_t ts_us;
    };
    constexpr size_t kHistSize = 32;
    HistPoint hist[kHistSize] = {};
    size_t hist_head = 0;
    size_t hist_count = 0;

    (void)cfg_.lora->start_rx();
    cfg_.optical->set_idle_carrier(true);

    uint16_t arc_idx = 0;
    for (float r = r_offset; r <= r_max + 0.5f * dr; r += dr, ++arc_idx) {
        const float r_clamped = std::min(r, r_max);
        const float phi_min = (r_clamped > w) ? std::acos(std::clamp(w / r_clamped, 0.0f, 1.0f)) : 0.0f;
        const float phi_max = (r_clamped > h) ? std::asin(std::clamp(h / r_clamped, 0.0f, 1.0f)) : kHalfPi;
        if (phi_min > phi_max) {
            continue;
        }

        const float arc_len = r_clamped * (phi_max - phi_min);
        const uint16_t n_pts = std::max<uint16_t>(1, static_cast<uint16_t>(std::ceil(arc_len / ds)) + 1);
        const bool rev = (arc_idx & 1U) != 0;

        for (uint16_t i = 0; i < n_pts; ++i) {
            if (realign_req_.load(std::memory_order_relaxed)) {
                cfg_.optical->set_idle_carrier(false);
                return false;
            }

            const uint16_t idx = rev ? static_cast<uint16_t>(n_pts - 1 - i) : i;
            const float phi = (n_pts == 1)
                                  ? (0.5f * (phi_min + phi_max))
                                  : (phi_min + (phi_max - phi_min) * (static_cast<float>(idx) / static_cast<float>(n_pts - 1)));
            const float x = std::clamp(cfg_.scan_min_x + r_clamped * std::cos(phi), cfg_.scan_min_x, cfg_.scan_max_x);
            const float y = std::clamp(cfg_.scan_min_y + r_clamped * std::sin(phi), cfg_.scan_min_y, cfg_.scan_max_y);

            (void)cfg_.galvo->set_position(x, y);
            const int64_t now_us = esp_timer_get_time();
            hist[hist_head] = HistPoint{r_clamped, phi, x, y, now_us};
            hist_head = (hist_head + 1) % kHistSize;
            if (hist_count < kHistSize) {
                ++hist_count;
            }

            if (cfg_.arc_dwell_us > 0) {
                esp_rom_delay_us(cfg_.arc_dwell_us);
            }

            LoraRxPacket pkt;
            while (cfg_.lora->poll_rx(pkt, 0)) {
                LoraMsgType type;
                uint32_t peer_id = 0;
                uint16_t a1 = 0, a2 = 0;
                uint8_t fl = 0;
                if (!parse_lora_msg(pkt, type, peer_id, a1, a2, fl)) {
                    continue;
                }
                if (type == LoraMsgType::LockConfirm) {
                    peer_locked_ = true;
                } else if (type == LoraMsgType::CarrierFound) {
                    // Откатываемся по истории на ~35 мс назад (время полёта LoRa)
                    const int64_t target_ts = esp_timer_get_time() - static_cast<int64_t>(cfg_.carrier_lag_us);
                    size_t best_idx = (hist_head + kHistSize - 1) % kHistSize;
                    int64_t best_diff = INT64_MAX;
                    for (size_t k = 0; k < hist_count; ++k) {
                        const size_t pos = (hist_head + kHistSize - 1 - k) % kHistSize;
                        const int64_t diff = std::llabs(hist[pos].ts_us - target_ts);
                        if (diff < best_diff) {
                            best_diff = diff;
                            best_idx = pos;
                        }
                    }
                    hit_r = hist[best_idx].r;
                    hit_phi = hist[best_idx].phi;
                    hit_x = hist[best_idx].x;
                    hit_y = hist[best_idx].y;
                    ESP_LOGI(TAG, "L1: CarrierFound! rewind -> r=%.3f phi=%.2f (%.3f, %.3f)",
                             hit_r, hit_phi, hit_x, hit_y);
                    return true;  // Несущую 0xCC оставляем включённой для Фазы 2!
                }
            }
        }
        vTaskDelay(1);
    }

    cfg_.optical->set_idle_carrier(false);
    return false;
}

bool TrackerFsm::sweep_local_sector_and_wait(float r0, float phi0, float x0, float y0,
                                             uint16_t &out_x, uint16_t &out_y)
{
    constexpr float kHalfPi = 1.57079632679f;
    const float w = std::max(cfg_.scan_max_x - cfg_.scan_min_x, 0.01f);
    const float h = std::max(cfg_.scan_max_y - cfg_.scan_min_y, 0.01f);
    const float r_max = std::hypot(w, h);
    const float dr = std::max(cfg_.fine_dr, 0.002f);
    const float ds = std::max(cfg_.fine_ds, 0.002f);

    if (++scan_seq_ == 0) {
        ++scan_seq_;
    }

    // Короткий догрев RC-цепочки в точке отката (50 мс) перед локальным сектором
    cfg_.optical->set_idle_carrier(true);
    (void)cfg_.galvo->set_position(x0, y0);
    vTaskDelay(pdMS_TO_TICKS(50));

    const float r_start = std::max(dr, r0 - cfg_.sector_r_back);
    const float r_end = std::min(r_max, r0 + cfg_.sector_r_fwd);
    const uint16_t n_arcs = std::max<uint16_t>(1, static_cast<uint16_t>(std::ceil((r_end - r_start) / dr)) + 1);

    ESP_LOGI(TAG, "L1: Phase 2 local sector #%u: r=[%.3f..%.3f] (%u arcs), dr=%.3f, %u probes/pt",
             static_cast<unsigned>(scan_seq_), r_start, r_end,
             static_cast<unsigned>(n_arcs), dr, static_cast<unsigned>(cfg_.probes_per_point));

    for (uint16_t a = 0; a < n_arcs; ++a) {
        const float r = (n_arcs == 1)
                            ? r_start
                            : (r_start + (r_end - r_start) * (static_cast<float>(a) / static_cast<float>(n_arcs - 1)));
        const float sq_phi_min = (r > w) ? std::acos(std::clamp(w / r, 0.0f, 1.0f)) : 0.0f;
        const float sq_phi_max = (r > h) ? std::asin(std::clamp(h / r, 0.0f, 1.0f)) : kHalfPi;
        if (sq_phi_min > sq_phi_max) {
            continue;
        }

        const float dphi = std::min(kHalfPi, cfg_.sector_half_arc / std::max(r, 0.05f));
        const float phi_min = std::max(sq_phi_min, phi0 - dphi);
        const float phi_max = std::min(sq_phi_max, phi0 + dphi);
        if (phi_min > phi_max) {
            continue;
        }

        const float arc_len = r * (phi_max - phi_min);
        const uint16_t n_pts = std::max<uint16_t>(1, static_cast<uint16_t>(std::ceil(arc_len / ds)) + 1);
        const bool rev = (a & 1U) != 0;  // Змейка туда-обратно компенсирует остаточный лаг RC

        for (uint16_t i = 0; i < n_pts; ++i) {
            if (realign_req_.load(std::memory_order_relaxed)) {
                cfg_.optical->set_idle_carrier(false);
                return false;
            }

            const uint16_t idx = rev ? static_cast<uint16_t>(n_pts - 1 - i) : i;
            const float phi = (n_pts == 1)
                                  ? (0.5f * (phi_min + phi_max))
                                  : (phi_min + (phi_max - phi_min) * (static_cast<float>(idx) / static_cast<float>(n_pts - 1)));
            const float x = std::clamp(cfg_.scan_min_x + r * std::cos(phi), cfg_.scan_min_x, cfg_.scan_max_x);
            const float y = std::clamp(cfg_.scan_min_y + r * std::sin(phi), cfg_.scan_min_y, cfg_.scan_max_y);

            (void)cfg_.galvo->set_position(x, y);
            if (cfg_.fine_settle_us > 0) {
                esp_rom_delay_us(cfg_.fine_settle_us);
            }
            (void)cfg_.optical->send_probe(norm_to_u16(x), norm_to_u16(y), cfg_.probes_per_point);
        }
        vTaskDelay(1);
    }

    cfg_.optical->set_idle_carrier(false);

    // Запрашиваем у приёмника взвешенный центр и ждём 500 мс (2 окна по 250 мс)
    const uint32_t half_wait_ms = std::max<uint32_t>(cfg_.scan_reply_wait_ms / 2U, 100U);
    for (int attempt = 0; attempt < 2; ++attempt) {
        send_lora_msg(LoraMsgType::ScanDone, scan_seq_);
        (void)cfg_.lora->start_rx();

        const int64_t deadline = esp_timer_get_time() + static_cast<int64_t>(half_wait_ms) * 1000LL;
        while (esp_timer_get_time() < deadline) {
            if (realign_req_.load(std::memory_order_relaxed)) {
                return false;
            }
            const uint32_t rem_ms = static_cast<uint32_t>((deadline - esp_timer_get_time()) / 1000LL);
            LoraRxPacket pkt;
            if (!cfg_.lora->poll_rx(pkt, std::min<uint32_t>(rem_ms, 20U))) {
                continue;
            }
            LoraMsgType type;
            uint32_t peer_id = 0;
            uint16_t a1 = 0, a2 = 0;
            uint8_t fl = 0;
            if (!parse_lora_msg(pkt, type, peer_id, a1, a2, fl)) {
                continue;
            }
            if (type == LoraMsgType::SignalHit) {
                out_x = a1;
                out_y = a2;
                return true;
            }
            if (type == LoraMsgType::LockConfirm) {
                peer_locked_ = true;
            }
        }
    }

    return false;
}

void TrackerFsm::run_scan_peer()
{
    cfg_.optical->set_idle_carrier(false);

    float hit_r = 0.0f, hit_phi = 0.0f, hit_x = 0.0f, hit_y = 0.0f;
    if (!sweep_quarter_arcs(hit_r, hit_phi, hit_x, hit_y)) {
        if (!realign_req_.load(std::memory_order_relaxed)) {
            ESP_LOGW(TAG, "L1: Phase 1 quarter-circles missed -> repeating");
        }
        return;
    }

    uint16_t hx = 0;
    uint16_t hy = 0;
    if (sweep_local_sector_and_wait(hit_r, hit_phi, hit_x, hit_y, hx, hy)) {
        const float lock_x = u16_to_norm(hx);
        const float lock_y = u16_to_norm(hy);
        ESP_LOGI(TAG, "L1: LOCKED weighted center (%.3f, %.3f) [raw %u, %u]",
                 lock_x, lock_y, static_cast<unsigned>(hx), static_cast<unsigned>(hy));
        finish_scan_lock(lock_x, lock_y);
        return;
    }

    ESP_LOGW(TAG, "L1: Phase 2 local sector got no probes -> restarting Phase 1");
}

void TrackerFsm::finish_scan_lock(float lock_x, float lock_y)
{
    (void)cfg_.galvo->set_position(lock_x, lock_y);
    self_locked_ = true;

    const uint8_t lock_flags = static_cast<uint8_t>(1U | (peer_locked_ ? 2U : 0U));
    send_lora_msg(LoraMsgType::LockConfirm, 0, 0, lock_flags);

    (void)cfg_.lora->start_rx();
    LoraRxPacket reply;
    if (cfg_.lora->poll_rx(reply, 45)) {
        LoraMsgType rtype;
        uint32_t rpeer = 0;
        uint16_t ra1 = 0, ra2 = 0;
        uint8_t rfl = 0;
        if (parse_lora_msg(reply, rtype, rpeer, ra1, ra2, rfl) &&
            rtype == LoraMsgType::LockConfirm) {
            peer_locked_ = true;
        }
    }

    const uint8_t lock_flags2 = static_cast<uint8_t>(1U | (peer_locked_ ? 2U : 0U));
    send_lora_msg(LoraMsgType::LockConfirm, 0, 0, lock_flags2);

    if (peer_locked_) {
        enter_locked();
    } else {
        cfg_.optical->flush_probes();
        state_.store(TrackState::WaitToBeFound, std::memory_order_relaxed);
    }
}

void TrackerFsm::enter_locked()
{
    locked_since_us_ = esp_timer_get_time();
    cfg_.optical->reset_signal_timer();
    state_.store(TrackState::Locked, std::memory_order_relaxed);
    cfg_.optical->set_idle_carrier(true);
    ESP_LOGI(TAG, "L1: LOCKED (idle carrier 11001100 active)");
}

void TrackerFsm::run_locked()
{
    // 1. Контроль обрыва оптики по пропаданию несущей / пакетов
    const int64_t now_us = esp_timer_get_time();
    const bool grace_passed = (now_us - locked_since_us_) >= static_cast<int64_t>(cfg_.lock_grace_ms) * 1000LL;
    if (grace_passed && !cfg_.optical->has_signal(cfg_.signal_loss_ms)) {
        ESP_LOGW(TAG, "L1: optical signal lost -> requesting realign");
        self_locked_ = false;
        peer_locked_ = false;
        cfg_.optical->set_idle_carrier(false);
        send_lora_msg(LoraMsgType::SignalLost);
        cfg_.optical->flush_probes();
        state_.store(TrackState::WaitToBeFound, std::memory_order_relaxed);
        return;
    }

    // 2. Слушаем служебные сообщения от соседа по LoRa
    LoraRxPacket pkt;
    if (cfg_.lora->poll_rx(pkt, 30)) {
        LoraMsgType type;
        uint32_t peer_id = 0;
        uint16_t a1 = 0, a2 = 0;
        uint8_t fl = 0;
        if (!parse_lora_msg(pkt, type, peer_id, a1, a2, fl)) {
            return;
        }

        if (type == LoraMsgType::SignalLost) {
            ESP_LOGW(TAG, "L1: peer lost signal -> switching to ScanPeer");
            self_locked_ = false;
            peer_locked_ = false;
            state_.store(TrackState::ScanPeer, std::memory_order_relaxed);
        } else if (type == LoraMsgType::FindMe) {
            if ((fl & 1U) != 0) {
                ESP_LOGI(TAG, "L1: peer missed LockConfirm -> resending LockConfirm");
                send_lora_msg(LoraMsgType::LockConfirm, 0, 0, 3U);
                (void)cfg_.lora->start_rx();
            } else {
                ESP_LOGW(TAG, "L1: peer restarted FIND_ME -> switching to ScanPeer");
                self_locked_ = false;
                peer_locked_ = false;
                state_.store(TrackState::ScanPeer, std::memory_order_relaxed);
            }
        } else if (type == LoraMsgType::LockConfirm) {
            if ((fl & 2U) == 0) {
                send_lora_msg(LoraMsgType::LockConfirm, 0, 0, 3U);
                (void)cfg_.lora->start_rx();
            }
        }
    }
}

}  // namespace tracking
