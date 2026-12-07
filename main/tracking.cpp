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

// ============================ ImuSensor ============================

ImuSensor::~ImuSensor()
{
    deinit();
}

int32_t ImuSensor::i2c_write(void *handle, uint8_t reg, const uint8_t *data, uint16_t len)
{
    auto *self = static_cast<ImuSensor *>(handle);
    if (!self || !self->dev_ || len > 31) {
        return -1;
    }
    uint8_t buf[32];
    buf[0] = reg;
    if (len > 0 && data != nullptr) {
        std::memcpy(&buf[1], data, len);
    }
    const esp_err_t err = i2c_master_transmit(self->dev_, buf, static_cast<size_t>(len) + 1, self->timeout_ms_);
    return (err == ESP_OK) ? 0 : -1;
}

int32_t ImuSensor::i2c_read(void *handle, uint8_t reg, uint8_t *data, uint16_t len)
{
    auto *self = static_cast<ImuSensor *>(handle);
    if (!self || !self->dev_ || !data || len == 0) {
        return -1;
    }
    const esp_err_t err = i2c_master_transmit_receive(self->dev_, &reg, 1, data, len, self->timeout_ms_);
    return (err == ESP_OK) ? 0 : -1;
}

void ImuSensor::delay_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

void IRAM_ATTR ImuSensor::int1_isr(void *arg)
{
    static_cast<ImuSensor *>(arg)->motion_flag_.store(true, std::memory_order_release);
}

esp_err_t ImuSensor::init(const bus::I2cBus &i2c_bus, const Config &cfg)
{
    ESP_RETURN_ON_FALSE(i2c_bus.is_initialized(), ESP_ERR_INVALID_ARG, TAG, "I2C bus not initialized");

    deinit();
    timeout_ms_ = cfg.timeout_ms;
    int1_gpio_ = cfg.int1_gpio;

    ESP_RETURN_ON_ERROR(i2c_master_probe(i2c_bus.handle(), cfg.address, cfg.timeout_ms),
                        TAG, "No LSM6DS3 ACK at 0x%02X", cfg.address);

    i2c_device_config_t dev_cfg = {};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = cfg.address;
    dev_cfg.scl_speed_hz = cfg.scl_speed_hz;
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(i2c_bus.handle(), &dev_cfg, &dev_),
                        TAG, "Failed to add LSM6DS3 device");

    ctx_.write_reg = &ImuSensor::i2c_write;
    ctx_.read_reg = &ImuSensor::i2c_read;
    ctx_.mdelay = &ImuSensor::delay_ms;
    ctx_.handle = this;

    uint8_t whoami = 0;
    if (lsm6ds3_device_id_get(&ctx_, &whoami) != 0) {
        deinit();
        return ESP_FAIL;
    }
    if (whoami != LSM6DS3_ID && whoami != 0x6AU) {  // 0x69 = LSM6DS3, 0x6A = LSM6DS3TR-C
        ESP_LOGE(TAG, "Unexpected LSM6DS3 WHO_AM_I: 0x%02X", whoami);
        deinit();
        return ESP_ERR_INVALID_RESPONSE;
    }

    // Программный сброс
    uint8_t rst = PROPERTY_ENABLE;
    lsm6ds3_reset_set(&ctx_, PROPERTY_ENABLE);
    for (int i = 0; i < 20 && rst; ++i) {
        vTaskDelay(pdMS_TO_TICKS(5));
        lsm6ds3_reset_get(&ctx_, &rst);
    }

    // Базовая конфигурация: BDU + auto-increment + XL 104Hz ±2g + Gyro 104Hz ±250dps
    lsm6ds3_block_data_update_set(&ctx_, PROPERTY_ENABLE);
    lsm6ds3_auto_increment_set(&ctx_, PROPERTY_ENABLE);
    lsm6ds3_xl_full_scale_set(&ctx_, LSM6DS3_2g);
    lsm6ds3_xl_data_rate_set(&ctx_, LSM6DS3_XL_ODR_104Hz);
    lsm6ds3_gy_full_scale_set(&ctx_, LSM6DS3_250dps);
    lsm6ds3_gy_data_rate_set(&ctx_, LSM6DS3_GY_ODR_104Hz);

    // Настройка детектора сдвига (Wake-Up) и вывод на INT1
    lsm6ds3_xl_hp_path_internal_set(&ctx_, LSM6DS3_USE_SLOPE);
    lsm6ds3_wkup_dur_set(&ctx_, 1);
    lsm6ds3_wkup_threshold_set(&ctx_, cfg.wakeup_threshold);
    lsm6ds3_int_notification_set(&ctx_, LSM6DS3_INT_LATCHED);

    lsm6ds3_int1_route_t route = {};
    route.int1_wu = PROPERTY_ENABLE;
    lsm6ds3_pin_int1_route_set(&ctx_, &route);

    if (int1_gpio_ != GPIO_NUM_NC) {
        gpio_config_t io = {};
        io.pin_bit_mask = 1ULL << static_cast<uint32_t>(int1_gpio_);
        io.mode = GPIO_MODE_INPUT;
        io.pull_down_en = GPIO_PULLDOWN_ENABLE;
        io.intr_type = GPIO_INTR_POSEDGE;
        ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "IMU INT1 gpio_config failed");
        ESP_RETURN_ON_ERROR(ensure_gpio_isr_service(), TAG, "GPIO ISR service failed");
        ESP_RETURN_ON_ERROR(gpio_isr_handler_add(int1_gpio_, &ImuSensor::int1_isr, this),
                            TAG, "IMU INT1 isr add failed");
    }

    ESP_LOGI(TAG, "LSM6DS3 ready (WHO_AM_I=0x%02X, addr=0x%02X, INT1=%d)",
             whoami, cfg.address, static_cast<int>(int1_gpio_));
    return ESP_OK;
}

void ImuSensor::deinit()
{
    if (int1_gpio_ != GPIO_NUM_NC) {
        gpio_isr_handler_remove(int1_gpio_);
        int1_gpio_ = GPIO_NUM_NC;
    }
    if (dev_ != nullptr) {
        i2c_master_bus_rm_device(dev_);
        dev_ = nullptr;
    }
    motion_flag_.store(false, std::memory_order_relaxed);
}

esp_err_t ImuSensor::read_sample(ImuSample &out) const
{
    ESP_RETURN_ON_FALSE(dev_ != nullptr, ESP_ERR_INVALID_STATE, TAG, "IMU not initialized");

    int16_t raw_xl[3] = {};
    int16_t raw_gy[3] = {};
    if (lsm6ds3_acceleration_raw_get(&ctx_, raw_xl) != 0 ||
        lsm6ds3_angular_rate_raw_get(&ctx_, raw_gy) != 0) {
        return ESP_FAIL;
    }

    for (int i = 0; i < 3; ++i) {
        out.accel_mg[i] = lsm6ds3_from_fs2g_to_mg(raw_xl[i]);
        out.gyro_dps[i] = lsm6ds3_from_fs250dps_to_mdps(raw_gy[i]) * 0.001f;
    }
    return ESP_OK;
}

bool ImuSensor::consume_motion_event()
{
    if (dev_ == nullptr) {
        return false;
    }
    const bool isr_triggered = motion_flag_.exchange(false, std::memory_order_acq_rel);
    if (int1_gpio_ != GPIO_NUM_NC && !isr_triggered) {
        return false;
    }

    // Чтение WAKE_UP_SRC сбрасывает защёлкнутое прерывание в чипе и подтверждает сдвиг
    lsm6ds3_wake_up_src_t src = {};
    if (lsm6ds3_wkup_src_get(&ctx_, &src) != 0) {
        return isr_triggered;
    }
    return isr_triggered || (src.wu_ia != 0);
}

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
    realign_req_.store(false, std::memory_order_relaxed);
    state_.store(TrackState::ListenEther, std::memory_order_relaxed);

    if (xTaskCreate(task_entry, "l1_tracker", 4096, this, 6, &task_) != pdPASS) {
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
    // flags bit 0 = наш луч уже наведён на соседа (self_locked_)
    const uint8_t find_flags = self_locked_ ? 1U : 0U;
    send_lora_msg(LoraMsgType::FindMe, 0, 0, find_flags);
    (void)cfg_.lora->start_rx();

    int64_t window_end = esp_timer_get_time() + 250'000LL;
    while (esp_timer_get_time() < window_end) {
        optical::Probe probe;
        if (cfg_.optical->receive_probe(probe, 0)) {
            optical::Probe newer;
            while (cfg_.optical->receive_probe(newer, 0)) {
                probe = newer;
            }
            ESP_LOGI(TAG, "L1: optical probe HIT! x=%u y=%u -> reporting via LoRa",
                     static_cast<unsigned>(probe.x), static_cast<unsigned>(probe.y));
            send_lora_msg(LoraMsgType::SignalHit, probe.x, probe.y, find_flags);
            (void)cfg_.lora->start_rx();
            window_end = esp_timer_get_time() + 200'000LL;
        }

        LoraRxPacket pkt;
        if (cfg_.lora->poll_rx(pkt, 5)) {
            LoraMsgType type;
            uint32_t peer_id = 0;
            uint16_t a1 = 0, a2 = 0;
            uint8_t fl = 0;
            if (!parse_lora_msg(pkt, type, peer_id, a1, a2, fl)) {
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
                    // Сосед уже навёлся на нас (мы просто пропустили его LockConfirm)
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
}

void TrackerFsm::run_scan_peer()
{
    cfg_.optical->set_idle_carrier(false);
    const uint16_t steps = std::max<uint16_t>(cfg_.grid_steps, 2);
    const float dx = (cfg_.scan_max_x - cfg_.scan_min_x) / static_cast<float>(steps - 1);
    const float dy = (cfg_.scan_max_y - cfg_.scan_min_y) / static_cast<float>(steps - 1);

    ESP_LOGI(TAG, "L1: scanning %ux%u grid (centroid mode)...",
             static_cast<unsigned>(steps), static_cast<unsigned>(steps));

    (void)cfg_.lora->start_rx();

    struct HitPoint {
        uint16_t x;
        uint16_t y;
    };
    constexpr size_t kMaxHits = 128;
    HitPoint hits[kMaxHits];
    size_t hit_count = 0;

    auto collect_rx = [&](uint32_t wait_ms) {
        LoraRxPacket pkt;
        while (cfg_.lora->poll_rx(pkt, wait_ms)) {
            wait_ms = 0;
            LoraMsgType type;
            uint32_t peer_id = 0;
            uint16_t hx = 0, hy = 0;
            uint8_t fl = 0;
            if (!parse_lora_msg(pkt, type, peer_id, hx, hy, fl)) {
                continue;
            }
            if (type == LoraMsgType::SignalHit) {
                bool duplicate = false;
                for (size_t i = 0; i < hit_count; ++i) {
                    if (hits[i].x == hx && hits[i].y == hy) {
                        duplicate = true;
                        break;
                    }
                }
                if (!duplicate && hit_count < kMaxHits) {
                    hits[hit_count++] = HitPoint{hx, hy};
                }
            } else if (type == LoraMsgType::LockConfirm) {
                peer_locked_ = true;
            }
        }
    };

    for (uint16_t row = 0; row < steps; ++row) {
        const float y = cfg_.scan_min_y + dy * static_cast<float>(row);
        const bool rev = (row & 1U) != 0;

        for (uint16_t col_i = 0; col_i < steps; ++col_i) {
            if (realign_req_.load(std::memory_order_relaxed)) {
                return;
            }

            const uint16_t col = rev ? static_cast<uint16_t>(steps - 1 - col_i) : col_i;
            const float x = cfg_.scan_min_x + dx * static_cast<float>(col);
            const uint16_t x_u16 = norm_to_u16(x);
            const uint16_t y_u16 = norm_to_u16(y);

            (void)cfg_.galvo->set_position(x, y);
            vTaskDelay(pdMS_TO_TICKS(cfg_.settle_ms));

            (void)cfg_.optical->send_probe(x_u16, y_u16);
            (void)cfg_.optical->send_probe(x_u16, y_u16);

            collect_rx(0);
        }
    }

    // Даём 100 мс долететь хвостовым SignalHit от последних строк сетки
    const int64_t tail_deadline = esp_timer_get_time() + 100'000LL;
    while (esp_timer_get_time() < tail_deadline) {
        collect_rx(15);
    }

    if (hit_count == 0) {
        ESP_LOGW(TAG, "L1: grid sweep finished with no hit, repeating...");
        return;
    }

    uint64_t sum_x = 0;
    uint64_t sum_y = 0;
    uint16_t min_x = hits[0].x, max_x = hits[0].x;
    uint16_t min_y = hits[0].y, max_y = hits[0].y;
    for (size_t i = 0; i < hit_count; ++i) {
        sum_x += hits[i].x;
        sum_y += hits[i].y;
        min_x = std::min(min_x, hits[i].x);
        max_x = std::max(max_x, hits[i].x);
        min_y = std::min(min_y, hits[i].y);
        max_y = std::max(max_y, hits[i].y);
    }

    const uint16_t avg_x = static_cast<uint16_t>(sum_x / hit_count);
    const uint16_t avg_y = static_cast<uint16_t>(sum_y / hit_count);
    const float lock_x = u16_to_norm(avg_x);
    const float lock_y = u16_to_norm(avg_y);

    (void)cfg_.galvo->set_position(lock_x, lock_y);
    self_locked_ = true;

    ESP_LOGI(TAG, "L1: LOCKED centroid (%.3f, %.3f) from %u hits [x:%u..%u y:%u..%u]",
             lock_x, lock_y, static_cast<unsigned>(hit_count),
             static_cast<unsigned>(min_x), static_cast<unsigned>(max_x),
             static_cast<unsigned>(min_y), static_cast<unsigned>(max_y));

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
    observed_rx_frames_ = cfg_.optical->frames_ok() + cfg_.optical->rx_queue_drops();
    optical_rx_deadline_ = 0;
    host_tx_seen_.store(false, std::memory_order_relaxed);
    state_.store(TrackState::Locked, std::memory_order_relaxed);
    cfg_.optical->set_idle_carrier(true);
}

void TrackerFsm::run_locked()
{
    if (cfg_.imu != nullptr && cfg_.imu->is_ready() && cfg_.imu->consume_motion_event()) {
        handle_imu_shift();
        if (state_.load(std::memory_order_relaxed) != TrackState::Locked) {
            return;
        }
    }

    LoraRxPacket pkt;
    if (cfg_.lora->poll_rx(pkt, 30)) {
        LoraMsgType type;
        uint32_t peer_id = 0;
        uint16_t a1 = 0, a2 = 0;
        uint8_t fl = 0;
        if (!parse_lora_msg(pkt, type, peer_id, a1, a2, fl)) {
            return;
        }

	if (type == LoraMsgType::SignalLost || (type == LoraMsgType::ShiftAlert && fl != 0)) {
            ESP_LOGW(TAG, "L1: peer reported signal loss/large shift -> realigning");
            self_locked_ = false;
            peer_locked_ = false;
            state_.store(TrackState::ListenEther, std::memory_order_relaxed);
        } else if (type == LoraMsgType::FindMe) {
            if ((fl & 1U) != 0) {
                // Сосед уже навёлся, но пропустил наш LockConfirm — подтверждаем и остаёмся в Locked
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
        } else if (type == LoraMsgType::ShiftAlert) {
            ESP_LOGI(TAG, "L1: peer small shift compensated (dx=%d, dy=%d mdeg)",
                     static_cast<int>(static_cast<int16_t>(a1)),
                     static_cast<int>(static_cast<int16_t>(a2)));
        }
    }
}

void TrackerFsm::handle_imu_shift()
{
    // Интегрируем угловую скорость с гироскопа за 100 мс (10 шагов по 10 мс)
    constexpr int kSteps = 10;
    constexpr float kDtSec = 0.01f;
    float d_yaw_deg = 0.0f;
    float d_pitch_deg = 0.0f;

    for (int i = 0; i < kSteps; ++i) {
        ImuSample s;
        if (cfg_.imu->read_sample(s) == ESP_OK) {
            // Оси Z (рыскание -> X зеркала) и X/Y (тангаж -> Y зеркала): при монтаже проверить знак/оси
            d_yaw_deg += s.gyro_dps[2] * kDtSec;
            d_pitch_deg += s.gyro_dps[1] * kDtSec;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    const bool need_realign = (std::fabs(d_yaw_deg) > cfg_.max_imu_corr_deg) ||
                              (std::fabs(d_pitch_deg) > cfg_.max_imu_corr_deg);

    const auto dx_mdeg = static_cast<uint16_t>(static_cast<int16_t>(std::lround(d_yaw_deg * 1000.0f)));
    const auto dy_mdeg = static_cast<uint16_t>(static_cast<int16_t>(std::lround(d_pitch_deg * 1000.0f)));

    if (!need_realign) {
        const float nudge_x = d_yaw_deg * cfg_.deg_to_galvo_x;
        const float nudge_y = d_pitch_deg * cfg_.deg_to_galvo_y;
        (void)cfg_.galvo->nudge(nudge_x, nudge_y);
        ESP_LOGI(TAG, "L1: IMU shift (yaw=%.2f, pitch=%.2f deg) -> galvo nudge (%.4f, %.4f)",
                 d_yaw_deg, d_pitch_deg, nudge_x, nudge_y);
        send_lora_msg(LoraMsgType::ShiftAlert, dx_mdeg, dy_mdeg, 0);
    } else {
        ESP_LOGW(TAG, "L1: large IMU shift (yaw=%.2f, pitch=%.2f deg) -> requesting realign",
                 d_yaw_deg, d_pitch_deg);
        send_lora_msg(LoraMsgType::ShiftAlert, dx_mdeg, dy_mdeg, 1);
        self_locked_ = false;
        peer_locked_ = false;
        state_.store(TrackState::ListenEther, std::memory_order_relaxed);
    }
}

}  // namespace tracking
