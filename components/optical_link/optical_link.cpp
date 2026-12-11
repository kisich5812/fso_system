#include "optical_link.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include "esp_attr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

namespace optical {
namespace {

constexpr const char *TAG = "optical";

constexpr size_t RMT_MEM_SYMBOLS = 48;
constexpr size_t PREAMBLE_BITS = 16;          // 0xAA 0xAA (10101010 10101010)
constexpr size_t PROBE_PREAMBLE_BITS = 24;    // 10 байт 0xAA для прогрева RC-цепочки (4 мс на 20 кбит/с)
constexpr Rate PROBE_RATE = Rate::Kbps20;
constexpr uint32_t PROBE_BIT_TICKS = 200;     // 50 мкс/бит на 4 МГц (20 кбит/с)
constexpr size_t SYNC_BITS = 16;              // 0xD391
constexpr size_t TOTAL_DATA_BITS = PACKET_SIZE * 8;
constexpr size_t INTER_FRAME_GAP_BITS = 6;
constexpr uint32_t IDLE_BITS = 64;
constexpr uint32_t MAX_IDLE_TICKS = 32'000;   // 15-битный предел RMT
constexpr float RATE_TOLERANCE = 0.10f;       // ±10%: окна 125/100/80/50/20 не пересекаются

constexpr uint32_t NOTIFY_RX_DATA = 1U << 0;
constexpr uint32_t NOTIFY_RX_REARM = 1U << 1;

struct PulseRun {
    uint8_t level;
    uint32_t duration;  // в тиках 4 МГц (0.25 мкс)
};

// Расширенный код Хэмминга(8,4) с минимальным расстоянием d=4 (исправляет 1, ловит 2 ошибки на полубайт)
constexpr uint8_t kHamming84[16] = {
    0x00, 0x17, 0x2B, 0x3C, 0x4D, 0x5A, 0x66, 0x71,
    0x8E, 0x99, 0xA5, 0xB2, 0xC3, 0xD4, 0xE8, 0xFF,
};

uint8_t hamming84_encode(uint8_t nibble)
{
    return static_cast<uint8_t>(kHamming84[nibble & 0x0FU] ^ 0x55U);  // XOR 0x55 держит баланс 0/1
}

bool hamming84_decode(uint8_t sym, uint8_t &nibble)
{
    sym ^= 0x55U;
    for (uint8_t i = 0; i < 16; ++i) {
        if (__builtin_popcount(static_cast<unsigned>(sym ^ kHamming84[i])) <= 1) {
            nibble = i;
            return true;
        }
    }
    return false;
}

enum class DecodeStatus {
    NoMatch,
    NeedMoreData,
    Ok,
};

const RateSpec *find_rate_spec(Rate rate)
{
    for (const auto &spec : kSpeedTable) {
        if (spec.rate == rate) {
            return &spec;
        }
    }
    return nullptr;
}

const RateSpec *match_rate_span(uint32_t span12, const Config &cfg)
{
    const RateSpec *best = nullptr;
    uint32_t best_diff = UINT32_MAX;
    for (const auto &spec : kSpeedTable) {
        if (!cfg.auto_rx_rate && spec.rate != cfg.rate) {
            continue;
        }
        const uint32_t nom = spec.bit_ticks * 12U;
        const uint32_t tol = nom / 10U;
        if (span12 >= nom - tol && span12 <= nom + tol) {
            const uint32_t diff = (span12 > nom) ? (span12 - nom) : (nom - span12);
            if (diff < best_diff) {
                best_diff = diff;
                best = &spec;
            }
        }
    }
    return best;
}

// Аддитивный 15-битный LFSR-скремблер (x^15 + x^14 + 1, seed 0x4A80, самообратимый XOR).
void lfsr_xor(uint8_t *data, size_t len)
{
    uint16_t state = 0x4A80;
    for (size_t i = 0; i < len; ++i) {
        uint8_t mask = 0;
        for (int b = 7; b >= 0; --b) {
            const uint16_t bit = ((state >> 14) ^ (state >> 13)) & 1U;
            state = static_cast<uint16_t>(((state << 1) | bit) & 0x7FFFU);
            mask |= static_cast<uint8_t>(bit << b);
        }
        data[i] ^= mask;
    }
}

uint16_t crc16_probe(const uint8_t *data, size_t len)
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

void append_phase(std::vector<PulseRun> &runs, uint8_t level, uint32_t duration)
{
    if (duration == 0) {
        return;
    }
    if (!runs.empty() && runs.back().level == level && runs.back().duration + duration <= MAX_IDLE_TICKS) {
        runs.back().duration += duration;
    } else {
        runs.push_back({level, duration});
    }
}

void bits_to_rmt_symbols(const std::vector<uint8_t> &bits, uint32_t bit_ticks,
                         std::vector<rmt_symbol_word_t> &symbols)
{
    symbols.clear();
    if (bits.empty()) {
        return;
    }

    size_t i = 0;
    const size_t n = bits.size();
    auto next_run = [&](uint8_t &level, uint32_t &duration) -> bool {
        if (i >= n) {
            return false;
        }
        level = bits[i++];
        duration = bit_ticks;
        while (i < n && bits[i] == level && duration + bit_ticks <= MAX_IDLE_TICKS) {
            duration += bit_ticks;
            ++i;
        }
        return true;
    };

    uint8_t lvl0 = 0, lvl1 = 0;
    uint32_t dur0 = 0, dur1 = 0;
    while (next_run(lvl0, dur0)) {
        rmt_symbol_word_t s = {};
        s.level0 = lvl0;
        s.duration0 = dur0;
        if (next_run(lvl1, dur1)) {
            s.level1 = lvl1;
            s.duration1 = dur1;
        } else {
            s.level1 = 0;
            s.duration1 = bit_ticks;
        }
        symbols.push_back(s);
    }
}

void build_probe_symbols(uint16_t x, uint16_t y, uint32_t bit_ticks,
                         std::vector<uint8_t> &bits, std::vector<rmt_symbol_word_t> &symbols)
{
    uint8_t raw[6];
    raw[0] = static_cast<uint8_t>((x >> 8) & 0xFFU);
    raw[1] = static_cast<uint8_t>(x & 0xFFU);
    raw[2] = static_cast<uint8_t>((y >> 8) & 0xFFU);
    raw[3] = static_cast<uint8_t>(y & 0xFFU);
    const uint16_t crc = crc16_probe(raw, 4);
    raw[4] = static_cast<uint8_t>((crc >> 8) & 0xFFU);
    raw[5] = static_cast<uint8_t>(crc & 0xFFU);

    bits.clear();
    for (size_t i = 0; i < PROBE_PREAMBLE_BITS; ++i) {
        bits.push_back((i & 1U) == 0 ? 1 : 0);
    }
    for (int i = 15; i >= 0; --i) {
        bits.push_back(static_cast<uint8_t>((PROBE_SYNC_WORD >> i) & 1U));
    }
    for (uint8_t byte : raw) {
        for (int b = 7; b >= 0; --b) {
            bits.push_back(static_cast<uint8_t>((byte >> b) & 1U));
        }
    }
    bits.push_back(1);
    for (size_t i = 0; i < INTER_FRAME_GAP_BITS; ++i) {
        bits.push_back(0);
    }
    bits_to_rmt_symbols(bits, bit_ticks, symbols);
}

void build_tx_symbols(const uint8_t payload[PACKET_SIZE], uint32_t bit_ticks,
                      std::vector<uint8_t> &bits, std::vector<rmt_symbol_word_t> &symbols)
{
    uint8_t scrambled[PACKET_SIZE];
    std::memcpy(scrambled, payload, PACKET_SIZE);
    lfsr_xor(scrambled, PACKET_SIZE);

    bits.clear();
    // Преамбула 0xAA 0xAA (1010...)
    for (size_t i = 0; i < PREAMBLE_BITS; ++i) {
        bits.push_back((i & 1U) == 0 ? 1 : 0);
    }
    // Синхрослово 0xD391 (MSB first)
    for (int i = 15; i >= 0; --i) {
        bits.push_back(static_cast<uint8_t>((SYNC_WORD >> i) & 1U));
    }
    // 255 байт полезной нагрузки после LFSR (чистые 8 бит/байт)
    for (size_t i = 0; i < PACKET_SIZE; ++i) {
        for (int b = 7; b >= 0; --b) {
            bits.push_back(static_cast<uint8_t>((scrambled[i] >> b) & 1U));
        }
    }
    // Стоп-бит '1' гарантирует фронт после последнего бита данных, затем межкадровая пауза '0'
    bits.push_back(1);
    for (size_t i = 0; i < INTER_FRAME_GAP_BITS; ++i) {
        bits.push_back(0);
    }

    bits_to_rmt_symbols(bits, bit_ticks, symbols);
}

DecodeStatus try_decode_at(const std::vector<PulseRun> &runs, const std::vector<uint32_t> &start,
                           uint32_t total_ticks, size_t s, const Config &cfg,
                           Frame &out_frame, Probe &out_probe, bool &is_probe, size_t &consumed_runs)
{
    if (s + 16 >= runs.size()) {
        return DecodeStatus::NeedMoreData;
    }

    const uint32_t span12 = start[s + 14] - start[s + 2];
    const RateSpec *spec = match_rate_span(span12, cfg);
    if (spec == nullptr) {
        return DecodeStatus::NoMatch;
    }

    const float T = static_cast<float>(spec->bit_ticks);
    const float two_T = 2.0f * T;

    float high_sum = 0.0f;
    float t0_sum = 0.0f;
    for (size_t k = 1; k <= 6; ++k) {
        const float pair_dur = static_cast<float>(start[s + 2 * k + 2] - start[s + 2 * k]);
        if (pair_dur < two_T * 0.75f || pair_dur > two_T * 1.25f) {
            return DecodeStatus::NoMatch;
        }
        high_sum += static_cast<float>(runs[s + 2 * k].duration);
        t0_sum += static_cast<float>(start[s + 2 * k]) - static_cast<float>(2 * k) * T;
    }

    const float t0 = t0_sum / 6.0f;
    const float skew = std::clamp(high_sum / 6.0f - T, -0.35f * T, 0.50f * T);
    const float offset = 0.5f * T + 0.5f * skew;

    const float sync_end_t = t0 + static_cast<float>(PREAMBLE_BITS + SYNC_BITS - 1) * T + offset;
    if (sync_end_t >= static_cast<float>(total_ticks)) {
        return DecodeStatus::NeedMoreData;
    }

    size_t r = s;
    auto sample = [&](size_t bit_idx, uint8_t &level) -> bool {
        const float ts = t0 + static_cast<float>(bit_idx) * T + offset;
        while (r < runs.size() && ts >= static_cast<float>(start[r] + runs[r].duration)) {
            ++r;
        }
        if (r >= runs.size()) {
            return false;
        }
        level = runs[r].level;
        return true;
    };

    uint16_t sync = 0;
    for (size_t i = 0; i < SYNC_BITS; ++i) {
        uint8_t bit = 0;
        if (!sample(PREAMBLE_BITS + i, bit)) {
            return DecodeStatus::NeedMoreData;
        }
        sync = static_cast<uint16_t>((sync << 1) | bit);
    }

    // Ветка 1: короткий зонд наведения L1 (125 кбит/с, 6 байт: X, Y, CRC16)
    if (sync == PROBE_SYNC_WORD) {
        constexpr size_t kProbeBits = 6 * 8;
        const float end_t = t0 + static_cast<float>(PREAMBLE_BITS + SYNC_BITS + kProbeBits - 1) * T + offset;
        if (end_t >= static_cast<float>(total_ticks)) {
            return DecodeStatus::NeedMoreData;
        }
        uint8_t raw[6] = {};
        for (size_t bit_i = 0; bit_i < kProbeBits; ++bit_i) {
            uint8_t bit = 0;
            if (!sample(PREAMBLE_BITS + SYNC_BITS + bit_i, bit)) {
                return DecodeStatus::NeedMoreData;
            }
            raw[bit_i >> 3] |= static_cast<uint8_t>(bit << (7 - (bit_i & 7)));
        }
        const uint16_t rx_crc = static_cast<uint16_t>((static_cast<uint16_t>(raw[4]) << 8) | raw[5]);
        if (crc16_probe(raw, 4) != rx_crc) {
            return DecodeStatus::NoMatch;
        }
        out_probe.x = static_cast<uint16_t>((static_cast<uint16_t>(raw[0]) << 8) | raw[1]);
        out_probe.y = static_cast<uint16_t>((static_cast<uint16_t>(raw[2]) << 8) | raw[3]);
        is_probe = true;
        consumed_runs = (r < runs.size()) ? (r + 1) : runs.size();
        return DecodeStatus::Ok;
    }

    // Ветка 2: основной 255-байтовый пакет L2
    if (sync != SYNC_WORD) {
        return DecodeStatus::NoMatch;
    }

    const size_t stop_bit = PREAMBLE_BITS + SYNC_BITS + TOTAL_DATA_BITS;
    const float frame_end_t = t0 + static_cast<float>(stop_bit) * T + offset;
    if (frame_end_t >= static_cast<float>(total_ticks)) {
        return DecodeStatus::NeedMoreData;
    }

    std::memset(out_frame.data, 0, PACKET_SIZE);
    for (size_t bit_i = 0; bit_i < TOTAL_DATA_BITS; ++bit_i) {
        uint8_t bit = 0;
        if (!sample(PREAMBLE_BITS + SYNC_BITS + bit_i, bit)) {
            return DecodeStatus::NeedMoreData;
        }
        out_frame.data[bit_i >> 3] |= static_cast<uint8_t>(bit << (7 - (bit_i & 7)));
    }
    uint8_t stop = 0;
    if (!sample(stop_bit, stop) || stop != 1) {
        return DecodeStatus::NoMatch;
    }

    lfsr_xor(out_frame.data, PACKET_SIZE);
    out_frame.rate = spec->rate;
    is_probe = false;
    consumed_runs = (r < runs.size()) ? (r + 1) : runs.size();
    return DecodeStatus::Ok;
}

}  // namespace

Link::~Link()
{
    deinit();
}

bool IRAM_ATTR Link::on_rx_done(rmt_channel_handle_t, const rmt_rx_done_event_data_t *event, void *user)
{
    auto *self = static_cast<Link *>(user);
    uint32_t head = self->rx_ring_head_.load(std::memory_order_relaxed);
    const uint32_t tail = self->rx_ring_tail_.load(std::memory_order_acquire);

    for (size_t i = 0; i < event->num_symbols; ++i) {
        if ((head - tail) < kRxRingSymbols) {
            self->rx_ring_[head & kRxRingMask] = event->received_symbols[i];
            ++head;
        } else {
            self->rx_overflows_.fetch_add(1, std::memory_order_relaxed);
            break;
        }
    }

    // Если это последний кусок транзакции (сработал idle timeout), кладём маркер тишины
    uint32_t notify_bits = NOTIFY_RX_DATA;
    if (event->flags.is_last) {
        if ((head - tail) < kRxRingSymbols) {
            rmt_symbol_word_t eof_sym = {};
            eof_sym.val = 0;
            self->rx_ring_[head & kRxRingMask] = eof_sym;
            ++head;
        } else {
            self->rx_overflows_.fetch_add(1, std::memory_order_relaxed);
        }
        notify_bits |= NOTIFY_RX_REARM;
    }

    self->rx_ring_head_.store(head, std::memory_order_release);

    BaseType_t woken = pdFALSE;
    xTaskNotifyFromISR(self->rx_task_handle_, notify_bits, eSetBits, &woken);
    return woken == pdTRUE;
}

bool IRAM_ATTR Link::on_tx_done(rmt_channel_handle_t, const rmt_tx_done_event_data_t *, void *user)
{
    auto *self = static_cast<Link *>(user);
    if (!self->tx_data_mode_.load(std::memory_order_relaxed)) {
        return false;
    }
    self->tx_data_done_cnt_.fetch_add(1, std::memory_order_release);
    BaseType_t woken = pdFALSE;
    xTaskNotifyFromISR(self->tx_task_handle_, 1U, eSetBits, &woken);
    return woken == pdTRUE;
}

esp_err_t Link::begin(const Config &cfg)
{
    ESP_RETURN_ON_FALSE(cfg.tx_gpio != GPIO_NUM_NC && cfg.rx_gpio != GPIO_NUM_NC,
                        ESP_ERR_INVALID_ARG, TAG, "invalid TX/RX GPIO");
    const RateSpec *spec = find_rate_spec(cfg.rate);
    ESP_RETURN_ON_FALSE(spec != nullptr, ESP_ERR_INVALID_ARG, TAG, "unsupported rate");

    deinit();
    cfg_ = cfg;
    tx_bit_ticks_ = spec->bit_ticks;

    constexpr size_t kSlowestIdx = sizeof(kSpeedTable) / sizeof(kSpeedTable[0]) - 1;
    const uint32_t slowest_ticks = cfg_.auto_rx_rate ? kSpeedTable[kSlowestIdx].bit_ticks : tx_bit_ticks_;
    idle_ticks_ = std::min<uint32_t>(IDLE_BITS * slowest_ticks, MAX_IDLE_TICKS);

    rx_cfg_ = {};
    rx_cfg_.signal_range_min_ns = 2500;  // фильтр помех короче 1 мкс (бит на 125 кбит/с = 8 мкс)
    rx_cfg_.signal_range_max_ns =
        static_cast<uint32_t>(static_cast<uint64_t>(idle_ticks_) * 1'000'000'000ULL / RMT_RESOLUTION_HZ);
    rx_cfg_.flags.en_partial_rx = 1;     // потоковый приём без зависания на непрерывном сигнале

    ESP_LOGI(TAG, "RMT %u Hz | TX %u bps (%u ticks/bit) | idle %u us | auto_rx=%d",
             static_cast<unsigned>(RMT_RESOLUTION_HZ),
             static_cast<unsigned>(spec->bps),
             static_cast<unsigned>(tx_bit_ticks_),
             static_cast<unsigned>(rx_cfg_.signal_range_max_ns / 1000),
             cfg_.auto_rx_rate ? 1 : 0);

    tx_slot_q_ = xQueueCreate(TX_SLOTS, sizeof(TxSlot));
    rx_frame_q_ = xQueueCreate(8, sizeof(Frame));
    rx_probe_q_ = xQueueCreate(32, sizeof(Probe));
    tx_mutex_ = xSemaphoreCreateMutex();
    tx_credits_ = xSemaphoreCreateCounting(TX_SLOTS, TX_SLOTS);

    if (!tx_slot_q_ || !rx_frame_q_ || !rx_probe_q_ || !tx_mutex_ || !tx_credits_) {
        deinit();
        return ESP_ERR_NO_MEM;
    }

    rmt_rx_channel_config_t rx = {};
    rx.gpio_num = cfg_.rx_gpio;
    rx.clk_src = RMT_CLK_SRC_DEFAULT;
    rx.resolution_hz = RMT_RESOLUTION_HZ;
    rx.mem_block_symbols = RMT_MEM_SYMBOLS;
    rx.flags.invert_in = cfg_.rx_invert;
    esp_err_t err = rmt_new_rx_channel(&rx, &rx_chan_);
    if (err != ESP_OK) {
        deinit();
        return err;
    }

    rmt_tx_channel_config_t tx = {};
    tx.gpio_num = cfg_.tx_gpio;
    tx.clk_src = RMT_CLK_SRC_DEFAULT;
    tx.resolution_hz = RMT_RESOLUTION_HZ;
    tx.mem_block_symbols = RMT_MEM_SYMBOLS;
    tx.trans_queue_depth = 2;
    err = rmt_new_tx_channel(&tx, &tx_chan_);
    if (err != ESP_OK) {
        deinit();
        return err;
    }

    rmt_copy_encoder_config_t enc_cfg = {};
    err = rmt_new_copy_encoder(&enc_cfg, &encoder_);
    if (err != ESP_OK) {
        deinit();
        return err;
    }

    tx_bits_.reserve(PREAMBLE_BITS + SYNC_BITS + TOTAL_DATA_BITS + 1 + INTER_FRAME_GAP_BITS);
    tx_symbols_[0].reserve(tx_bits_.capacity() / 2 + 1);
    tx_symbols_[1].reserve(tx_bits_.capacity() / 2 + 1);
    idle_symbols_.assign(32, rmt_symbol_word_t{});
    for (auto &s : idle_symbols_) {
        s.level0 = 1;
        s.duration0 = tx_bit_ticks_ * 2U;
        s.level1 = 0;
        s.duration1 = tx_bit_ticks_ * 2U;
    }

    // Задачи оптики привязываем к Core 1, ДО регистрации ISR
    if (xTaskCreatePinnedToCore(rx_task_entry, "optical_rx", 6144, this, 10, &rx_task_handle_, 1) != pdPASS ||
        xTaskCreatePinnedToCore(tx_task_entry, "optical_tx", 4096, this, 9, &tx_task_handle_, 1) != pdPASS) {
        deinit();
        return ESP_ERR_NO_MEM;
    }

    rmt_rx_event_callbacks_t cbs = {};
    cbs.on_recv_done = on_rx_done;
    err = rmt_rx_register_event_callbacks(rx_chan_, &cbs, this);
    if (err == ESP_OK) {
        rmt_tx_event_callbacks_t tx_cbs = {};
        tx_cbs.on_trans_done = on_tx_done;
        err = rmt_tx_register_event_callbacks(tx_chan_, &tx_cbs, this);
    }
    if (err == ESP_OK) {
        err = rmt_enable(rx_chan_);
    }
    if (err == ESP_OK) {
        err = rmt_enable(tx_chan_);
    }
    if (err == ESP_OK) {
        err = arm_receiver();
    }
    if (err != ESP_OK) {
        deinit();
        return err;
    }
    return ESP_OK;
}

void Link::deinit()
{
    if (rx_chan_ != nullptr) {
        rmt_disable(rx_chan_);
        rmt_del_channel(rx_chan_);
        rx_chan_ = nullptr;
    }
    if (tx_chan_ != nullptr) {
        rmt_disable(tx_chan_);
        rmt_del_channel(tx_chan_);
        tx_chan_ = nullptr;
    }
    if (encoder_ != nullptr) {
        rmt_del_encoder(encoder_);
        encoder_ = nullptr;
    }
    if (rx_task_handle_ != nullptr) {
        vTaskDelete(rx_task_handle_);
        rx_task_handle_ = nullptr;
    }
    if (tx_task_handle_ != nullptr) {
        vTaskDelete(tx_task_handle_);
        tx_task_handle_ = nullptr;
    }
    if (tx_slot_q_ != nullptr) {
        vQueueDelete(tx_slot_q_);
        tx_slot_q_ = nullptr;
    }
    if (rx_frame_q_ != nullptr) {
        vQueueDelete(rx_frame_q_);
        rx_frame_q_ = nullptr;
    }
    if (rx_probe_q_ != nullptr) {
        vQueueDelete(rx_probe_q_);
        rx_probe_q_ = nullptr;
    }
    if (tx_mutex_ != nullptr) {
        vSemaphoreDelete(tx_mutex_);
        tx_mutex_ = nullptr;
    }
    rx_ring_head_.store(0, std::memory_order_relaxed);
    rx_ring_tail_.store(0, std::memory_order_relaxed);
    if (tx_credits_ != nullptr) {
        vSemaphoreDelete(tx_credits_);
        tx_credits_ = nullptr;
    }
    frames_ok_.store(0, std::memory_order_relaxed);
    rx_overflows_.store(0, std::memory_order_relaxed);
    rx_queue_drops_.store(0, std::memory_order_relaxed);
    idle_carrier_.store(false, std::memory_order_relaxed);
    last_signal_tick_.store(0, std::memory_order_relaxed);
    signal_seen_.store(false, std::memory_order_relaxed);
    probe_pending_.store(false, std::memory_order_relaxed);
    tx_data_mode_.store(false, std::memory_order_relaxed);
    tx_data_done_cnt_.store(0, std::memory_order_relaxed);
}

bool Link::has_signal(uint32_t max_age_ms) const
{
    if (!signal_seen_.load(std::memory_order_acquire)) {
        return false;
    }
    const uint32_t now = static_cast<uint32_t>(xTaskGetTickCount());
    const uint32_t last = last_signal_tick_.load(std::memory_order_relaxed);
    return (now - last) <= pdMS_TO_TICKS(max_age_ms);
}

void Link::reset_signal_timer()
{
    signal_seen_.store(false, std::memory_order_release);
}

esp_err_t Link::arm_receiver()
{
    return rmt_receive(rx_chan_, rx_dma_buf_, sizeof(rx_dma_buf_), &rx_cfg_);
}

esp_err_t Link::enqueue_tx(const uint8_t data[PACKET_SIZE], TickType_t timeout)
{
    if (!is_initialized() || !data) {
        return ESP_ERR_INVALID_ARG;
    }
    // Reserve before publishing to the queue and retain the credit until RMT finishes.
    if (xSemaphoreTake(tx_credits_, timeout) != pdTRUE) return ESP_ERR_NO_MEM;
    TxSlot slot;
    std::memcpy(slot.data, data, PACKET_SIZE);
    if (xQueueSend(tx_slot_q_, &slot, 0) == pdTRUE) {
        if (tx_task_handle_ != nullptr) {
            xTaskNotify(tx_task_handle_, 2U, eSetBits);
        }
        return ESP_OK;
    }
    xSemaphoreGive(tx_credits_);
    return ESP_ERR_NO_MEM;
}

uint8_t Link::free_tx_slots() const
{
    return tx_credits_ == nullptr ? 0 : static_cast<uint8_t>(uxSemaphoreGetCount(tx_credits_));
}

void Link::set_idle_carrier(bool enable)
{
    idle_carrier_.store(enable, std::memory_order_release);
    if (enable && tx_task_handle_ != nullptr) {
        xTaskNotify(tx_task_handle_, 4U, eSetBits);
    }
}

bool Link::receive(Frame &out, TickType_t timeout)
{
    if (rx_frame_q_ == nullptr) {
        return false;
    }
    return xQueueReceive(rx_frame_q_, &out, timeout) == pdTRUE;
}

void Link::tx_task_entry(void *arg)
{
    static_cast<Link *>(arg)->tx_task();
}

void Link::tx_task()
{
    TxSlot slot;
    rmt_transmit_config_t tc = {};  // loop_count = 0
    uint8_t in_flight = 0;
    uint8_t next_buf = 0;
    uint32_t handled_done = 0;
    bool holding_mutex = false;

    for (;;) {
        // 1. Закрываем кадры, завершившиеся в аппаратном RMT
        bool released = false;
        if (in_flight > 0) {
            const uint32_t done_now = tx_data_done_cnt_.load(std::memory_order_acquire);
            while (handled_done != done_now && in_flight > 0) {
                ++handled_done;
                --in_flight;
                xSemaphoreGive(tx_credits_);
                released = true;
            }
        }

        // 2. Сразу дозагружаем конвейер RMT (до 2 кадров в полёте) до уведомления ПК
        while (in_flight < 2 && xQueueReceive(tx_slot_q_, &slot, 0) == pdTRUE) {
            if (!holding_mutex) {
                if (xSemaphoreTake(tx_mutex_, portMAX_DELAY) != pdTRUE) {
                    xSemaphoreGive(tx_credits_);
                    released = true;
                    break;
                }
                holding_mutex = true;
                handled_done = tx_data_done_cnt_.load(std::memory_order_acquire);
                tx_data_mode_.store(true, std::memory_order_release);
            }

            auto &buf = tx_symbols_[next_buf];
            build_tx_symbols(slot.data, tx_bit_ticks_, tx_bits_, buf);
            const esp_err_t err = rmt_transmit(tx_chan_, encoder_, buf.data(),
                                               buf.size() * sizeof(rmt_symbol_word_t), &tc);
            if (err == ESP_OK) {
                ++in_flight;
                next_buf ^= 1U;
            } else {
                ESP_LOGE(TAG, "rmt_transmit failed: %s", esp_err_to_name(err));
                xSemaphoreGive(tx_credits_);
                released = true;
            }
        }

        // 3. Когда все кадры ушли из RMT — отдаём мьютекс для 0xCC или зондов
        if (in_flight == 0 && holding_mutex) {
            tx_data_mode_.store(false, std::memory_order_release);
            xSemaphoreGive(tx_mutex_);
            holding_mutex = false;
        }

        // 4. Сообщаем ПК о свободных слотах параллельно с передачей следующего кадра
        if (released) {
            const uint8_t free_now = free_tx_slots();
            if (free_now >= 2 && cfg_.on_tx_space != nullptr) {
                cfg_.on_tx_space(free_now, cfg_.on_tx_space_ctx);
            }
        }

        // 5. Если в RMT есть активная передача — ждём завершения кадра или нового пакета из UART
        if (in_flight > 0) {
            xTaskNotifyWait(0, UINT32_MAX, nullptr, pdMS_TO_TICKS(50));
            continue;
        }

        // 6. Очередь пакетов пуста: либо светим 0xCC, либо спим до события
        const bool idle_on = idle_carrier_.load(std::memory_order_acquire) && !idle_symbols_.empty();
        if (idle_on) {
            if (probe_pending_.load(std::memory_order_acquire)) {
                esp_rom_delay_us(100);
            }
            if (xSemaphoreTake(tx_mutex_, pdMS_TO_TICKS(20)) == pdTRUE) {
                if (idle_carrier_.load(std::memory_order_acquire) &&
                    !probe_pending_.load(std::memory_order_acquire) &&
                    uxQueueMessagesWaiting(tx_slot_q_) == 0) {
                    esp_err_t err = rmt_transmit(tx_chan_, encoder_, idle_symbols_.data(),
                                                 idle_symbols_.size() * sizeof(rmt_symbol_word_t), &tc);
                    if (err == ESP_OK) {
                        err = rmt_tx_wait_all_done(tx_chan_, -1);
                    }
                    if (err != ESP_OK) {
                        ESP_LOGE(TAG, "rmt idle carrier failed: %s", esp_err_to_name(err));
                        xSemaphoreGive(tx_mutex_);
                        vTaskDelay(pdMS_TO_TICKS(5));
                        continue;
                    }
                }
                xSemaphoreGive(tx_mutex_);
            }
        } else {
            xTaskNotifyWait(0, UINT32_MAX, nullptr, pdMS_TO_TICKS(10));
        }
    }
}

void Link::rx_task_entry(void *arg)
{
    static_cast<Link *>(arg)->rx_task();
}

void Link::rx_task()
{
    std::vector<PulseRun> runs;
    std::vector<uint32_t> start;
    runs.reserve(3000);
    start.reserve(3000);

    Frame f;
    Probe p;

    const auto decode_available = [&](bool ended) {
        while (!runs.empty()) {
            start.resize(runs.size());
            uint32_t t = 0;
            for (size_t i = 0; i < runs.size(); ++i) {
                start[i] = t;
                t += runs[i].duration;
            }

            bool decoded_any = false;
            bool need_more = false;
            size_t keep_from = runs.size();

            for (size_t s = 0; s < runs.size(); ++s) {
                if (runs[s].level != 1) {
                    continue;
                }
                bool is_probe = false;
                size_t consumed = 0;
                const DecodeStatus st = try_decode_at(runs, start, t, s, cfg_, f, p, is_probe, consumed);
                if (st == DecodeStatus::Ok) {
                    if (is_probe) {
                        xQueueSend(rx_probe_q_, &p, 0);
                    } else {
                        last_signal_tick_.store(static_cast<uint32_t>(xTaskGetTickCount()),
                                                std::memory_order_relaxed);
                        signal_seen_.store(true, std::memory_order_release);
                        if (xQueueSend(rx_frame_q_, &f, 0) == pdTRUE) {
                            frames_ok_.fetch_add(1, std::memory_order_relaxed);
                        } else {
                            rx_queue_drops_.fetch_add(1, std::memory_order_relaxed);
                        }
                    }
                    runs.erase(runs.begin(), runs.begin() + static_cast<ptrdiff_t>(consumed));
                    decoded_any = true;
                    break;
                }
                if (st == DecodeStatus::NeedMoreData && !ended) {
                    need_more = true;
                    keep_from = s;
                    break;
                }
            }
            if (decoded_any) {
                continue;
            }
            if (need_more) {
                if (keep_from > 0) {
                    runs.erase(runs.begin(), runs.begin() + static_cast<ptrdiff_t>(keep_from));
                }
                // Защита от переполнения при застрявшем шумном потоке
                if (runs.size() > 3500) {
                    runs.erase(runs.begin(), runs.begin() + 1000);
                }
                break;
            }
            // Ничего не нашлось — оставляем короткий хвост на случай границы преамбулы
            constexpr size_t kTailKeep = 24;
            if (runs.size() > kTailKeep) {
                runs.erase(runs.begin(), runs.end() - static_cast<ptrdiff_t>(kTailKeep));
            }
            break;
        }
        if (ended) runs.clear();
    };

    bool rearm = false;
    uint32_t handled_overflows = 0;
    uint32_t carrier_streak = 0;

    const uint32_t carrier_nom = tx_bit_ticks_ * 4U;              // Несущая 1100: 4 бита на период
    const uint32_t carrier_tol = carrier_nom / 5U;                // Допуск периода ±20%
    const uint32_t carrier_half_min = (tx_bit_ticks_ * 4U) / 3U;  // >= 1.33T (отсечка узких иголок ореола)
    const uint32_t carrier_half_max = (tx_bit_ticks_ * 8U) / 3U;  // <= 2.67T

    for (;;) {
        uint32_t rx_notify_bits = 0;
        xTaskNotifyWait(0, UINT32_MAX, &rx_notify_bits, rearm ? 1 : portMAX_DELAY);
        rearm = rearm || (rx_notify_bits & NOTIFY_RX_REARM);
        if (rearm) {
            rearm = arm_receiver() != ESP_OK;
        }

        uint32_t tail = rx_ring_tail_.load(std::memory_order_relaxed);
        const uint32_t head = rx_ring_head_.load(std::memory_order_acquire);
        const auto overflows = rx_overflows_.load(std::memory_order_relaxed);
        if (overflows != handled_overflows) {
            runs.clear();
            carrier_streak = 0;
            handled_overflows = overflows;
            rx_ring_tail_.store(head, std::memory_order_release);
            continue;
        }

        while (tail != head) {
            const rmt_symbol_word_t sym = rx_ring_[tail & kRxRingMask];
            ++tail;
            if (sym.val == 0) {
                // A timeout terminates the transaction. Never synthesize data or join its tail
                // to the next capture.
                carrier_streak = 0;
                decode_available(true);
                continue;
            }
	

	    // Детектор несущей 11001100: 24 симметричных периода подряд (~0.77 мс на 125 кбит/с)
            if (sym.level0 != sym.level1 &&
                sym.duration0 >= carrier_half_min && sym.duration0 <= carrier_half_max &&
                sym.duration1 >= carrier_half_min && sym.duration1 <= carrier_half_max) {
                const uint32_t period = static_cast<uint32_t>(sym.duration0) +
                                        static_cast<uint32_t>(sym.duration1);
                if (period >= carrier_nom - carrier_tol && period <= carrier_nom + carrier_tol) {
                    if (++carrier_streak >= 24U) {
                        last_signal_tick_.store(static_cast<uint32_t>(xTaskGetTickCount()),
                                                std::memory_order_relaxed);
                        signal_seen_.store(true, std::memory_order_release);
                        carrier_streak = 0;
                    }
                } else {
                    carrier_streak = 0;
                }
            } else {
                carrier_streak = 0;
            }

            append_phase(runs, sym.level0, sym.duration0);
            append_phase(runs, sym.level1, sym.duration1);
        }
        rx_ring_tail_.store(tail, std::memory_order_release);
        decode_available(false);
    }
}

esp_err_t Link::send_probe(uint16_t x, uint16_t y, uint8_t repeats, TickType_t timeout)
{
    if (!is_initialized() || tx_mutex_ == nullptr || repeats == 0) {
        return ESP_ERR_INVALID_STATE;
    }
    probe_pending_.store(true, std::memory_order_release);
    if (xSemaphoreTake(tx_mutex_, timeout) != pdTRUE) {
        probe_pending_.store(false, std::memory_order_release);
        return ESP_ERR_TIMEOUT;
    }

    build_probe_symbols(x, y, tx_bit_ticks_, tx_bits_, tx_symbols_[0]);
    rmt_transmit_config_t tc = {};
    esp_err_t err = ESP_OK;
    for (uint8_t i = 0; i < repeats && err == ESP_OK; ++i) {
        err = rmt_transmit(tx_chan_, encoder_, tx_symbols_[0].data(),
                           tx_symbols_[0].size() * sizeof(rmt_symbol_word_t), &tc);
        if (err == ESP_OK) {
            err = rmt_tx_wait_all_done(tx_chan_, -1);
        }
    }
    probe_pending_.store(false, std::memory_order_release);
    xSemaphoreGive(tx_mutex_);
    return err;
}

bool Link::receive_probe(Probe &out, TickType_t timeout)
{
    if (rx_probe_q_ == nullptr) {
        return false;
    }
    return xQueueReceive(rx_probe_q_, &out, timeout) == pdTRUE;
}

void Link::flush_probes()
{
    if (rx_probe_q_ != nullptr) {
        xQueueReset(rx_probe_q_);
    }
}

}  // namespace optical
