#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"

// ================= НАСТРОЙКИ =================

// Закомментируйте эту строку для новой платы (NEW)
#define OLD

#ifdef OLD
    #define BOARD_NAME      "OLD (TX:18, RX:17)"
    #define PIN_LASER_TX    18
    #define PIN_PHOTO_RX    17
#else
    #define BOARD_NAME      "NEW (TX:8, RX:18)"
    #define PIN_LASER_TX    8
    #define PIN_PHOTO_RX    18
#endif

// Частота меандра (Гц): 100 -> 1000 -> 10000 -> 50000 -> 100000
#define TEST_FREQ_HZ        50000

// 1 МГц -> 1 тик = 1 мкс (диапазон полупериода от 1 до 32767 мкс)
#define RMT_RES_HZ          1000000

// Сколько периодов (пар импульсов) захватывать за один замер
#define RX_BUF_SYMBOLS      128

// Пауза между замерами в терминале (мс)
#define PRINT_INTERVAL_MS   500

// =============================================

static const char *TAG = "LASER_TEST";

// Колбэк завершения приёма пачки символов (вызывается из прерывания)
static bool IRAM_ATTR rmt_rx_done_callback(rmt_channel_handle_t channel,
                                           const rmt_rx_done_event_data_t *edata,
                                           void *user_data)
{
    (void)channel;
    BaseType_t high_task_wakeup = pdFALSE;
    QueueHandle_t receive_queue = (QueueHandle_t)user_data;
    xQueueSendFromISR(receive_queue, edata, &high_task_wakeup);
    return high_task_wakeup == pdTRUE;
}

extern "C" void app_main(void)
{
    ESP_LOGI(TAG, "Старт теста | Плата: %s | Частота TX: %d Гц", BOARD_NAME, TEST_FREQ_HZ);

    // ---------------------------------------------------------
    // 1. НАСТРОЙКА ПЕРЕДАТЧИКА (RMT TX) В БЕСКОНЕЧНОМ ЦИКЛЕ
    // ---------------------------------------------------------
    rmt_channel_handle_t tx_chan = NULL;
    rmt_tx_channel_config_t tx_chan_cfg;
    memset(&tx_chan_cfg, 0, sizeof(tx_chan_cfg));
    tx_chan_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    tx_chan_cfg.gpio_num = (gpio_num_t)PIN_LASER_TX;
    tx_chan_cfg.mem_block_symbols = 48;
    tx_chan_cfg.resolution_hz = RMT_RES_HZ;
    tx_chan_cfg.trans_queue_depth = 4;
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_chan_cfg, &tx_chan));

    rmt_encoder_handle_t copy_encoder = NULL;
    rmt_copy_encoder_config_t copy_encoder_cfg;
    memset(&copy_encoder_cfg, 0, sizeof(copy_encoder_cfg));
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy_encoder_cfg, &copy_encoder));
    ESP_ERROR_CHECK(rmt_enable(tx_chan));

    uint16_t half_period_us = (uint16_t)(RMT_RES_HZ / (TEST_FREQ_HZ * 2));
    if (half_period_us == 0) {
        half_period_us = 1;
    }

    static rmt_symbol_word_t tx_symbol;
    memset(&tx_symbol, 0, sizeof(tx_symbol));
    tx_symbol.level0 = 1;
    tx_symbol.duration0 = half_period_us;
    tx_symbol.level1 = 0;
    tx_symbol.duration1 = half_period_us;

    rmt_transmit_config_t tx_cfg;
    memset(&tx_cfg, 0, sizeof(tx_cfg));
    tx_cfg.loop_count = -1; // Бесконечный аппаратный цикл
    ESP_ERROR_CHECK(rmt_transmit(tx_chan, copy_encoder, &tx_symbol, sizeof(tx_symbol), &tx_cfg));
    ESP_LOGI(TAG, "Лазер запущен: GPIO %d, полупериод = %u мкс", PIN_LASER_TX, half_period_us);

    // ---------------------------------------------------------
    // 2. НАСТРОЙКА ПРИЁМНИКА (RMT RX)
    // ---------------------------------------------------------
    rmt_channel_handle_t rx_chan = NULL;
    rmt_rx_channel_config_t rx_chan_cfg;
    memset(&rx_chan_cfg, 0, sizeof(rx_chan_cfg));
    rx_chan_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    rx_chan_cfg.gpio_num = (gpio_num_t)PIN_PHOTO_RX;
    rx_chan_cfg.mem_block_symbols = 48;
    rx_chan_cfg.resolution_hz = RMT_RES_HZ;
    ESP_ERROR_CHECK(rmt_new_rx_channel(&rx_chan_cfg, &rx_chan));

    QueueHandle_t receive_queue = xQueueCreate(1, sizeof(rmt_rx_done_event_data_t));
    rmt_rx_event_callbacks_t cbs;
    memset(&cbs, 0, sizeof(cbs));
    cbs.on_recv_done = rmt_rx_done_callback;
    ESP_ERROR_CHECK(rmt_rx_register_event_callbacks(rx_chan, &cbs, receive_queue));
    ESP_ERROR_CHECK(rmt_enable(rx_chan));

    rmt_symbol_word_t raw_symbols[RX_BUF_SYMBOLS];
    rmt_receive_config_t rx_cfg;
    memset(&rx_cfg, 0, sizeof(rx_cfg));
    rx_cfg.signal_range_min_ns = 1000;     // Фильтр помех короче 1 мкс
    rx_cfg.signal_range_max_ns = 20000000; // 20 мс — порог тишины (от 50 Гц и выше)
    rx_cfg.flags.en_partial_rx = 1; // Отдавать данные порциями, не дожидаясь паузы
    // ---------------------------------------------------------
    // 3. ОСНОВНОЙ ЦИКЛ ПРИЁМА И ВЫВОДА В ТЕРМИНАЛ
    // ---------------------------------------------------------
    rmt_rx_done_event_data_t rx_data;

    while (1) {
        xQueueReset(receive_queue);
        ESP_ERROR_CHECK(rmt_receive(rx_chan, raw_symbols, sizeof(raw_symbols), &rx_cfg));

        if (xQueueReceive(receive_queue, &rx_data, pdMS_TO_TICKS(1000)) == pdPASS) {
            // Останавливаем приём, чтобы ISR не перезаписывал буфер во время печати
            ESP_ERROR_CHECK(rmt_disable(rx_chan));

            uint32_t sum_high = 0, sum_low = 0;
            uint32_t cnt_high = 0, cnt_low = 0;

            for (size_t i = 0; i < rx_data.num_symbols; i++) {
                rmt_symbol_word_t s = rx_data.received_symbols[i];
                if (s.duration0 > 0) {
                    if (s.level0) { sum_high += s.duration0; cnt_high++; }
                    else          { sum_low  += s.duration0; cnt_low++;  }
                }
                if (s.duration1 > 0) {
                    if (s.level1) { sum_high += s.duration1; cnt_high++; }
                    else          { sum_low  += s.duration1; cnt_low++;  }
                }
            }

            uint32_t avg_h = cnt_high ? (sum_high / cnt_high) : 0;
            uint32_t avg_l = cnt_low  ? (sum_low  / cnt_low)  : 0;
            uint32_t period = avg_h + avg_l;
            uint32_t freq_hz = period ? (1000000 / period) : 0;

            printf("\n[RX OK] Символов: %2u | Freq: ~%6lu Гц | HIGH: %4lu мкс | LOW: %4lu мкс\n",
                   (unsigned)rx_data.num_symbols,
                   (unsigned long)freq_hz,
                   (unsigned long)avg_h,
                   (unsigned long)avg_l);

            printf("  Срез: ");
            size_t show = rx_data.num_symbols < 8 ? rx_data.num_symbols : 8;
            for (size_t i = 0; i < show; i++) {
                rmt_symbol_word_t s = rx_data.received_symbols[i];
                printf("%c%u %c%u ",
                       s.level0 ? '^' : '_', (unsigned)s.duration0,
                       s.level1 ? '^' : '_', (unsigned)s.duration1);
            }
            printf("\n");

            ESP_ERROR_CHECK(rmt_enable(rx_chan));
        } else {
            printf("[NO SIGNAL] Луч не пойман (проверьте юстировку или компаратор)\n");
            ESP_ERROR_CHECK(rmt_disable(rx_chan));
            ESP_ERROR_CHECK(rmt_enable(rx_chan));
        }

        vTaskDelay(pdMS_TO_TICKS(PRINT_INTERVAL_MS));
    }
}
