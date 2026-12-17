#include <inttypes.h>
#include "adpd4100.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "adpd4100";

#define SLOT(name) { \
    .input = CONFIG_ADPD_EXAMPLE_##name##_INPUT, \
    .led = CONFIG_ADPD_EXAMPLE_##name##_LED, \
    .current_code = CONFIG_ADPD_EXAMPLE_##name##_CODE, \
    .gain = ADPD4100_GAIN_50K, .pulses = CONFIG_ADPD_EXAMPLE_PULSES, \
    .integ_offset = 0x0214, \
}

static const adpd4100_ppg_slot_t pairs[] = { SLOT(A), SLOT(B), SLOT(C), SLOT(D) };
enum { PAIRS = sizeof(pairs) / sizeof(pairs[0]), BATCH = 4 };

static esp_err_t capture(adpd4100_t *dev)
{
    uint32_t data[BATCH * PAIRS];
    unsigned frames = 0, losses = 0;
    int64_t start = esp_timer_get_time();
    int64_t last = start;

    // Ten seconds of acquisition. Keep logging and BLE work out of the hot path.
    while (esp_timer_get_time() - start < 10000000) {
        size_t n;
        esp_err_t err = adpd4100_read_frames(dev, data, BATCH * PAIRS, &n);
        if (err == ESP_ERR_NOT_FOUND) {
            if (esp_timer_get_time() - last > 2500000) return ESP_ERR_TIMEOUT;
            vTaskDelay(1);
            continue;
        }
        if (err == ESP_ERR_INVALID_STATE) {
            adpd4100_fifo_status_t status;
            err = adpd4100_fifo_status(dev, &status);
            if (err != ESP_OK) return err;
            if (!status.overflow && !status.underflow) return ESP_ERR_INVALID_STATE;
            ++losses;
            err = adpd4100_clear_fifo(dev);
            if (err != ESP_OK) return err;
            continue;
        }
        if (err != ESP_OK) return err;
        last = esp_timer_get_time();
        // To stream, copy n * PAIRS values to a queue here, in A,B,C,D order.
        if (!frames) {
            ESP_LOGI(TAG, "First A,B,C,D: %" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32,
                     data[0], data[1], data[2], data[3]);
        }
        frames += n;
    }
    int64_t elapsed = esp_timer_get_time() - start;
    ESP_LOGI(TAG, "%u frames, %.1f delivered samples/s per pair, %u FIFO faults",
             frames, frames * 1000000.0 / elapsed, losses);
    return losses || !frames ? ESP_FAIL : ESP_OK;
}

static esp_err_t collect(adpd4100_t *dev)
{
    uint8_t revision;
    esp_err_t err = ESP_ERR_NOT_FOUND;
    for (unsigned i = 0; i < 20; ++i) {
        err = adpd4100_probe(dev, &revision);
        if (err == ESP_OK) break;
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (err != ESP_OK) return err;
    ESP_LOGI(TAG, "Chip 0x%02x, revision %u", ADPD4100_CHIP_ID, revision);

    const uint32_t hz = CONFIG_ADPD_EXAMPLE_RATE;
    const uint32_t period = (1000000u + hz / 2) / hz;
    err = adpd4100_configure_ppg(dev, period, pairs, PAIRS);
    if (err != ESP_OK) return err;
    err = adpd4100_start(dev);
    if (err == ESP_OK) err = capture(dev);
    esp_err_t stop_err = adpd4100_stop(dev);
    return stop_err == ESP_OK ? err : stop_err;
}

void app_main(void)
{
    const spi_bus_config_t bus = {
        .mosi_io_num = CONFIG_ADPD_EXAMPLE_MOSI,
        .miso_io_num = CONFIG_ADPD_EXAMPLE_MISO,
        .sclk_io_num = CONFIG_ADPD_EXAMPLE_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };
    adpd4100_t dev = {0};
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_DISABLED));
    ESP_ERROR_CHECK(adpd4100_init_desc(&dev, SPI2_HOST, CONFIG_ADPD_EXAMPLE_CS,
                                       ADPD4100_SPI_HZ, CONFIG_ADPD_EXAMPLE_IOVDD_MV));
    esp_err_t err = collect(&dev);
    if (err != ESP_OK) ESP_LOGE(TAG, "Collection failed: %s", esp_err_to_name(err));
    ESP_ERROR_CHECK(adpd4100_free_desc(&dev));
    ESP_ERROR_CHECK(spi_bus_free(SPI2_HOST));
}
