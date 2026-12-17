#include "adpd4100.h"

#if __STDC_HOSTED__
#include <stdio.h>
#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "Line %d: %s\n", __LINE__, #expr); return 1; } } while (0)
#else
#define CHECK(expr) do { if (!(expr)) return __LINE__; } while (0)
#endif

// Use literal wire values here so changes to the driver's constants are detectable.
static uint16_t regs[0x278];
static uint8_t fifo[512];
static unsigned pos, calls, delays, pops;
static int fail_cmd = -1, ignore_cmd = -1;
static bool connected;
static adpd4100_t dev;

void vTaskDelay(unsigned ticks)
{
    delays += ticks;
}

esp_err_t spi_bus_add_device(spi_host_device_t host, const spi_device_interface_config_t *cfg,
                             spi_device_handle_t *out)
{
    if (host != SPI2_HOST || cfg->command_bits != 16 || cfg->mode != 0 ||
        cfg->clock_speed_hz != 2000000 || cfg->spics_io_num != 10 ||
        cfg->flags != (SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_NO_DUMMY) || connected)
        return ESP_FAIL;
    connected = true;
    *out = regs;
    return ESP_OK;
}

esp_err_t spi_bus_remove_device(spi_device_handle_t handle)
{
    if (!connected || handle != regs) return ESP_FAIL;
    connected = false;
    return ESP_OK;
}

esp_err_t spi_device_polling_transmit(spi_device_handle_t handle, spi_transaction_t *t)
{
    ++calls;
    if (!connected || handle != regs || t->cmd == fail_cmd) return ESP_FAIL;
    unsigned addr = t->cmd >> 1;
    if (addr >= 0x278) return ESP_FAIL;
    if (t->cmd & 1) {
        if (t->length != 16 || t->rxlength || t->flags != SPI_TRANS_USE_TXDATA) return ESP_FAIL;
        if (t->cmd == ignore_cmd) return ESP_OK;
        uint16_t data = (t->tx_data[0] << 8) | t->tx_data[1];
        if (addr == 0xf && data == 0x8000) {
            for (unsigned i = 0; i < 0x278; ++i) regs[i] = 0;
            regs[8] = 0x02c2;
            pos = 0;
        } else if (addr == 0 && data == 0x8000) {
            regs[0] = 0;
            pos = 0;
        } else {
            regs[addr] = data;
        }
        return ESP_OK;
    }
    if (t->length || !t->rx_buffer || t->rxlength % 8 || t->rxlength > 512) return ESP_FAIL;
    uint8_t *p = t->rx_buffer;
    unsigned len = t->rxlength / 8;
    if (t->cmd == 0x005e) {
        if (pos + len > sizeof(fifo) || len > (regs[0] & 0x7ff)) return ESP_FAIL;
        for (unsigned i = 0; i < len; ++i) p[i] = fifo[pos++];
        regs[0] -= len;
        ++pops;
    } else {
        if ((len & 1) || addr + len / 2 > 0x278) return ESP_FAIL;
        for (unsigned i = 0; i < len; i += 2) {
            p[i] = regs[addr] >> 8;
            p[i + 1] = regs[addr++];
        }
    }
    return ESP_OK;
}

static int registers(void)
{
    uint8_t rev = 99;
    uint16_t value = 7;
    CHECK(adpd4100_probe(&dev, NULL) == ESP_ERR_INVALID_ARG);
    CHECK(adpd4100_init_desc(&dev, SPI2_HOST, -1, 1000, 3300) == ESP_ERR_INVALID_ARG);
    CHECK(adpd4100_init_desc(&dev, SPI2_HOST, 10, 24000001, 3300) == ESP_ERR_INVALID_ARG);
    CHECK(adpd4100_init_desc(&dev, SPI2_HOST, 10, ADPD4100_SPI_HZ, 3300) == ESP_OK);
    CHECK(adpd4100_init_desc(&dev, SPI2_HOST, 10, ADPD4100_SPI_HZ, 3300) == ESP_ERR_INVALID_STATE);
    CHECK(adpd4100_probe(&dev, &rev) == ESP_ERR_NOT_FOUND && rev == 99);
    regs[8] = 0x05c2;
    CHECK(adpd4100_probe(&dev, &rev) == ESP_OK && rev == 5);
    CHECK(adpd4100_write_reg(&dev, 0x277, 0x1234) == ESP_OK && regs[0x277] == 0x1234);
    CHECK(adpd4100_read_reg(&dev, 0x278, &value) == ESP_ERR_INVALID_ARG);
    CHECK(adpd4100_read_reg(&dev, 0x2f, &value) == ESP_ERR_INVALID_ARG);
    fail_cmd = 0x4ee;
    CHECK(adpd4100_read_reg(&dev, 0x277, &value) == ESP_FAIL && value == 7);
    fail_cmd = -1;
    CHECK(adpd4100_read_reg(&dev, 0x277, &value) == ESP_OK && value == 0x1234);
    regs[0x2e] = 2;
    for (unsigned i = 0; i < 8; ++i) regs[0x88+i] = 0x8000 + i;
    adpd4100_sample_t sample;
    CHECK(adpd4100_read_sample(&dev, 12, &sample) == ESP_ERR_INVALID_ARG);
    CHECK(adpd4100_read_sample(&dev, 11, &sample) == ESP_OK);
    CHECK(sample.signal[0] == 0x80018000 && sample.signal[1] == 0x80038002);
    CHECK(sample.dark[0] == 0x80058004 && sample.dark[1] == 0x80078006 && regs[0x2e] == 2);
    fail_cmd = 0x110;
    CHECK(adpd4100_read_sample(&dev, 11, &sample) == ESP_FAIL && regs[0x2e] == 2);
    fail_cmd = -1;
    return 0;
}

static int raw_fifo(void)
{
    const uint8_t data[] = {0x12, 0x34, 0xab, 0xcd};
    const uint32_t expect[] = {0x12, 0x1234, 0xab1234, 0xabcd1234};
    uint32_t value;
    for (unsigned i = 1; i <= 4; ++i) {
        CHECK(adpd4100_decode_field(data, i, &value) == ESP_OK);
        CHECK(value == expect[i-1]);
    }
    CHECK(adpd4100_decode_field(data, 0, &value) == ESP_ERR_INVALID_ARG);
    CHECK(adpd4100_decode_field(data, 5, &value) == ESP_ERR_INVALID_ARG);
    uint8_t buf[512];
    for (unsigned i = 0; i < 512; ++i) fifo[i] = (uint8_t)i;
    regs[0] = 513;
    CHECK(adpd4100_read_fifo(&dev, buf, 1) == ESP_ERR_INVALID_RESPONSE);
    regs[0] = 512;
    CHECK(adpd4100_read_fifo(&dev, buf, 513) == ESP_ERR_INVALID_ARG);
    CHECK(adpd4100_read_fifo(&dev, buf, 511) == ESP_OK && pops == 8 && pos == 511);
    for (unsigned i = 0; i < 511; ++i) CHECK(buf[i] == fifo[i]);
    CHECK(adpd4100_read_fifo(&dev, buf, 2) == ESP_ERR_NOT_FOUND && pos == 511);
    CHECK(adpd4100_read_fifo(&dev, buf, 1) == ESP_OK && buf[0] == 255);
    return 0;
}

static int profiles(void)
{
    adpd4100_ppg_slot_t slots[12];
    for (unsigned i = 0; i < 12; ++i) {
        slots[i] = (adpd4100_ppg_slot_t)ADPD4100_PPG_SLOT_DEFAULT();
        slots[i].input = i % 8 + 1;
        slots[i].led = (adpd4100_led_t)(i % 8);
        slots[i].current_code = i + 1;
    }
    unsigned before = calls;
    CHECK(adpd4100_configure_ppg(&dev, 1000, slots, 13) == ESP_ERR_INVALID_ARG);
    CHECK(adpd4100_configure_ppg(&dev, 100, slots, 4) == ESP_ERR_INVALID_ARG);
    slots[3].input = 9;
    CHECK(adpd4100_configure_ppg(&dev, 1000, slots, 4) == ESP_ERR_INVALID_ARG && calls == before);
    slots[3].input = 4;
    CHECK(adpd4100_configure_ppg(&dev, 1000000, slots, 12) == ESP_OK && delays);
    CHECK(regs[0xb4] == 0x10);
    CHECK(regs[0xd] == 0x4240 && regs[0xe] == 15 && regs[0x10] == 0xb00);
    CHECK(regs[0x1e2] == 0x3000 && regs[0x1e6] == 0x8800 && regs[0x270] == 4);
    ignore_cmd = 0x205;
    CHECK(adpd4100_configure_ppg(&dev, 1000, slots, 4) == ESP_ERR_INVALID_RESPONSE);
    CHECK(dev.ppg_slots == 0 && regs[0x10] == 0);
    ignore_cmd = -1;
    for (unsigned i = 0; i < 4; ++i) slots[i].led = (adpd4100_led_t)(2*i);
    for (unsigned period = 2000; period >= 500; period /= 2) {
        CHECK(adpd4100_configure_ppg(&dev, period, slots, 4) == ESP_OK);
        CHECK(regs[0xd] == period && regs[0xe] == 0 && regs[0xf] == 6);
        CHECK(regs[0x10] == 0x0300 && regs[0x107] == 0x0104 && regs[0x170] == 4);
        CHECK(regs[0x102] == 1 && regs[0x122] == 3 && regs[0x142] == 0x10 && regs[0x162] == 0x30);
        CHECK(regs[0x105] == 1 && regs[0x125] == 0x200 && regs[0x146] == 3 && regs[0x166] == 0x400);
        CHECK(adpd4100_start(&dev) == ESP_OK && regs[0x10] == 0x301);
        CHECK(adpd4100_stop(&dev) == ESP_OK && regs[0x10] == 0x300);
    }
    return 0;
}

static int frames(void)
{
    uint32_t out[24] = {99};
    size_t n = 5;
    regs[0] = 15;
    CHECK(adpd4100_read_frames(&dev, out, 24, &n) == ESP_ERR_NOT_FOUND && !n && !pos);
    regs[0] = 96;
    CHECK(adpd4100_read_frame(&dev, out, 3) == ESP_ERR_INVALID_SIZE && !pos && out[0] == 99);
    CHECK(adpd4100_read_frames(&dev, out, 24, &n) == ESP_OK && n == 4 && pos == 64);
    CHECK(out[0] == 0x02030001 && out[3] == 0x0e0f0c0d && out[15] == 0x3e3f3c3d);
    CHECK(adpd4100_read_frame(&dev, out, 24) == ESP_OK && pos == 80);
    CHECK(adpd4100_read_frames(&dev, out, 7, &n) == ESP_OK && n == 1 && pos == 96);
    regs[0] = 0x2010;
    CHECK(adpd4100_read_frame(&dev, out, 4) == ESP_ERR_INVALID_STATE && pos == 96);
    regs[0] = 0x4010;
    CHECK(adpd4100_read_frame(&dev, out, 4) == ESP_ERR_INVALID_STATE && pos == 96);
    CHECK(adpd4100_clear_fifo(&dev) == ESP_OK && !regs[0] && !pos);
    regs[0] = 16;
    fail_cmd = 0x5e;
    CHECK(adpd4100_read_frame(&dev, out, 4) == ESP_FAIL);
    fail_cmd = -1;
    CHECK(adpd4100_read_frame(&dev, out, 4) == ESP_ERR_INVALID_STATE);
    CHECK(adpd4100_clear_fifo(&dev) == ESP_OK);
    regs[0] = 16;
    CHECK(adpd4100_read_frame(&dev, out, 4) == ESP_OK);
    CHECK(adpd4100_write_reg(&dev, 0x110, 2) == ESP_OK);
    CHECK(adpd4100_read_frame(&dev, out, 4) == ESP_ERR_INVALID_STATE);
    return 0;
}

int main(void)
{
    int result = registers();
    if (!result) result = raw_fifo();
    if (!result) result = profiles();
    if (!result) result = frames();
    if (result) return result;
    CHECK(adpd4100_free_desc(&dev) == ESP_OK && !connected && !dev.spi);
    CHECK(adpd4100_free_desc(&dev) == ESP_ERR_INVALID_ARG);
    CHECK(adpd4100_init_desc(&dev, SPI2_HOST, 10, ADPD4100_SPI_HZ, 1600) == ESP_ERR_INVALID_ARG);
    CHECK(adpd4100_init_desc(&dev, SPI2_HOST, 10, ADPD4100_SPI_HZ, 1800) == ESP_OK);
    CHECK(adpd4100_reset(&dev) == ESP_OK && regs[0xb4] == 0x50);
    CHECK(adpd4100_free_desc(&dev) == ESP_OK);
    return 0;
}
