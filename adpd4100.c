#include "adpd4100.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TRY(call) do { esp_err_t rc_ = (call); if (rc_ != ESP_OK) return rc_; } while (0)

enum {
    LAST_REG = 0x0277,
    BURST_BYTES = 64,   // Also works on a non-DMA ESP32-S3 bus.
    FIFO_CLEAR = 0x8000,
    FIFO_UNDERFLOW = 0x4000,
    FIFO_OVERFLOW = 0x2000,
    FIFO_COUNT = 0x07FF,
    SYS_RESET = 0x8000,
    SYS_INTERNAL_1MHZ = 0x0006,
    MODE_GO = 1,
};

static bool attached(const adpd4100_t *dev)
{
    return dev && dev->spi;
}

esp_err_t adpd4100_init_desc(adpd4100_t *dev, spi_host_device_t host, gpio_num_t cs,
                            int clock_hz, unsigned iovdd_mv)
{
    if (!dev || !GPIO_IS_VALID_OUTPUT_GPIO(cs) || clock_hz <= 0 || clock_hz > 24000000 ||
        iovdd_mv < 1700 || iovdd_mv > 3600)
        return ESP_ERR_INVALID_ARG;
    if (dev->spi) return ESP_ERR_INVALID_STATE;

    const spi_device_interface_config_t cfg = {
        .command_bits = 16,
        .mode = 0,
        .clock_speed_hz = clock_hz,
        .spics_io_num = cs,
        .cs_ena_pretrans = 1,
        .cs_ena_posttrans = 1,
        .flags = SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_NO_DUMMY,
        .queue_size = 1,
    };
    spi_device_handle_t spi;
    TRY(spi_bus_add_device(host, &cfg, &spi));
    *dev = (adpd4100_t){ .spi = spi, .low_iovdd = iovdd_mv < 3000 };
    return ESP_OK;
}

esp_err_t adpd4100_free_desc(adpd4100_t *dev)
{
    if (!attached(dev)) return ESP_ERR_INVALID_ARG;
    TRY(spi_bus_remove_device(dev->spi));
    *dev = (adpd4100_t){0};
    return ESP_OK;
}

// Rev. 0, Figures 26 and 27. Bit zero is high for write and low for read.
// The command phase and payload share one assertion of CS.
static esp_err_t read_bytes(const adpd4100_t *dev, uint16_t reg, uint8_t *data, size_t len)
{
    spi_transaction_t t = {
        .cmd = (uint16_t)(reg << 1),
        .rxlength = len * 8,
        .rx_buffer = data,
    };
    return spi_device_polling_transmit(dev->spi, &t);
}

static esp_err_t write_word(const adpd4100_t *dev, uint16_t reg, uint16_t value)
{
    spi_transaction_t t = {
        .cmd = (uint16_t)((reg << 1) | 1),
        .flags = SPI_TRANS_USE_TXDATA,
        .length = 16,
        .tx_data = { (uint8_t)(value >> 8), (uint8_t)value },
    };
    return spi_device_polling_transmit(dev->spi, &t);
}

static uint16_t word(const uint8_t *p)
{
    return ((uint16_t)p[0] << 8) | p[1];
}

static uint32_t pair(const uint8_t *p)
{
    return word(p) | ((uint32_t)word(p + 2) << 16);
}

esp_err_t adpd4100_read_reg(const adpd4100_t *dev, uint16_t reg, uint16_t *value)
{
    if (!attached(dev) || !value || reg > LAST_REG || reg == ADPD4100_REG_FIFO_DATA)
        return ESP_ERR_INVALID_ARG;
    uint8_t data[2];
    TRY(read_bytes(dev, reg, data, sizeof(data)));
    *value = word(data);
    return ESP_OK;
}

esp_err_t adpd4100_write_reg(adpd4100_t *dev, uint16_t reg, uint16_t value)
{
    if (!attached(dev) || reg > LAST_REG || reg == ADPD4100_REG_FIFO_DATA)
        return ESP_ERR_INVALID_ARG;
    dev->ppg_slots = 0;
    return write_word(dev, reg, value);
}

esp_err_t adpd4100_probe(const adpd4100_t *dev, uint8_t *revision)
{
    uint16_t id;
    TRY(adpd4100_read_reg(dev, ADPD4100_REG_CHIP_ID, &id));
    if ((id & 0xff) != ADPD4100_CHIP_ID) return ESP_ERR_NOT_FOUND;
    if (revision) *revision = (uint8_t)(id >> 8);
    return ESP_OK;
}

esp_err_t adpd4100_reset(adpd4100_t *dev)
{
    TRY(adpd4100_write_reg(dev, ADPD4100_REG_SYS_CTL, SYS_RESET));
    vTaskDelay(pdMS_TO_TICKS(1) + 1);
    uint16_t ctl;
    TRY(adpd4100_read_reg(dev, ADPD4100_REG_SYS_CTL, &ctl));
    if (ctl != 0) return ESP_ERR_INVALID_RESPONSE;
    // LOW_IOVDD_EN must be cleared at 3 V and above. Bit 4 must stay set.
    uint16_t io = dev->low_iovdd ? 0x0050 : 0x0010;
    TRY(write_word(dev, ADPD4100_REG_IO_ADJUST, io));
    TRY(adpd4100_read_reg(dev, ADPD4100_REG_IO_ADJUST, &ctl));
    if (ctl != io) return ESP_ERR_INVALID_RESPONSE;
    dev->fifo_uncertain = false;
    return ESP_OK;
}

static esp_err_t set_running(const adpd4100_t *dev, bool run)
{
    uint16_t mode;
    TRY(adpd4100_read_reg(dev, ADPD4100_REG_OPMODE, &mode));
    uint16_t desired = run ? (mode | MODE_GO) : (mode & ~MODE_GO);
    if (desired == mode) return ESP_OK;
    TRY(write_word(dev, ADPD4100_REG_OPMODE, desired));
    TRY(adpd4100_read_reg(dev, ADPD4100_REG_OPMODE, &mode));
    return mode == desired ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

esp_err_t adpd4100_start(const adpd4100_t *dev)
{
    return set_running(dev, true);
}

esp_err_t adpd4100_stop(const adpd4100_t *dev)
{
    return set_running(dev, false);
}

esp_err_t adpd4100_read_sample(const adpd4100_t *dev, unsigned slot, adpd4100_sample_t *sample)
{
    if (!sample || slot >= ADPD4100_MAX_SLOTS) return ESP_ERR_INVALID_ARG;
    uint16_t hold;
    TRY(adpd4100_read_reg(dev, ADPD4100_REG_DATA_HOLD, &hold));
    TRY(write_word(dev, ADPD4100_REG_DATA_HOLD, hold | (1u << slot)));
    uint8_t data[16];
    esp_err_t err = read_bytes(dev, ADPD4100_REG_SIGNAL1_L_A + 8 * slot, data, sizeof(data));
    // Release our latch even when the SPI read failed. Preserve other slots.
    esp_err_t restore = write_word(dev, ADPD4100_REG_DATA_HOLD, hold);
    if (err != ESP_OK) return err;
    if (restore != ESP_OK) return restore;
    *sample = (adpd4100_sample_t){
        .signal = { pair(data), pair(data + 4) },
        .dark = { pair(data + 8), pair(data + 12) },
    };
    return ESP_OK;
}

esp_err_t adpd4100_fifo_status(const adpd4100_t *dev, adpd4100_fifo_status_t *status)
{
    if (!status) return ESP_ERR_INVALID_ARG;
    uint16_t raw;
    TRY(adpd4100_read_reg(dev, ADPD4100_REG_FIFO_STATUS, &raw));
    if ((raw & FIFO_COUNT) > ADPD4100_FIFO_BYTES) return ESP_ERR_INVALID_RESPONSE;
    *status = (adpd4100_fifo_status_t){
        .bytes = raw & FIFO_COUNT,
        .overflow = (raw & FIFO_OVERFLOW) != 0,
        .underflow = (raw & FIFO_UNDERFLOW) != 0,
    };
    return ESP_OK;
}

esp_err_t adpd4100_clear_fifo(adpd4100_t *dev)
{
    if (!attached(dev)) return ESP_ERR_INVALID_ARG;
    TRY(write_word(dev, ADPD4100_REG_FIFO_STATUS, FIFO_CLEAR));
    dev->fifo_uncertain = false;
    return ESP_OK;
}

static esp_err_t available(const adpd4100_t *dev, size_t *bytes)
{
    if (dev->fifo_uncertain) return ESP_ERR_INVALID_STATE;
    adpd4100_fifo_status_t status;
    TRY(adpd4100_fifo_status(dev, &status));
    if (status.overflow || status.underflow) return ESP_ERR_INVALID_STATE;
    *bytes = status.bytes;
    return ESP_OK;
}

static esp_err_t pop(adpd4100_t *dev, uint8_t *data, size_t len)
{
    // A failed transfer may have clocked out part of a frame.
    dev->fifo_uncertain = true;
    while (len) {
        size_t n = len > BURST_BYTES ? BURST_BYTES : len;
        TRY(read_bytes(dev, ADPD4100_REG_FIFO_DATA, data, n));
        data += n;
        len -= n;
    }
    dev->fifo_uncertain = false;
    return ESP_OK;
}

esp_err_t adpd4100_read_fifo(adpd4100_t *dev, uint8_t *data, size_t len)
{
    if (!attached(dev) || !data || !len || len > ADPD4100_FIFO_BYTES)
        return ESP_ERR_INVALID_ARG;
    size_t bytes;
    TRY(available(dev, &bytes));
    if (bytes < len) return ESP_ERR_NOT_FOUND;
    dev->ppg_slots = 0;
    return pop(dev, data, len);
}

esp_err_t adpd4100_decode_field(const uint8_t *data, size_t len, uint32_t *value)
{
    if (!data || !value) return ESP_ERR_INVALID_ARG;
    switch (len) {
    case 1: *value = data[0]; break;
    case 2: *value = word(data); break;
    case 3: *value = word(data) | ((uint32_t)data[2] << 16); break;
    case 4: *value = pair(data); break;
    default: return ESP_ERR_INVALID_ARG;
    }
    return ESP_OK;
}

// SPI has no device acknowledgement. Check the static profile as we program it.
static esp_err_t program(const adpd4100_t *dev, uint16_t reg, uint16_t value)
{
    uint16_t check;
    TRY(write_word(dev, reg, value));
    TRY(adpd4100_read_reg(dev, reg, &check));
    return check == value ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

static esp_err_t configure_slot(const adpd4100_t *dev, unsigned index,
                                const adpd4100_ppg_slot_t *slot)
{
    // Table 18, continuous connect. Start from reset defaults for unused fields.
    const uint16_t base = ADPD4100_REG_TS_CTRL_A + ADPD4100_SLOT_STRIDE * index;
    const unsigned input = slot->input - 1;
    const uint16_t route = (input % 2 ? 3u : 1u) << (4 * (input / 2));
    const unsigned driver = (unsigned)slot->led / 2;
    const uint16_t power = slot->current_code | ((slot->led & 1u) << 7);

    TRY(program(dev, base + 0x01, 0x40DA)); // 8 us precondition, TIA/BPF/integrator/ADC
    TRY(program(dev, base + 0x02, route));
    TRY(program(dev, base + 0x03, 0x5082)); // PRECON=5, VC1_SEL=VC2_SEL=2
    TRY(program(dev, base + 0x04, 0x03C0 | slot->gain));
    TRY(program(dev, base + 0x05 + driver / 2, power << (8 * (driver % 2))));
    TRY(program(dev, base + 0x07, 0x0100 | slot->pulses));
    TRY(program(dev, base + 0x09, 0x0210)); // 2 us LED pulse at 16 us
    TRY(program(dev, base + 0x0A, 3));      // LED width + 1 us
    TRY(program(dev, base + 0x0B, slot->integ_offset));
    return program(dev, base + 0x10, 4);    // One unshifted 32-bit signal
}

esp_err_t adpd4100_configure_ppg(adpd4100_t *dev, uint32_t period_us,
                                const adpd4100_ppg_slot_t *slots, size_t count)
{
    if (!attached(dev) || !slots || !count || count > ADPD4100_MAX_SLOTS ||
        period_us < 112 || period_us > 0x7FFFFF)
        return ESP_ERR_INVALID_ARG;

    uint32_t pulse_time = 0;
    for (size_t i = 0; i < count; ++i) {
        const adpd4100_ppg_slot_t *s = &slots[i];
        if (!s->input || s->input > 8 || (unsigned)s->led > ADPD4100_LED4B ||
            s->current_code > 127 || (unsigned)s->gain > ADPD4100_GAIN_12K5 ||
            !s->pulses || s->integ_offset > 0x1FFF)
            return ESP_ERR_INVALID_ARG;
        // Necessary lower bound only. See the automatic period calculation on p. 29.
        pulse_time += 9u * s->pulses;
    }
    if (period_us < pulse_time) return ESP_ERR_INVALID_ARG;

    TRY(adpd4100_probe(dev, NULL));
    TRY(adpd4100_reset(dev));
    TRY(program(dev, ADPD4100_REG_SYS_CTL, SYS_INTERNAL_1MHZ));
    TRY(program(dev, ADPD4100_REG_TS_FREQ, (uint16_t)period_us));
    TRY(program(dev, ADPD4100_REG_TS_FREQH, period_us >> 16));
    for (size_t i = 0; i < count; ++i)
        TRY(configure_slot(dev, i, &slots[i]));
    TRY(program(dev, ADPD4100_REG_OPMODE, (count - 1) << 8));
    TRY(adpd4100_clear_fifo(dev));
    dev->ppg_slots = (uint8_t)count;
    return ESP_OK;
}

esp_err_t adpd4100_read_frames(adpd4100_t *dev, uint32_t *signals, size_t capacity, size_t *frames)
{
    if (!frames) return ESP_ERR_INVALID_ARG;
    *frames = 0;
    if (!attached(dev) || !signals) return ESP_ERR_INVALID_ARG;
    size_t slots = dev->ppg_slots;
    if (!slots) return ESP_ERR_INVALID_STATE;
    if (capacity < slots) return ESP_ERR_INVALID_SIZE;

    size_t bytes;
    TRY(available(dev, &bytes));
    size_t n = bytes / (4 * slots);
    if (!n) return ESP_ERR_NOT_FOUND;
    uint8_t data[BURST_BYTES];
    if (n > capacity / slots) n = capacity / slots;
    if (n > sizeof(data) / (4 * slots)) n = sizeof(data) / (4 * slots);
    TRY(pop(dev, data, n * slots * 4));
    for (size_t i = 0; i < n * slots; ++i)
        signals[i] = pair(data + 4 * i);
    *frames = n;
    return ESP_OK;
}

esp_err_t adpd4100_read_frame(adpd4100_t *dev, uint32_t *signals, size_t capacity)
{
    if (dev && capacity > dev->ppg_slots) capacity = dev->ppg_slots;
    size_t frames;
    return adpd4100_read_frames(dev, signals, capacity, &frames);
}
