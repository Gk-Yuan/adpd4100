#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ADPD4100_SPI_HZ          2000000
#define ADPD4100_MAX_SLOTS       12
#define ADPD4100_FIFO_BYTES      512
#define ADPD4100_CHIP_ID         0xC2

/* Selected register addresses. Other documented registers are accessible by address. */
enum {
    ADPD4100_REG_FIFO_STATUS = 0x0000,
    ADPD4100_REG_INT_STATUS_DATA = 0x0001,
    ADPD4100_REG_FIFO_TH = 0x0006,
    ADPD4100_REG_INT_ACLEAR = 0x0007,
    ADPD4100_REG_CHIP_ID = 0x0008,
    ADPD4100_REG_TS_FREQ = 0x000D,
    ADPD4100_REG_TS_FREQH = 0x000E,
    ADPD4100_REG_SYS_CTL = 0x000F,
    ADPD4100_REG_OPMODE = 0x0010,
    ADPD4100_REG_INT_ENABLE_XD = 0x0014,
    ADPD4100_REG_INT_ENABLE_YD = 0x0015,
    ADPD4100_REG_FIFO_STATUS_BYTES = 0x001E,
    ADPD4100_REG_DATA_HOLD = 0x002E,
    ADPD4100_REG_FIFO_DATA = 0x002F,
    ADPD4100_REG_SIGNAL1_L_A = 0x0030,
    ADPD4100_REG_IO_ADJUST = 0x00B4,
    ADPD4100_REG_TS_CTRL_A = 0x0100,
    ADPD4100_SLOT_STRIDE = 0x20,
};

/** Zero-initialize before use. Private state. One owner task, or use an external mutex. */
typedef struct {
    spi_device_handle_t spi;
    uint8_t ppg_slots;
    bool fifo_uncertain;
    bool low_iovdd;
} adpd4100_t;

typedef struct {
    uint16_t bytes;
    bool overflow;
    bool underflow;
} adpd4100_fifo_status_t;

typedef enum {
    ADPD4100_GAIN_200K = 0,
    ADPD4100_GAIN_100K,
    ADPD4100_GAIN_50K,
    ADPD4100_GAIN_25K,
    ADPD4100_GAIN_12K5,
} adpd4100_gain_t;

typedef enum {
    ADPD4100_LED1A = 0, ADPD4100_LED1B,
    ADPD4100_LED2A, ADPD4100_LED2B,
    ADPD4100_LED3A, ADPD4100_LED3B,
    ADPD4100_LED4A, ADPD4100_LED4B,
} adpd4100_led_t;

/** Continuous-connect PPG, channel 1, one photodiode and one optional LED per slot. */
typedef struct {
    uint8_t input;               /**< IN1..IN8 (1..8). */
    adpd4100_led_t led;
    uint8_t current_code;        /**< Raw 0..127, 0 disables the LED. */
    adpd4100_gain_t gain;
    uint8_t pulses;              /**< 1..255 repeats, one integration per conversion. */
    uint16_t integ_offset;       /**< 13-bit integration offset in 1/32 us units. */
} adpd4100_ppg_slot_t;

#define ADPD4100_PPG_SLOT_DEFAULT() { .input = 1, .led = ADPD4100_LED1A, \
    .current_code = 0, .gain = ADPD4100_GAIN_50K, .pulses = 4, .integ_offset = 0x0214 }

typedef struct {
    uint32_t signal[2];          /**< Channel 1 then channel 2 (if enabled). */
    uint32_t dark[2];
} adpd4100_sample_t;

/** Attach to an initialized SPI bus. No sensor I/O. Pass the sensor's IOVDD
 * in mV (1700..3600). reset and configure_ppg apply the I/O setting. */
esp_err_t adpd4100_init_desc(adpd4100_t *dev, spi_host_device_t host, gpio_num_t cs,
                            int clock_hz, unsigned iovdd_mv);
/** Detach only. Stop sampling first. The bus remains owned by the caller. */
esp_err_t adpd4100_free_desc(adpd4100_t *dev);
/** Verify chip ID. Optionally return the silicon revision. */
esp_err_t adpd4100_probe(const adpd4100_t *dev, uint8_t *revision);
/** Restore defaults, apply IOVDD and discard the PPG profile. Task context only. */
esp_err_t adpd4100_reset(adpd4100_t *dev);

/** Single 16-bit register access. Use the FIFO API for 0x002F. */
esp_err_t adpd4100_read_reg(const adpd4100_t *dev, uint16_t reg, uint16_t *value);
/** For custom profiles. Raw writes invalidate the managed PPG frame layout. */
esp_err_t adpd4100_write_reg(adpd4100_t *dev, uint16_t reg, uint16_t value);
esp_err_t adpd4100_start(const adpd4100_t *dev);
esp_err_t adpd4100_stop(const adpd4100_t *dev);
/** One coherent snapshot of a slot (0=A..11=L). Can return a previous sample. */
esp_err_t adpd4100_read_sample(const adpd4100_t *dev, unsigned slot, adpd4100_sample_t *sample);

esp_err_t adpd4100_fifo_status(const adpd4100_t *dev, adpd4100_fifo_status_t *status);
esp_err_t adpd4100_clear_fifo(adpd4100_t *dev);
/** Pop exactly len bytes (1..512). ESP_ERR_NOT_FOUND if insufficient data.
 * A raw pop abandons managed PPG decoding. Discard output on errors. */
esp_err_t adpd4100_read_fifo(adpd4100_t *dev, uint8_t *data, size_t len);
/** Decode a single 1..4 byte field using datasheet Table 14. */
esp_err_t adpd4100_decode_field(const uint8_t *data, size_t len, uint32_t *value);

/** Validate, probe, reset, and program slots A onward. Both VC outputs use
 * TIA_VREF + 215 mV during acquisition. Leaves the device in standby.
 * period_us is 112..8388607 with the nominal 1 MHz oscillator.
 * Ensure all slots fit. On failure do not start until reconfigured. */
esp_err_t adpd4100_configure_ppg(adpd4100_t *dev, uint32_t period_us,
                                const adpd4100_ppg_slot_t *slots, size_t count);
/** Pop the oldest complete frame, one uint32_t per configured slot. Capacity
 * is in elements. ESP_ERR_NOT_FOUND means try later. On FIFO faults clear
 * the FIFO before retrying. Output is unchanged on error. */
esp_err_t adpd4100_read_frame(adpd4100_t *dev, uint32_t *signals, size_t capacity);

/** Like read_frame, but read up to 64 bytes in one FIFO transfer. Capacity
 * counts uint32_t elements. Output is frame-major. *frames is zero on error. */
esp_err_t adpd4100_read_frames(adpd4100_t *dev, uint32_t *signals, size_t capacity, size_t *frames);

#ifdef __cplusplus
}
#endif
