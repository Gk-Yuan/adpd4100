#pragma once
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

enum { SPI2_HOST = 1, SPI_DEVICE_HALFDUPLEX = 16, SPI_DEVICE_NO_DUMMY = 64,
       SPI_TRANS_USE_TXDATA = 8 };
typedef int spi_host_device_t;
typedef void *spi_device_handle_t;
typedef struct {
    int command_bits, mode, clock_speed_hz, spics_io_num, cs_ena_pretrans, cs_ena_posttrans;
    int flags, queue_size;
} spi_device_interface_config_t;
typedef struct {
    uint16_t cmd;
    unsigned flags;
    size_t length, rxlength;
    uint8_t tx_data[4];
    void *rx_buffer;
} spi_transaction_t;

esp_err_t spi_bus_add_device(spi_host_device_t, const spi_device_interface_config_t *, spi_device_handle_t *);
esp_err_t spi_bus_remove_device(spi_device_handle_t);
esp_err_t spi_device_polling_transmit(spi_device_handle_t, spi_transaction_t *);
