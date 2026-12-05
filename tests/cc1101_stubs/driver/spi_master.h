#pragma once
#include "gpio.h"
#include "esp_idf_version.h"
#include <cstddef>
#include <cstdint>
using spi_host_device_t = int;
using spi_device_handle_t = void *;
constexpr int SPI2_HOST = 1, SPI_DMA_CH_AUTO = 0;
constexpr unsigned SPI_DEVICE_NO_DUMMY = 1, SPI_TRANS_USE_TXDATA = 2, SPI_TRANS_USE_RXDATA = 4;
struct spi_bus_config_t {
  int mosi_io_num, miso_io_num, sclk_io_num, quadwp_io_num, quadhd_io_num, max_transfer_sz;
};
struct spi_device_interface_config_t {
  int mode;
  int command_bits, address_bits, dummy_bits, cs_ena_pretrans, cs_ena_posttrans;
  int clock_speed_hz, input_delay_ns, spics_io_num;
  unsigned flags;
  int queue_size;
};
struct spi_transaction_t {
  unsigned flags{};
  size_t length{}, rxlength{};
  union { const void *tx_buffer; uint8_t tx_data[4]; };
  union { void *rx_buffer; uint8_t rx_data[4]; };
};
esp_err_t spi_device_transmit(spi_device_handle_t, spi_transaction_t *);
inline esp_err_t spi_bus_initialize(spi_host_device_t, const spi_bus_config_t *, int) { return ESP_OK; }
esp_err_t spi_bus_add_device(spi_host_device_t, const spi_device_interface_config_t *, spi_device_handle_t *);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
esp_err_t spi_device_get_actual_freq(spi_device_handle_t, int *);
#endif

inline esp_err_t spi_device_polling_transmit(spi_device_handle_t h, spi_transaction_t *t) {
  return spi_device_transmit(h, t);
}
