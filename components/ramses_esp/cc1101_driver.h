#pragma once

#include "cc_const.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include <cstddef>
#include <cstdint>

namespace esphome {
namespace ramses_esp {

struct CustomTxConfig {
  uint32_t frequency{868300000}; // Hz
  float symbol_rate{64000.0f};   // Baud
  uint8_t sync0{0x91};
  uint8_t sync1{0xD3};
  bool crc_enable{true};
  uint8_t packet_length{0}; // 0 = variable length
};

enum class TxResult {
  SUCCESS, INVALID_LENGTH, RESOURCE_ERROR, IDLE_TIMEOUT, START_TIMEOUT,
  COMPLETION_TIMEOUT, FIFO_UNDERFLOW, SPI_ERROR, UNEXPECTED_STATE, UNSTABLE_STATUS
};

struct TxReport {
  TxResult result{TxResult::UNEXPECTED_STATE};
  bool rx_restored{false};
  size_t queued{0};
  uint8_t before_state{0}, before_bytes{0}, final_state{0}, final_bytes{0};
  uint32_t duration_us{0};
  uint32_t max_poll_gap_us{0};
};
const char *tx_result_name(TxResult result);

class CC1101Driver {
public:
  CC1101Driver() = default;

  bool init(spi_host_device_t host, gpio_num_t sck, gpio_num_t mosi,
            gpio_num_t miso, gpio_num_t cs);

  uint8_t read_reg(uint8_t addr);
  uint8_t write_reg(uint8_t addr, uint8_t val);
  uint8_t strobe(uint8_t cmd);
  uint8_t write_fifo(uint8_t b);
  void write_fifo_burst(const uint8_t *data, size_t len);

  // Synchronous, task-context only. Caller suspends UART RX before this call.
  // Optional hook clears/rearms host RX immediately before SRX, outside SPI code.
  static constexpr size_t MAX_TX_FRAME_SIZE = 229;
  TxReport transmit(const uint8_t *data, size_t len,
                    void (*prepare_rx)(void *) = nullptr, void *rx_context = nullptr);
  bool has_spi_error() const { return this->spi_failed_; }

  void enter_idle_mode();
  void enter_rx_mode();
  void enter_tx_mode();
  void fifo_end();
  uint8_t read_rssi();

  void apply_ramses_config();
  void apply_custom_tx_config(const CustomTxConfig &cfg);

protected:
  static constexpr size_t SPI_MAX_TRANSFER_SIZE = 64;
  bool write_and_diagnose_patable();
  bool read_stable(uint8_t addr, uint8_t &value);
  bool wait_marcstate(uint8_t state, uint32_t timeout_us);
  bool restore_ramses_rx(bool reset_radio, void (*prepare_rx)(void *), void *rx_context);
  uint8_t *tx_dma_buffer_{nullptr};
  bool spi_fail(const char *reason);
  // Latched: never continue a partially applied radio configuration after failure.
  bool spi_failed_{false};
  void spi_reset();
  bool spi_write_bytes(uint8_t *status, const uint8_t *data, size_t len);
  bool spi_read_bytes(uint8_t *rx_data, const uint8_t *tx_data, size_t len);

  spi_device_handle_t spi_handle_{nullptr};
  spi_host_device_t host_{SPI2_HOST};
  gpio_num_t sck_pin_{GPIO_NUM_NC};
  gpio_num_t mosi_pin_{GPIO_NUM_NC};
  gpio_num_t miso_pin_{GPIO_NUM_NC};
  gpio_num_t cs_pin_{GPIO_NUM_NC};
};

} // namespace ramses_esp
} // namespace esphome
