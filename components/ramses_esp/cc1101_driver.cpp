#include "cc1101_driver.h"
#include "esp_heap_caps.h"
#include "esp_idf_version.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_rom_sys.h"
#include "esphome/core/log.h"
#include <algorithm>
#include <atomic>
#include <new>
#include <cmath>
#include <cstdio>
#include <cstring>

static const char *TAG = "ramses_esp.cc1101";
// CC1101 datasheet, Table 22: continuous burst access without inter-byte delays
// is limited to 6.5 MHz. Use the experimentally verified reference's 4 MHz.
// https://www.ti.com/lit/ds/symlink/cc1101.pdf
static constexpr int CC_SPI_CLOCK_HZ = 4000000;

#define delayMicroseconds(us) esp_rom_delay_us(us)

namespace esphome {
namespace ramses_esp {

static const uint8_t CC_RAMSES_CFG[CC_PARAM_MAX] = {
    0x0D, // CC_IOCFG2   GDO2- RX data
    0x2E, // CC_IOCFG1   GDO1- not used
    0x2E, // CC_IOCFG0   GDO0- TX data
    0x07, // CC_FIFOTHR  default
    0xD3, // CC_SYNC1    default
    0x91, // CC_SYNC0    default
    0x3D, // CC_PKTLEN   default
    0x04, // CC_PKTCTRL1 default
    0x31, // CC_PKTCTRL0 Asynchronous Serial, TX on GDO0, RX on GDOx
    0x00, // CC_ADDR     default
    0x00, // CC_CHANNR   default
    0x0F, // CC_FSCTRL1  default
    0x00, // CC_FSCTRL0  default
    0x21, // CC_FREQ2    868.3 MHz
    0x65, // CC_FREQ1
    0x6A, // CC_FREQ0
    0x6A, // CC_MDMCFG4
    0x83, // CC_MDMCFG3  DRATE_M=131 data rate=38,383.48Hz
    0x10, // CC_MDMCFG2  GFSK, No Sync Word
    0x22, // CC_MDMCFG1  FEC_EN=0, NUM_PREAMBLE=4, CHANSPC_E=2
    0xF8, // CC_MDMCFG0  Channel spacing 199.951 KHz
    0x50, // CC_DEVIATN
    0x07, // CC_MCSM2    default
    0x30, // CC_MCSM1    default
    0x18, // CC_MCSM0    Auto-calibrate on Idle to RX+TX
    0x16, // CC_FOCCFG   default
    0x6C, // CC_BSCFG    default
    0x43, // CC_AGCCTRL2
    0x40, // CC_AGCCTRL1 default
    0x91, // CC_AGCCTRL0 default
    0x87, // CC_WOREVT1  default
    0x6B, // CC_WOREVT0  default
    0xF8, // CC_WORCTRL  default
    0x56, // CC_FREND1   default
    0x10, // CC_FREND0   default
    0xE9, // CC_FSCAL3
    0x21, // CC_FSCAL2
    0x00, // CC_FSCAL1
    0x1F, // CC_FSCAL0
    0x41, // CC_RCCTRL1  default
    0x00, // CC_RCCTRL0  default
    0x59, // CC_FSTEST   default
    0x7F, // CC_PTEST    default
    0x3F, // CC_AGCTEST  default
    0x81, // CC_TEST2
    0x35, // CC_TEST1
    0x09  // CC_TEST0
};

static const uint8_t CC_DEFAULT_PA[CC_PA_MAX] = {0x50, 0, 0, 0, 0, 0, 0, 0};

bool CC1101Driver::init(spi_host_device_t host, gpio_num_t sck, gpio_num_t mosi,
                        gpio_num_t miso, gpio_num_t cs) {
  // A failed driver must be restarted with a new instance/device handle.
  if (this->spi_handle_ != nullptr)
    return false;
  this->spi_failed_ = false;
  this->host_ = host;
  this->sck_pin_ = sck;
  this->mosi_pin_ = mosi;
  this->miso_pin_ = miso;
  this->cs_pin_ = cs;

  this->spi_reset();

  // spi_bus_config_t buscfg = {};
  // buscfg.mosi_io_num = this->mosi_pin_;
  // buscfg.miso_io_num = this->miso_pin_;
  // buscfg.sclk_io_num = this->sck_pin_;
  // buscfg.quadwp_io_num = -1;
  // buscfg.quadhd_io_num = -1;
  // buscfg.max_transfer_sz = 64;
  spi_bus_config_t buscfg = {
      .mosi_io_num = this->mosi_pin_,
      .miso_io_num = this->miso_pin_,
      .sclk_io_num = this->sck_pin_,
      .quadwp_io_num = -1,
      .quadhd_io_num = -1,
      .max_transfer_sz = SPI_MAX_TRANSFER_SIZE,
  };
  esp_err_t ret = spi_bus_initialize(this->host_, &buscfg, SPI_DMA_CH_AUTO);
  if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
    ESP_LOGE(TAG, "spi_bus_initialize failed: %d", ret);
    return false;
  }

  spi_device_interface_config_t devcfg = {
      .mode = 0,
      .clock_speed_hz = CC_SPI_CLOCK_HZ,
      .spics_io_num = this->cs_pin_,
      .flags = SPI_DEVICE_NO_DUMMY,
      .queue_size = 7,
  };

  ret = spi_bus_add_device(this->host_, &devcfg, &this->spi_handle_);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "spi_bus_add_device failed: %d", ret);
    return false;
  }

  ESP_LOGCONFIG(TAG, "SPI host=%d SCK=%d MOSI=%d MISO=%d CS=%d DMA=AUTO max_transfer=%u",
                int(this->host_), int(this->sck_pin_), int(this->mosi_pin_),
                int(this->miso_pin_), int(this->cs_pin_), unsigned(SPI_MAX_TRANSFER_SIZE));
  ESP_LOGCONFIG(TAG, "SPI requested=%d Hz mode=%u (CPOL=%u CPHA=%u) flags=0x%08lX MSB-first full-duplex",
                devcfg.clock_speed_hz, unsigned(devcfg.mode), unsigned(devcfg.mode >> 1),
                unsigned(devcfg.mode & 1), static_cast<unsigned long>(devcfg.flags));
  ESP_LOGCONFIG(TAG, "SPI command=%u address=%u dummy=%u input_delay=%d ns CS_pre=%u CS_post=%u queue=%d",
                unsigned(devcfg.command_bits), unsigned(devcfg.address_bits), unsigned(devcfg.dummy_bits),
                devcfg.input_delay_ns, unsigned(devcfg.cs_ena_pretrans), unsigned(devcfg.cs_ena_posttrans),
                devcfg.queue_size);
  // Public device-frequency query was added in ESP-IDF 5.1. Do not access
  // private driver structures or report the requested clock as measured clock.
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
  int actual_khz = 0;
  const esp_err_t frequency_result = spi_device_get_actual_freq(this->spi_handle_, &actual_khz);
  if (frequency_result == ESP_OK)
    ESP_LOGCONFIG(TAG, "SPI actual frequency=%d kHz", actual_khz);
  else
    ESP_LOGW(TAG, "SPI actual frequency unavailable: query failed (%d)", frequency_result);
#else
  ESP_LOGCONFIG(TAG, "SPI actual frequency unavailable: ESP-IDF < 5.1 has no device query API");
#endif

  this->strobe(CC_SRES);
  delayMicroseconds(500);

  uint8_t partnum = this->read_reg(CC_PARTNUM);
  uint8_t version = this->read_reg(CC_VERSION);
  ESP_LOGI(TAG, "CC1101 Hardware Check: PartNum=0x%02X, Version=0x%02X",
           partnum, version);
  if (version == 0x00 || version == 0xFF) {
    ESP_LOGW(TAG,
             "WARNING: CC1101 returned invalid version (0x%02X)! Check "
             "SPI wiring (SCK, MOSI, MISO, CS).",
             version);
  }

  this->apply_ramses_config();
  return !this->spi_failed_;
}

void CC1101Driver::spi_reset() {
  gpio_reset_pin(this->cs_pin_);
  gpio_set_direction(this->cs_pin_, GPIO_MODE_OUTPUT);
  gpio_set_level(this->cs_pin_, 1);
  delayMicroseconds(1);
  gpio_set_level(this->cs_pin_, 0);
  delayMicroseconds(10);
  gpio_set_level(this->cs_pin_, 1);
  delayMicroseconds(41);
}

// Keep the full-duplex receive storage private: callers of spi_write_bytes()
// provide space for the first (header/status) byte only.
bool CC1101Driver::spi_write_bytes(uint8_t *status, const uint8_t *data,
                                   size_t len) {
  if (status == nullptr)
    return this->spi_fail("Missing status buffer");
  *status = CC_CHIP_RDY;
  uint8_t received[SPI_MAX_TRANSFER_SIZE]{};
  if (!this->spi_read_bytes(received, data, len))
    return false;
  *status = received[0];
  return true;
}

bool CC1101Driver::spi_fail(const char *reason) {
  if (!this->spi_failed_)
    ESP_LOGE(TAG, "SPI communication stopped: %s", reason);
  this->spi_failed_ = true;
  return false;
}

bool CC1101Driver::spi_read_bytes(uint8_t *rx_data, const uint8_t *tx_data,
                                  size_t len) {
  if (this->spi_failed_)
    return false;
  if (len == 0 || len > SPI_MAX_TRANSFER_SIZE || rx_data == nullptr ||
      tx_data == nullptr || this->spi_handle_ == nullptr)
    return this->spi_fail("Invalid transfer arguments or uninitialized device");

  spi_transaction_t t{};
  t.length = len * 8;
  uint8_t *dma = nullptr;
  if (len <= sizeof(t.tx_data)) {
    t.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
    memcpy(t.tx_data, tx_data, len);
  } else {
    // Both DMA regions are aligned and padded to multiples of four bytes.
    // Never pass caller stack/vector storage directly to DMA.
    dma = this->tx_dma_buffer_;
    if (dma == nullptr)
      dma = static_cast<uint8_t *>(heap_caps_malloc(2 * SPI_MAX_TRANSFER_SIZE,
                                                   MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    if (dma == nullptr)
      return this->spi_fail("DMA buffer allocation failed");
    memset(dma, 0, 2 * SPI_MAX_TRANSFER_SIZE);
    memcpy(dma, tx_data, len);
    t.tx_buffer = dma;
    t.rx_buffer = dma + SPI_MAX_TRANSFER_SIZE;
  }
  // TX uses short polling SPI transactions to keep consecutive status samples
  // below half an RF byte time. The 500 us inter-poll wait still yields the CPU.
  esp_err_t ret = this->tx_dma_buffer_ != nullptr
                      ? spi_device_polling_transmit(this->spi_handle_, &t)
                      : spi_device_transmit(this->spi_handle_, &t);
  if (ret == ESP_OK)
    memcpy(rx_data, dma == nullptr ? t.rx_data : dma + SPI_MAX_TRANSFER_SIZE, len);
  if (dma != nullptr && dma != this->tx_dma_buffer_)
    heap_caps_free(dma);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "spi_device_transmit failed: %d", ret);
    return this->spi_fail("Transfer failed; restart required");
  }
  return true;
}

uint8_t CC1101Driver::read_reg(uint8_t addr) {
  uint8_t tx[2] = {static_cast<uint8_t>(addr | CC_READ), 0};
  uint8_t rx[2] = {0, 0};
  if (!this->spi_read_bytes(rx, tx, 2))
    return 0;
  return rx[1];
}

uint8_t CC1101Driver::write_reg(uint8_t addr, uint8_t val) {
  uint8_t tx[2] = {addr, val};
  uint8_t status = 0;
  if (!this->spi_write_bytes(&status, tx, 2))
    return CC_CHIP_RDY;
  return status;
}

uint8_t CC1101Driver::strobe(uint8_t cmd) {
  uint8_t status = 0;
  if (!this->spi_write_bytes(&status, &cmd, 1))
    return CC_CHIP_RDY;
  return status;
}

uint8_t CC1101Driver::write_fifo(uint8_t b) {
  uint8_t res = this->write_reg(CC_FIFO, b);
  return this->spi_failed_ ? 0 : res & 0x0F;
}

void CC1101Driver::write_fifo_burst(const uint8_t *data, size_t len) {
  if (len == 0)
    return;
  // A FIFO can hold at most 64 bytes; this helper does not stream RF data.
  if (data == nullptr || len > 64) {
    this->spi_fail("Invalid FIFO burst");
    return;
  }
  while (len > 0) {
    const size_t count = std::min(len, SPI_MAX_TRANSFER_SIZE - 1);
    uint8_t buf[SPI_MAX_TRANSFER_SIZE]{};
    buf[0] = CC_FIFO | CC_BURST;
    memcpy(buf + 1, data, count);
    uint8_t status;
    if (!this->spi_write_bytes(&status, buf, count + 1))
      return;
    data += count;
    len -= count;
  }
}

namespace {
// Sub-tick waits yield to other tasks even with a 10 ms FreeRTOS tick.
// Timer callback runs on ESP_TIMER_TASK, not in interrupt context.
class TxPollWait {
  // Retain callback storage until an already-dispatched callback has returned.
  // esp_timer_stop() alone is not a join on older ESP-IDF versions.
  struct CallbackState {
    std::atomic<unsigned> references{1};
    SemaphoreHandle_t semaphore{xSemaphoreCreateBinary()};
  };
  CallbackState *state_{new (std::nothrow) CallbackState};
  bool armed_{false};
  static void release(CallbackState *state) {
    if (state != nullptr && state->references.fetch_sub(1) == 1) {
      if (state->semaphore != nullptr)
        vSemaphoreDelete(state->semaphore);
      delete state;
    }
  }
 public:
  esp_timer_handle_t timer{nullptr};
  TxPollWait() {
    if (state_ == nullptr || state_->semaphore == nullptr)
      return;
    esp_timer_create_args_t args{};
    args.callback = [](void *arg) {
      auto *state = static_cast<CallbackState *>(arg);
      xSemaphoreGive(state->semaphore);
      release(state);
    };
    args.arg = state_;
    args.dispatch_method = ESP_TIMER_TASK;
    args.name = "cc1101_tx";
    if (esp_timer_create(&args, &timer) != ESP_OK)
      timer = nullptr;
  }
  ~TxPollWait() {
    if (timer != nullptr) {
      // For a one-shot timer, successful stop cancels the outstanding callback.
      // Otherwise the expired/in-flight callback owns its reference until done.
      if (armed_ && esp_timer_stop(timer) == ESP_OK)
        release(state_);
      esp_timer_delete(timer);
    }
    release(state_);
  }
  bool wait() {
    if (timer == nullptr)
      return false;
    state_->references.fetch_add(1);
    if (esp_timer_start_once(timer, 500) != ESP_OK) {
      release(state_);
      return false;
    }
    armed_ = true;
    if (xSemaphoreTake(state_->semaphore, pdMS_TO_TICKS(20) + 1) != pdTRUE)
      return false;
    armed_ = false;
    return true;
  }
};

constexpr uint8_t MARC_IDLE = 0x01, MARC_RX = 0x0D, MARC_TX = 0x13;
constexpr uint8_t MARC_TX_UNDERFLOW = 0x16;
}

const char *tx_result_name(TxResult result) {
  switch (result) {
    case TxResult::SUCCESS: return "success";
    case TxResult::INVALID_LENGTH: return "invalid length";
    case TxResult::RESOURCE_ERROR: return "timer/DMA resource error";
    case TxResult::IDLE_TIMEOUT: return "IDLE timeout";
    case TxResult::START_TIMEOUT: return "TX start timeout";
    case TxResult::COMPLETION_TIMEOUT: return "TX completion timeout";
    case TxResult::FIFO_UNDERFLOW: return "TX FIFO underflow";
    case TxResult::SPI_ERROR: return "SPI error";
    case TxResult::UNEXPECTED_STATE: return "unexpected radio state";
    case TxResult::UNSTABLE_STATUS: return "unstable status register";
  }
  return "unknown";
}

bool CC1101Driver::read_stable(uint8_t addr, uint8_t &value) {
  // SWRZ020E: consecutive equal samples, never the truncated SPI status count.
  // Bound both attempts and sample separation: TXBYTES changes every ~208 us.
  int64_t previous_time = esp_timer_get_time();
  uint8_t previous = this->read_reg(addr);
  for (unsigned attempt = 0; attempt < 8 && !this->spi_failed_; ++attempt) {
    const int64_t sample_start = esp_timer_get_time();
    uint8_t current = this->read_reg(addr);
    const int64_t now = esp_timer_get_time();
    if (!this->spi_failed_ && current == previous && now - previous_time < 100) {
      value = current;
      return true;
    }
    previous = current;
    previous_time = sample_start;
  }
  return false;
}

bool CC1101Driver::wait_marcstate(uint8_t state, uint32_t timeout_us) {
  const int64_t deadline = esp_timer_get_time() + timeout_us;
  while (!this->spi_failed_ && esp_timer_get_time() < deadline) {
    uint8_t value;
    if (this->read_stable(CC_MARCSTATE, value) && (value & 0x1F) == state)
      return true;
    // Bounded setup/recovery wait only; no interrupt masking.
    delayMicroseconds(20);
  }
  return false;
}

bool CC1101Driver::restore_ramses_rx(bool reset_radio, void (*prepare_rx)(void *),
                                      void *rx_context) {
  if (this->spi_failed_)
    return false; // An unreachable radio cannot be claimed to be in RX.
  if (reset_radio) {
    // SWRZ020E "Extra Byte Transmitted": reset modulator after a forced abort.
    this->strobe(CC_SRES);
    delayMicroseconds(500);
  } else {
    this->strobe(CC_SIDLE);
  }
  if (!this->wait_marcstate(MARC_IDLE, 10000))
    return false;
  this->strobe(CC_SFTX);
  if (reset_radio) {
    for (uint8_t i = 0; i < CC_PARAM_MAX && !this->spi_failed_; ++i)
      this->write_reg(i, CC_RAMSES_CFG[i]);
    this->write_reg(CC_FIFOTHR, (CC_RAMSES_CFG[CC_FIFOTHR] & 0xF0) + 11);
    uint8_t pa[1 + CC_PA_MAX] = {CC_PATABLE | CC_BURST};
    memcpy(pa + 1, CC_DEFAULT_PA, sizeof(CC_DEFAULT_PA));
    uint8_t status;
    if (!this->spi_write_bytes(&status, pa, sizeof(pa)))
      return false;
    const uint8_t pa0 = this->read_reg(CC_PATABLE);
    if (this->spi_failed_)
      return false;
    if (pa0 != CC_DEFAULT_PA[0])
      return this->spi_fail("PATABLE[0] readback mismatch after TX recovery");
  }
  for (uint8_t addr : {CC_PKTLEN, CC_PKTCTRL1, CC_MDMCFG2, CC_MCSM1})
    this->write_reg(addr, CC_RAMSES_CFG[addr]);
  this->write_reg(CC_IOCFG0, 0x2E);
  this->write_reg(CC_PKTCTRL0, 0x32);
  this->strobe(CC_SFRX);
  if (this->spi_failed_)
    return false;
  if (prepare_rx != nullptr)
    prepare_rx(rx_context);
  this->strobe(CC_SRX);
  return this->wait_marcstate(MARC_RX, 10000);
}

TxReport CC1101Driver::transmit(const uint8_t *data, size_t len,
                                void (*prepare_rx)(void *), void *rx_context) {
  TxReport report;
  if (data == nullptr || len == 0 || len > MAX_TX_FRAME_SIZE) {
    report.result = TxResult::INVALID_LENGTH;
    return report; // No radio writes, including RX recovery, for invalid frames.
  }
  const int64_t procedure_start = esp_timer_get_time();
  TxPollWait poll;
  this->tx_dma_buffer_ = static_cast<uint8_t *>(heap_caps_malloc(
      2 * SPI_MAX_TRANSFER_SIZE, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
  bool stx_issued = false;
  auto perform = [&]() -> TxResult {
    if (this->spi_failed_)
      return TxResult::SPI_ERROR;
    if (poll.timer == nullptr || this->tx_dma_buffer_ == nullptr)
      return TxResult::RESOURCE_ERROR;
    this->strobe(CC_SIDLE);
    if (!this->wait_marcstate(MARC_IDLE, 10000))
      return this->spi_failed_ ? TxResult::SPI_ERROR : TxResult::IDLE_TIMEOUT;
    this->write_reg(CC_PKTCTRL0, 0x00); // Fixed length, no CRC or whitening.
    this->write_reg(CC_PKTCTRL1, 0x00);
    this->write_reg(CC_MDMCFG2, 0x10); // GFSK, no sync or hardware Manchester.
    this->write_reg(CC_MCSM1, 0x00);   // TXOFF_MODE=IDLE.
    this->write_reg(CC_PKTLEN, static_cast<uint8_t>(len));
    this->strobe(CC_SFTX);
    const size_t initial = std::min(len, size_t(64));
    this->write_fifo_burst(data, initial);
    if (this->spi_failed_)
      return TxResult::SPI_ERROR;
    if (!this->read_stable(CC_MARCSTATE, report.before_state) ||
        !this->read_stable(CC_TXBYTES, report.before_bytes))
      return this->spi_failed_ ? TxResult::SPI_ERROR : TxResult::UNSTABLE_STATUS;
    if ((report.before_state & 0x1F) != MARC_IDLE || report.before_bytes != initial)
      return TxResult::UNEXPECTED_STATE;
    report.queued = initial;
    const int64_t start = esp_timer_get_time();
    // 38,383.48 bit/s, rounded up to 209 us per FIFO byte, plus startup + margin.
    const int64_t deadline = start + 10000 + len * 209 + 10000;
    bool started = false;
    int64_t last_poll = start;
    stx_issued = true;
    this->strobe(CC_STX); // Exactly once, after prefill verification.
    while (!this->spi_failed_) {
      const int64_t now = esp_timer_get_time();
      report.max_poll_gap_us = std::max(report.max_poll_gap_us,
                                       static_cast<uint32_t>(now - last_poll));
      last_poll = now;
      uint8_t state, count;
      if (!this->read_stable(CC_MARCSTATE, state) || !this->read_stable(CC_TXBYTES, count))
        return this->spi_failed_ ? TxResult::SPI_ERROR : TxResult::UNSTABLE_STATUS;
      state &= 0x1F;
      report.final_state = state;
      report.final_bytes = count;
      if (state == MARC_TX_UNDERFLOW || (count & 0x80))
        return TxResult::FIFO_UNDERFLOW;
      if (count > 64)
        return TxResult::UNEXPECTED_STATE;
      // A one-byte packet may finish between samples: IDLE plus an empty FIFO
      // after verified nonempty prefill proves consumption without observing TX.
      if (state == MARC_IDLE && count == 0 && report.queued == len)
        return TxResult::SUCCESS;
      const bool previously_started = started;
      if (state == MARC_TX || count < initial)
        started = true;
      if (state == MARC_IDLE && started)
        return TxResult::UNEXPECTED_STATE;
      // Calibration/settling are allowed before TX, not after it has started.
      if (state != MARC_TX && state != MARC_IDLE &&
          (previously_started || state < 0x03 || state > 0x0C))
        return TxResult::UNEXPECTED_STATE;
      if (!started && now - start >= 10000)
        return TxResult::START_TIMEOUT;
      if (now >= deadline)
        return TxResult::COMPLETION_TIMEOUT;
      if (state == MARC_TX && report.queued < len && count <= 48) {
        // Stable count is conservative: the radio can only consume bytes until
        // this write. Normally refill near 48 bytes (~10 ms reserve), rather
        // than near empty. A delayed task can still underflow; detect and abort.
        const size_t chunk = std::min(size_t(64 - count), len - report.queued);
        this->write_fifo_burst(data + report.queued, chunk);
        if (this->spi_failed_)
          return TxResult::SPI_ERROR;
        report.queued += chunk;
      }
      if (!poll.wait())
        return TxResult::RESOURCE_ERROR;
    }
    return TxResult::SPI_ERROR;
  };
  report.result = perform();
  report.rx_restored = this->restore_ramses_rx(
      stx_issued && report.result != TxResult::SUCCESS, prepare_rx, rx_context);
  if (this->spi_failed_)
    report.result = TxResult::SPI_ERROR;
  if (this->tx_dma_buffer_ != nullptr)
    heap_caps_free(this->tx_dma_buffer_);
  this->tx_dma_buffer_ = nullptr;
  report.duration_us = static_cast<uint32_t>(esp_timer_get_time() - procedure_start);
  return report;
}

void CC1101Driver::enter_idle_mode() {
  while (!this->spi_failed_ &&
         CC_STATE(this->strobe(CC_SIDLE)) != CC_STATE_IDLE) {
    delayMicroseconds(10);
  }
}

void CC1101Driver::enter_rx_mode() {
  this->enter_idle_mode();
  this->write_reg(CC_IOCFG0, 0x2E);   // GDO0 not needed / async
  this->write_reg(CC_PKTCTRL0, 0x32); // Asynchronous, infinite packet
  this->strobe(CC_SFRX);
  while (!this->spi_failed_ &&
         CC_STATE(this->strobe(CC_SRX)) != CC_STATE_RX) {
    delayMicroseconds(10);
  }
}

void CC1101Driver::enter_tx_mode() {
  this->enter_idle_mode();
  this->write_reg(CC_PKTCTRL0, 0x02); // Fifo mode, infinite packet
  this->write_reg(CC_IOCFG0, 0x03);   // Falling edge, TX Fifo low
  this->strobe(CC_SFTX);
  while (!this->spi_failed_ &&
         CC_STATE(this->strobe(CC_STX)) != CC_STATE_TX) {
    delayMicroseconds(10);
  }
}

void CC1101Driver::fifo_end() {
  this->write_reg(CC_IOCFG0, 0x05); // Rising edge, TX Fifo empty
}

uint8_t CC1101Driver::read_rssi() {
  int8_t rssi = static_cast<int8_t>(this->read_reg(CC_RSSI));
  rssi = rssi / 2 - 74;
  return static_cast<uint8_t>(-rssi);
}

bool CC1101Driver::write_and_diagnose_patable() {
  // GFSK with FREND0.PA_POWER=0 uses PATABLE[0]. One burst writes all entries.
  uint8_t write_tx[1 + CC_PA_MAX] = {CC_PATABLE | CC_BURST};
  uint8_t write_rx[sizeof(write_tx)]{};
  memcpy(write_tx + 1, CC_DEFAULT_PA, sizeof(CC_DEFAULT_PA));
  const bool write_ok = this->spi_read_bytes(write_rx, write_tx, sizeof(write_tx));
  struct Sample {
    uint8_t tx[1 + CC_PA_MAX]{};
    uint8_t rx[1 + CC_PA_MAX]{};
    size_t length{0};
    bool ok{false};
  } samples[9];
  size_t attempted = 0;
  // Capture before logging; each helper call is a separate hardware-CS
  // transaction. No writes or serial log delays between these read samples.
  if (write_ok) {
    for (size_t i = 0; i < 9; ++i) {
      auto &sample = samples[i];
      const bool burst = i % 3 == 1;
      sample.tx[0] = CC_PATABLE | CC_READ | (burst ? CC_BURST : 0);
      sample.length = burst ? 1 + CC_PA_MAX : 2;
      sample.ok = this->spi_read_bytes(sample.rx, sample.tx, sample.length);
      ++attempted;
      if (!sample.ok)
        break; // Communication errors remain latched; do not retry failed SPI.
    }
  }
  auto log_capture = [](const char *label, unsigned index, const uint8_t *tx,
                        const uint8_t *rx, size_t length, bool ok) {
    char tx_hex[3 * (1 + CC_PA_MAX)]{}, rx_hex[3 * (1 + CC_PA_MAX)]{};
    for (size_t i = 0; i < length; ++i) {
      const char *separator = i + 1 == length ? "" : " ";
      snprintf(tx_hex + 3 * i, sizeof(tx_hex) - 3 * i, "%02X%s", tx[i], separator);
      if (ok)
        snprintf(rx_hex + 3 * i, sizeof(rx_hex) - 3 * i, "%02X%s", rx[i], separator);
    }
    ESP_LOGD(TAG, "PATABLE %s[%u] length=%u bits TX=[%s] RX=[%s] result=%s",
             label, index, unsigned(length * 8), tx_hex, ok ? rx_hex : "unavailable",
             ok ? "OK" : "SPI error");
  };
  // RX during writes contains chip status, not an echo of the written table.
  log_capture("write", 0, write_tx, write_rx, sizeof(write_tx), write_ok);
  bool matches = write_ok && attempted == 9;
  for (size_t i = 0; i < attempted; ++i) {
    const auto &sample = samples[i];
    log_capture(i % 3 == 1 ? "burst" : "single", unsigned(i / 3),
                sample.tx, sample.rx, sample.length, sample.ok);
    if (!sample.ok) {
      matches = false;
      continue;
    }
    if (memcmp(sample.rx + 1, CC_DEFAULT_PA, sample.length - 1) != 0)
      matches = false;
  }
  for (size_t round = 0; round < 3; ++round) {
    const size_t first = round * 3;
    if (attempted >= first + 3 && samples[first].ok && samples[first + 1].ok && samples[first + 2].ok)
      ESP_LOGD(TAG, "PATABLE round=%u single_before=0x%02X burst[0]=0x%02X single_after=0x%02X",
               unsigned(round + 1), samples[first].rx[1], samples[first + 1].rx[1], samples[first + 2].rx[1]);
  }
  if (this->spi_failed_)
    return false;
  if (!matches)
    return this->spi_fail("PATABLE diagnostic readback mismatch");
  return true;
}

void CC1101Driver::apply_ramses_config() {
  this->enter_idle_mode();
  for (uint8_t i = 0; i < CC_PARAM_MAX; i++) {
    this->write_reg(i, CC_RAMSES_CFG[i]);
  }
  // TX Fifo Threshold 17
  this->write_reg(CC_FIFOTHR, (CC_RAMSES_CFG[CC_FIFOTHR] & 0xF0) + 11);
  if (!this->write_and_diagnose_patable())
    return;
  this->enter_rx_mode();
  if (this->spi_failed_)
    return;
  ESP_LOGI(TAG, "CC1101 configured for RAMSES II RX (868.3 MHz)");
}

void CC1101Driver::apply_custom_tx_config(const CustomTxConfig &cfg) {
  this->enter_idle_mode();

  // 1. Calculate frequency registers: F_carrier = (F_xosc / 2^16) * FREQ
  // FREQ = freq_hz * 65536 / 26000000
  uint64_t freq_reg = ((uint64_t)cfg.frequency * 65536ULL) / 26000000ULL;
  this->write_reg(CC_FREQ2, (freq_reg >> 16) & 0xFF);
  this->write_reg(CC_FREQ1, (freq_reg >> 8) & 0xFF);
  this->write_reg(CC_FREQ0, freq_reg & 0xFF);

  // 2. Calculate symbol rate registers: DRATE = ((256 + DRATE_M) * 2^DRATE_E /
  // 2^28) * 26 MHz
  int drate_e = static_cast<int>(
      std::floor(std::log2(cfg.symbol_rate * 1048576.0f / 26000000.0f)));
  if (drate_e < 0)
    drate_e = 0;
  if (drate_e > 15)
    drate_e = 15;
  int drate_m =
      static_cast<int>(std::round((cfg.symbol_rate * 268435456.0f) /
                                      (26000000.0f * std::pow(2.0f, drate_e)) -
                                  256.0f));
  if (drate_m < 0)
    drate_m = 0;
  if (drate_m > 255)
    drate_m = 255;

  uint8_t mdmcfg4 = (CC_RAMSES_CFG[CC_MDMCFG4] & 0xF0) | (drate_e & 0x0F);
  this->write_reg(CC_MDMCFG4, mdmcfg4);
  this->write_reg(CC_MDMCFG3, drate_m & 0xFF);

  // 3. Sync word & modulation (2-FSK, 16/16 sync word detection/insertion)
  this->write_reg(CC_SYNC1, cfg.sync1);
  this->write_reg(CC_SYNC0, cfg.sync0);
  this->write_reg(CC_MDMCFG2, 0x03); // 2-FSK, 16/16 sync bits, no Manchester

  // 4. Packet Control
  uint8_t pktctrl0 =
      (cfg.crc_enable ? 0x04 : 0x00) | (cfg.packet_length == 0 ? 0x01 : 0x00);
  this->write_reg(CC_PKTCTRL0, pktctrl0);
  this->write_reg(CC_PKTCTRL1, 0x04); // Append status (RSSI/LQI)
  this->write_reg(CC_PKTLEN, cfg.packet_length == 0 ? 0xFF : cfg.packet_length);

  // GDO0 asserts on sync, deasserts on end of packet
  this->write_reg(CC_IOCFG0, 0x06);

  this->strobe(CC_SFTX);
  if (this->spi_failed_)
    return;
  ESP_LOGV(TAG,
           "CC1101 custom TX profile applied (Freq: %lu Hz, Rate: %.1f Baud, "
           "Sync: %02X%02X)",
           (unsigned long)cfg.frequency, cfg.symbol_rate, cfg.sync1, cfg.sync0);
}

} // namespace ramses_esp
} // namespace esphome
