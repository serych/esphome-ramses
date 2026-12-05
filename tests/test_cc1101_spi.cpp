#include "components/ramses_esp/cc1101_driver.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/semphr.h"
#include "components/ramses_esp/ramses_message.h"
#include <algorithm>
#include <deque>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <vector>

using namespace esphome::ramses_esp;
#define CHECK(x) do { if (!(x)) { std::cerr << "Failed: " #x << " at " << __LINE__ << '\n'; std::exit(1); } } while (0)
static bool fail_transfer = false, fail_allocation = false;
static int allocations = 0;
static bool configuration_mode = false, fail_pa_write = false, fail_pa_read = false;
static bool corrupt_pa_read = false, corrupt_pa_burst = false, corrupt_pa_tail = false;
static bool corrupt_pa_storage = false;
static int pa_read_attempts = 0, fail_pa_read_at = -1;
static int frequency_queries = 0;
static bool fail_frequency_query = false;
static uint8_t pa_table[8]{};
static std::vector<std::vector<uint8_t>> transfers;
// A task-clock-driven CC1101 FIFO model, used only by TX procedure tests.
struct RadioModel {
  enum Fault { NONE, NO_START, NO_END, UNDERFLOW_FAULT, BAD_STATE, IDLE_STUCK,
               COUNT_MISMATCH, GLITCH, UNSTABLE } fault{NONE};
  bool enabled{false}, running{false}, aborted{false}, glitch_sent{false};
  uint8_t state{0x0D}, registers[0x2F]{};
  std::deque<uint8_t> fifo;
  std::vector<uint8_t> emitted, accepted, before_stx;
  int stx_count{0}, reset_count{0}, calls{0}, fail_at{-1};
  unsigned packet_length{0};
  int64_t next_byte{0};
  void advance() {
    if (!running || fault == NO_START) return;
    if (fault == BAD_STATE) { state = 0x0D; return; }
    if (test_time_us < next_byte) { if (emitted.empty()) state = 0x08; return; }
    state = 0x13;
    if (fault == UNDERFLOW_FAULT) { state = 0x16; return; }
    while (test_time_us >= next_byte && emitted.size() < packet_length) {
      if (fifo.empty()) { state = 0x16; return; }
      emitted.push_back(fifo.front()); fifo.pop_front();
      next_byte += 209;
    }
    if (emitted.size() == packet_length && fault != NO_END) {
      state = 0x01; running = false;
    }
  }
  esp_err_t transfer(const uint8_t *tx, uint8_t *rx, size_t size) {
    test_time_us += 5;
    advance();
    ++calls;
    if (calls == fail_at) return 2;
    uint8_t addr = tx[0];
    if (size == 1) {
      if (addr == CC_SIDLE) {
        if (fault != IDLE_STUCK) state = 0x01;
        if (running) aborted = true;
        running = false;
      } else if (addr == CC_SFTX) {
        CHECK(state == 0x01 || state == 0x16);
        fifo.clear(); state = 0x01;
      } else if (addr == CC_SFRX) {
        CHECK(state == 0x01);
      } else if (addr == CC_SRES) {
        ++reset_count; running = false; state = 0x01; fifo.clear();
      } else if (addr == CC_SRX) {
        state = 0x0D;
      } else if (addr == CC_STX) {
        CHECK(state == 0x01);
        ++stx_count;
        before_stx.assign(fifo.begin(), fifo.end());
        CHECK(before_stx.size() == std::min(size_t(64), size_t(registers[CC_PKTLEN])));
        CHECK(registers[CC_PKTCTRL0] == 0 && registers[CC_PKTCTRL1] == 0);
        CHECK(registers[CC_MDMCFG2] == 0x10 && registers[CC_MCSM1] == 0);
        CHECK(registers[CC_IOCFG0] == 0x2E);
        packet_length = registers[CC_PKTLEN];
        running = true; next_byte = test_time_us + 800;
      }
      rx[0] = 0; return ESP_OK;
    }
    if (addr == (CC_MARCSTATE | CC_READ)) {
      rx[1] = state;
    } else if (addr == (CC_TXBYTES | CC_READ)) {
      rx[1] = static_cast<uint8_t>(fifo.size()) | (state == 0x16 ? 0x80 : 0);
      if (fault == COUNT_MISMATCH && !running && stx_count == 0) ++rx[1];
      if (fault == GLITCH && running && !glitch_sent) { rx[1] = 89; glitch_sent = true; }
      if (fault == UNSTABLE && running) rx[1] = calls % 2 ? 31 : 32;
    } else if (addr == (CC_FIFO | CC_BURST)) {
      CHECK(fifo.size() + size - 1 <= 64);
      CHECK(allocations == 1); // The single DMA workspace persists across all refills.
      for (size_t i = 1; i < size; ++i) { fifo.push_back(tx[i]); accepted.push_back(tx[i]); }
    } else if (addr == (CC_PATABLE | CC_READ)) {
      rx[1] = 0x50;
    } else if (addr < 0x2F) {
      CHECK(size == 2);
      registers[addr] = tx[1];
    }
    return ESP_OK;
  }
};
static RadioModel radio;

esp_err_t spi_bus_add_device(spi_host_device_t, const spi_device_interface_config_t *cfg,
                            spi_device_handle_t *handle) {
  CHECK(cfg->clock_speed_hz == 4000000 && cfg->mode == 0);
  CHECK(cfg->flags == SPI_DEVICE_NO_DUMMY);
  CHECK(cfg->command_bits == 0 && cfg->address_bits == 0 && cfg->dummy_bits == 0);
  CHECK(cfg->cs_ena_pretrans == 0 && cfg->cs_ena_posttrans == 0 && cfg->input_delay_ns == 0);
  *handle = reinterpret_cast<void *>(1);
  return ESP_OK;
}
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
esp_err_t spi_device_get_actual_freq(spi_device_handle_t handle, int *khz) {
  CHECK(handle != nullptr && khz != nullptr);
  ++frequency_queries;
  if (fail_frequency_query) return 2;
  *khz = 4000;
  return ESP_OK;
}
#endif

void *heap_caps_malloc(size_t size, unsigned caps) {
  CHECK(caps == (MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
  if (fail_allocation) return nullptr;
  auto *p = std::malloc(size);
  if (p) ++allocations;
  return p;
}
void heap_caps_free(void *p) { --allocations; std::free(p); }
esp_err_t spi_device_transmit(spi_device_handle_t, spi_transaction_t *t) {
  CHECK(t->length > 0 && t->length <= 64 * 8 && t->length % 8 == 0);
  CHECK(t->rxlength == 0 || t->rxlength == t->length);
  const size_t size = t->length / 8;
  auto *tx = (t->flags & SPI_TRANS_USE_TXDATA) ? t->tx_data : static_cast<const uint8_t *>(t->tx_buffer);
  auto *rx = (t->flags & SPI_TRANS_USE_RXDATA) ? t->rx_data : static_cast<uint8_t *>(t->rx_buffer);
  if (size <= 4) {
    CHECK(t->flags == (SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA));
  } else {
    CHECK(allocations == 1);
    CHECK(reinterpret_cast<uintptr_t>(tx) % 4 == 0);
    CHECK(reinterpret_cast<uintptr_t>(rx) % 4 == 0);
  }
  transfers.emplace_back(tx, tx + size);
  // Deliberately fill the entire RX region, including on an error.
  std::memset(rx, 0xA7, size);
  rx[0] = 0x2B; // Header status differs from returned register data.
  if (radio.enabled) return radio.transfer(tx, rx, size);
  if (configuration_mode) {
    if (size == 1) {
      rx[0] = tx[0] == CC_SRX ? CC_STATE_RX : CC_STATE_IDLE;
    } else if (tx[0] == (CC_PATABLE | CC_BURST)) {
      CHECK(size == 9);
      if (fail_pa_write) return 2;
      std::memcpy(pa_table, tx + 1, sizeof(pa_table));
      if (corrupt_pa_storage) pa_table[0] = 0xA0;
    } else if (tx[0] == (CC_PATABLE | CC_READ) || tx[0] == (CC_PATABLE | CC_READ | CC_BURST)) {
      const bool burst = tx[0] == (CC_PATABLE | CC_READ | CC_BURST);
      CHECK(size == (burst ? 9 : 2));
      for (size_t i = 1; i < size; ++i) CHECK(tx[i] == 0);
      ++pa_read_attempts;
      if (fail_pa_read || pa_read_attempts == fail_pa_read_at) return 2;
      if (burst) {
        std::memcpy(rx + 1, pa_table, sizeof(pa_table));
        if (corrupt_pa_burst) rx[1] = 0xA0;
        if (corrupt_pa_tail) rx[8] = 1;
      } else {
        rx[1] = corrupt_pa_read ? 0xA0 : pa_table[0];
      }
    }
  }
  return fail_transfer ? 2 : ESP_OK;
}
struct Driver : CC1101Driver {
  Driver() { spi_handle_ = reinterpret_cast<void *>(1); }
  using CC1101Driver::spi_write_bytes;
  using CC1101Driver::spi_read_bytes;
  bool failed() const { return spi_failed_; }
};
static void check_pa_write() {
  const std::vector<uint8_t> expected = {CC_PATABLE | CC_BURST, 0x50, 0, 0, 0, 0, 0, 0, 0};
  size_t writes = 0, reads = 0, burst_reads = 0;
  size_t write_position = 0;
  for (const auto &t : transfers) {
    CHECK(t[0] != CC_PATABLE); // No single-entry writes.
    if (t[0] == (CC_PATABLE | CC_BURST)) {
      ++writes;
      write_position = &t - transfers.data();
      CHECK(t == expected); // Header plus all eight entries: 72 SPI bits.
    }
    if (t[0] == (CC_PATABLE | CC_READ)) ++reads;
    if (t[0] == (CC_PATABLE | CC_READ | CC_BURST)) ++burst_reads;
    if (t[0] == CC_FREND0 && t.size() == 2) CHECK(t[1] == 0x10);
    if (t[0] == CC_MDMCFG2 && t.size() == 2) CHECK(t[1] == 0x10);
  }
  CHECK(writes == 1 && reads == 6 && burst_reads == 3 && allocations == 0);
  for (size_t i = 0; i < 9; ++i) {
    const auto &read = transfers[write_position + 1 + i];
    const bool burst = i % 3 == 1;
    CHECK(read.size() == (burst ? 9 : 2));
    CHECK(read[0] == (CC_PATABLE | CC_READ | (burst ? CC_BURST : 0)));
    for (size_t j = 1; j < read.size(); ++j) CHECK(read[j] == 0);
  }
}

static void test_pa_configuration() {
  configuration_mode = true;
  transfers.clear();
  CC1101Driver initialized;
  CHECK(initialized.init(SPI2_HOST, 18, 23, 19, 21));
  check_pa_write();
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
  CHECK(frequency_queries > 0);
#endif
  // Reconfiguration must restore the complete table, not just its first entry.
  std::memset(pa_table, 0xFF, sizeof(pa_table));
  transfers.clear();
  initialized.apply_ramses_config();
  check_pa_write();
  CHECK(pa_table[0] == 0x50);
  for (size_t i = 1; i < sizeof(pa_table); ++i) CHECK(pa_table[i] == 0);

  transfers.clear();
  fail_pa_write = true;
  CC1101Driver failed_init;
  CHECK(!failed_init.init(SPI2_HOST, 18, 23, 19, 21));
  CHECK(transfers.back() == std::vector<uint8_t>({CC_PATABLE | CC_BURST, 0x50, 0, 0, 0, 0, 0, 0, 0}));
  CHECK(allocations == 0); // No readback or RX activation after a failed write.
  const auto count = transfers.size();
  failed_init.apply_ramses_config();
  CHECK(transfers.size() == count);
  fail_pa_write = false;

  for (bool communication_error : {false, true}) {
    Driver bad_read;
    transfers.clear();
    fail_pa_read = communication_error;
    corrupt_pa_read = !communication_error;
    bad_read.apply_ramses_config();
    CHECK(bad_read.failed());
    CHECK(transfers.back()[0] == (CC_PATABLE | CC_READ));
    CHECK(allocations == 0);
  }
  fail_pa_read = corrupt_pa_read = false;
  // Each mismatch must finish all nine reads, without reprogramming the table.
  for (bool *fault : {&corrupt_pa_read, &corrupt_pa_burst, &corrupt_pa_tail, &corrupt_pa_storage}) {
    transfers.clear(); pa_read_attempts = 0; *fault = true;
    Driver bad_table;
    bad_table.apply_ramses_config();
    CHECK(bad_table.failed() && pa_read_attempts == 9);
    check_pa_write();
    CHECK(transfers.back()[0] == (CC_PATABLE | CC_READ));
    *fault = false;
  }
  for (int fail = 1; fail <= 9; ++fail) {
    transfers.clear(); pa_read_attempts = 0; fail_pa_read_at = fail;
    Driver failed_diagnostic;
    failed_diagnostic.apply_ramses_config();
    CHECK(failed_diagnostic.failed() && pa_read_attempts == fail && allocations == 0);
    const auto transfer_count = transfers.size();
    failed_diagnostic.apply_ramses_config();
    CHECK(transfers.size() == transfer_count);
  }
  fail_pa_read_at = -1;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 1, 0)
  // A diagnostic frequency query error is logged, not a radio SPI failure.
  fail_frequency_query = true;
  CC1101Driver frequency_unknown;
  CHECK(frequency_unknown.init(SPI2_HOST, 18, 23, 19, 21));
  fail_frequency_query = false;
#endif
  configuration_mode = false;
}

static void reset_radio_model(RadioModel::Fault fault = RadioModel::NONE) {
  radio = RadioModel{};
  radio.enabled = true;
  radio.fault = fault;
  radio.registers[CC_IOCFG0] = 0x2E;
  test_time_us = 0;
  test_poll_delay_us = 500;
  transfers.clear();
}

static void test_tx_procedure() {
  std::vector<uint8_t> data(230);
  for (size_t i = 0; i < data.size(); ++i) data[i] = static_cast<uint8_t>(i);
  for (size_t len : {size_t(1), size_t(63), size_t(64), size_t(65), size_t(229)}) {
    reset_radio_model();
    Driver driver;
    const auto report = driver.transmit(data.data(), len);
    if (report.result != TxResult::SUCCESS || !report.rx_restored)
      std::cerr << "TX length=" << len << " result=" << tx_result_name(report.result)
                << " rx=" << report.rx_restored << " before=" << unsigned(report.before_state)
                << "/" << unsigned(report.before_bytes) << " final=" << unsigned(report.final_state)
                << "/" << unsigned(report.final_bytes) << '\n';
    CHECK(report.result == TxResult::SUCCESS && report.rx_restored);
    CHECK(report.queued == len && radio.stx_count == 1 && radio.packet_length == len);
    CHECK(radio.emitted == std::vector<uint8_t>(data.begin(), data.begin() + len));
    CHECK(radio.accepted == radio.emitted && radio.fifo.empty());
    CHECK(radio.state == 0x0D && radio.reset_count == 0 && allocations == 0);
    CHECK(radio.registers[CC_PKTCTRL0] == 0x32 && radio.registers[CC_PKTCTRL1] == 4);
    CHECK(radio.registers[CC_PKTLEN] == 0x3D && radio.registers[CC_MCSM1] == 0x30);
    CHECK(radio.registers[CC_MDMCFG2] == 0x10);
    for (const auto &t : transfers) CHECK(t[0] != (CC_PATABLE | CC_BURST));
  }
  // The actual codec is linked into this target: all 59 experimental bytes pass
  // through the production driver, not a reconstruction inside the mock.
  RamsesMessage message;
  CHECK(message.from_hgi80("RQ --- 18:000730 01:067539 --:------ 30C9 001 00"));
  auto reference = message.to_fifo_frame();
  CHECK(reference.size() == 59);
  reset_radio_model();
  Driver reference_driver;
  CHECK(reference_driver.transmit(reference.data(), reference.size()).result == TxResult::SUCCESS);
  CHECK(radio.emitted == reference);
  reset_radio_model(); Driver hook_driver; unsigned hook_calls = 0;
  auto prepare_rx = [](void *arg) {
    CHECK(radio.state == 0x01 && radio.registers[CC_PKTCTRL0] == 0x32);
    ++*static_cast<unsigned *>(arg);
  };
  CHECK(hook_driver.transmit(reference.data(), reference.size(), prepare_rx, &hook_calls).rx_restored);
  CHECK(hook_calls == 1);
  for (size_t len : {size_t(0), size_t(230)}) {
    reset_radio_model(); Driver invalid;
    CHECK(invalid.transmit(data.data(), len).result == TxResult::INVALID_LENGTH);
    CHECK(transfers.empty() && allocations == 0);
  }
  reset_radio_model(); Driver null_data;
  CHECK(null_data.transmit(nullptr, 1).result == TxResult::INVALID_LENGTH);
  CHECK(transfers.empty());

  for (const auto &[fault, expected] : std::vector<std::pair<RadioModel::Fault, TxResult>>{
      {RadioModel::NO_START, TxResult::START_TIMEOUT},
      {RadioModel::NO_END, TxResult::COMPLETION_TIMEOUT},
      {RadioModel::UNDERFLOW_FAULT, TxResult::FIFO_UNDERFLOW},
      {RadioModel::BAD_STATE, TxResult::UNEXPECTED_STATE},
      {RadioModel::COUNT_MISMATCH, TxResult::UNEXPECTED_STATE},
      {RadioModel::UNSTABLE, TxResult::UNSTABLE_STATUS},
      {RadioModel::IDLE_STUCK, TxResult::IDLE_TIMEOUT}}) {
    reset_radio_model(fault); Driver driver;
    const auto report = driver.transmit(data.data(), 65);
    CHECK(report.result == expected);
    CHECK(report.rx_restored == (fault != RadioModel::IDLE_STUCK));
    CHECK(allocations == 0);
    if (radio.stx_count) CHECK(radio.reset_count == 1);
    if (fault == RadioModel::NO_END) CHECK(report.queued == 65); // Queued != success.
  }
  reset_radio_model(RadioModel::GLITCH); Driver glitch;
  CHECK(glitch.transmit(data.data(), 229).result == TxResult::SUCCESS);
  CHECK(radio.glitch_sent && radio.emitted.size() == 229);

  // Preemption exceeding FIFO reserve must become underflow, never success.
  reset_radio_model(); test_poll_delay_us = 20000; Driver preempted;
  const auto late = preempted.transmit(data.data(), 229);
  CHECK(late.result == TxResult::FIFO_UNDERFLOW && late.rx_restored);

  // Inject a transfer error at EVERY transaction of a successful long TX,
  // including setup, refill, completion checks and recovery.
  reset_radio_model(); Driver baseline;
  CHECK(baseline.transmit(data.data(), 229).rx_restored);
  const int call_count = radio.calls;
  for (int fail = 1; fail <= call_count; ++fail) {
    reset_radio_model(); radio.fail_at = fail; Driver broken;
    const auto report = broken.transmit(data.data(), 229);
    CHECK(report.result == TxResult::SPI_ERROR && !report.rx_restored);
    CHECK(broken.failed() && allocations == 0);
    CHECK(radio.calls == fail); // No bus accesses after the latched failure.
  }
  reset_radio_model(); fail_allocation = true; Driver oom;
  CHECK(oom.transmit(data.data(), 59).result == TxResult::RESOURCE_ERROR);
  fail_allocation = false;
  reset_radio_model(); test_timer_fail = true; Driver timer_error;
  CHECK(timer_error.transmit(data.data(), 59).result == TxResult::RESOURCE_ERROR);
  test_timer_fail = false;
  CHECK(test_live_semaphores == 0);
  reset_radio_model(); test_timer_start_fail = true; Driver start_error;
  CHECK(start_error.transmit(data.data(), 59).result == TxResult::RESOURCE_ERROR);
  test_timer_start_fail = false;
  CHECK(test_live_semaphores == 0);
  reset_radio_model(); test_timer_hold = true; Driver wait_error;
  CHECK(wait_error.transmit(data.data(), 59).result == TxResult::RESOURCE_ERROR);
  test_timer_hold = false;
  CHECK(test_live_semaphores == 0);
  // The timer task already dispatched a callback but has not entered it yet.
  // Its private state must outlive the stack wait object and timer handle.
  reset_radio_model(); test_callback_dispatched = true; Driver delayed_callback;
  CHECK(delayed_callback.transmit(data.data(), 59).result == TxResult::RESOURCE_ERROR);
  CHECK(test_live_semaphores == 1 && test_pending_callback != nullptr);
  test_pending_callback(test_pending_arg);
  test_pending_callback = nullptr; test_pending_arg = nullptr;
  test_callback_dispatched = false;
  CHECK(test_live_semaphores == 0);
  radio.enabled = false;
}

int main() {
  Driver d;
  CHECK(d.strobe(CC_SNOP) == 0x2B);
  CHECK(d.write_reg(CC_IOCFG0, 0x2E) == 0x2B);
  CHECK(d.read_reg(CC_VERSION) == 0xA7);
  CHECK(transfers.back()[0] == (CC_VERSION | CC_READ));
  CHECK(d.write_fifo(0x55) == 0x0B);
  struct { uint8_t before = 0xCC, status = 0, after = 0xDD; } guarded;
  uint8_t data[65]{};
  for (size_t i = 0; i < sizeof(data); ++i) data[i] = static_cast<uint8_t>(i);
  for (size_t len : {size_t(1), size_t(2), size_t(4), size_t(5), size_t(63), size_t(64)}) {
    CHECK(d.spi_write_bytes(&guarded.status, data, len));
    CHECK(guarded.before == 0xCC && guarded.status == 0x2B && guarded.after == 0xDD);
  }
  struct { uint8_t before = 0xCC, rx[2]{}, after = 0xDD; } read_guard;
  CHECK(d.spi_read_bytes(read_guard.rx, data, 2));
  CHECK(read_guard.before == 0xCC && read_guard.after == 0xDD);
  CHECK(read_guard.rx[0] == 0x2B && read_guard.rx[1] == 0xA7);
  CHECK(allocations == 0);
  for (size_t len : {size_t(1), size_t(63), size_t(64)}) {
    transfers.clear();
    d.write_fifo_burst(data, len);
    std::vector<uint8_t> payload;
    for (const auto &t : transfers) {
      CHECK(t[0] == (CC_FIFO | CC_BURST));
      payload.insert(payload.end(), t.begin() + 1, t.end());
    }
    CHECK(payload == std::vector<uint8_t>(data, data + len));
    CHECK(transfers.size() == (len == 64 ? 2 : 1));
  }
  transfers.clear();
  d.write_fifo_burst(nullptr, 0);
  CHECK(transfers.empty() && !d.failed());
  for (size_t len : {size_t(0), size_t(65)}) {
    Driver bad;
    CHECK(!bad.spi_write_bytes(&guarded.status, data, len));
    CHECK(bad.failed() && transfers.empty());
  }
  struct Uninitialized : CC1101Driver {} uninitialized;
  CHECK(uninitialized.strobe(CC_SNOP) == CC_CHIP_RDY);
  Driver no_status;
  CHECK(!no_status.spi_write_bytes(nullptr, data, 1));
  Driver no_tx;
  CHECK(!no_tx.spi_read_bytes(data, nullptr, 1));
  Driver no_rx;
  CHECK(!no_rx.spi_read_bytes(nullptr, data, 1));
  Driver overflow;
  overflow.write_fifo_burst(data, 65);
  CHECK(overflow.failed() && transfers.empty());
  Driver null_fifo;
  null_fifo.write_fifo_burst(nullptr, 1);
  CHECK(null_fifo.failed());
  Driver oom;
  fail_allocation = true;
  CHECK(!oom.spi_write_bytes(&guarded.status, data, 64));
  CHECK(allocations == 0 && transfers.empty());
  fail_allocation = false;
  Driver broken;
  fail_transfer = true;
  Driver failed_read;
  uint8_t unchanged[2] = {0xCC, 0xDD};
  CHECK(!failed_read.spi_read_bytes(unchanged, data, 2));
  CHECK(unchanged[0] == 0xCC && unchanged[1] == 0xDD);
  CC1101Driver failed_init;
  CHECK(!failed_init.init(SPI2_HOST, 18, 23, 19, 21));
  CHECK(broken.write_reg(CC_IOCFG0, 0x2E) == CC_CHIP_RDY);
  CHECK(broken.write_fifo(0x55) == 0);
  const auto count = transfers.size();
  broken.enter_idle_mode(); broken.enter_rx_mode(); broken.enter_tx_mode();
  broken.apply_ramses_config(); broken.fifo_end();
  CHECK(transfers.size() == count); // No retries or infinite state polling.
  Driver burst_error;
  burst_error.write_fifo_burst(data, 64);
  CHECK(transfers.size() == count + 1 && allocations == 0);
  fail_transfer = false;
  CHECK(broken.strobe(CC_SNOP) == CC_CHIP_RDY); // Error remains latched.
  CHECK(transfers.size() == count + 1);
  test_pa_configuration();
  test_tx_procedure();
  std::cout << "CC1101 SPI regression checks passed\n";
}
