#include "components/ramses_esp/cc1101_driver.h"
#include "esp_heap_caps.h"
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <vector>

using namespace esphome::ramses_esp;
#define CHECK(x) do { if (!(x)) { std::cerr << "Failed: " #x << " at " << __LINE__ << '\n'; std::exit(1); } } while (0)
static bool fail_transfer = false, fail_allocation = false;
static int allocations = 0;
static bool configuration_mode = false, fail_pa_write = false, fail_pa_read = false;
static bool corrupt_pa_read = false;
static uint8_t pa_table[8]{};
static std::vector<std::vector<uint8_t>> transfers;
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
  if (configuration_mode) {
    if (size == 1) {
      rx[0] = tx[0] == CC_SRX ? CC_STATE_RX : CC_STATE_IDLE;
    } else if (tx[0] == (CC_PATABLE | CC_BURST)) {
      CHECK(size == 9);
      if (fail_pa_write) return 2;
      std::memcpy(pa_table, tx + 1, sizeof(pa_table));
    } else if (tx[0] == (CC_PATABLE | CC_READ)) {
      CHECK(size == 2);
      if (fail_pa_read) return 2;
      rx[1] = corrupt_pa_read ? 0 : pa_table[0];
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
  size_t writes = 0, reads = 0;
  for (const auto &t : transfers) {
    CHECK(t[0] != CC_PATABLE); // No single-entry writes.
    if (t[0] == (CC_PATABLE | CC_BURST)) {
      ++writes;
      CHECK(t == expected); // Header plus all eight entries: 72 SPI bits.
    }
    if (t[0] == (CC_PATABLE | CC_READ)) ++reads;
    if (t[0] == CC_FREND0 && t.size() == 2) CHECK(t[1] == 0x10);
    if (t[0] == CC_MDMCFG2 && t.size() == 2) CHECK(t[1] == 0x10);
  }
  CHECK(writes == 1 && reads == 1 && allocations == 0);
}

static void test_pa_configuration() {
  configuration_mode = true;
  transfers.clear();
  CC1101Driver initialized;
  CHECK(initialized.init(SPI2_HOST, 18, 23, 19, 21));
  check_pa_write();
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
  fail_pa_read = corrupt_pa_read = configuration_mode = false;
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
  std::cout << "CC1101 SPI regression checks passed\n";
}
