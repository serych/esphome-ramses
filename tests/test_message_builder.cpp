#include "components/ramses_esp/ramses_message.h"
#include "components/ramses_esp/ramses_codec.h"
#include "components/ramses_esp/ramses_poller.h"
#include <array>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <sstream>
#include <vector>
using namespace esphome::ramses_esp;
#define CHECK(x) do { if (!(x)) { std::cerr << "FAIL " #x << " at " << __LINE__ << '\n'; std::exit(1); } } while (0)
static const auto gateway = RamsesAddress::from_string("18:000730");
static const auto controller = RamsesAddress::from_string("01:067539");
static std::vector<uint8_t> hex(const char *text) {
  std::istringstream input(text); std::vector<uint8_t> out; unsigned value;
  while (input >> std::hex >> value) out.push_back(static_cast<uint8_t>(value));
  return out;
}
static uint8_t wire_header(const RamsesMessage &m) {
  const auto uart = m.to_uart_frame();
  return (manchester_decode(uart[21]) << 4) | manchester_decode(uart[22]);
}
static void test_poll_equivalence() {
  RamsesPoller poller;
  poller.set_gateway_address(gateway);
  poller.register_device(controller, PollerDeviceType::CTL, 0);
  poller.register_zone(controller, 0, false, 0);
  poller.register_zone(controller, 3, false, 0);
  const char *commands[] = {
    "RQ --- 18:000730 01:067539 --:------ 2E04 001 FF",
    "RQ --- 18:000730 01:067539 --:------ 10E0 001 00",
    "RQ --- 18:000730 01:067539 --:------ 0004 002 0300",
    "RQ --- 18:000730 01:067539 --:------ 000C 002 0304",
    "RQ --- 18:000730 01:067539 --:------ 2349 002 0300",
    "RQ --- 18:000730 01:067539 --:------ 30C9 001 03",
    "RQ --- 18:000730 01:067539 --:------ 30C9 001 00"};
  for (const char *command : commands) {
    RamsesMessage tcp; CHECK(tcp.from_hgi80(command));
    const PollingTask *task = nullptr;
    for (const auto &[key, candidate] : poller.get_tasks())
      if (key.opcode == ((tcp.opcode[0] << 8) | tcp.opcode[1]) &&
          candidate.payload_len == tcp.len && !std::memcmp(candidate.payload, tcp.payload, tcp.len))
        task = &candidate;
    CHECK(task != nullptr);
    const auto automatic = poller.build_poll_message(*task);
    std::cout << "Compare " << command << '\n';
    CHECK(automatic.type == RAMSES_MSG_RQ && tcp.type == RAMSES_MSG_RQ);
    CHECK(wire_header(automatic) == 0x0C && wire_header(tcp) == 0x0C);
    CHECK(automatic.fields == tcp.fields && automatic.rx_fields == tcp.rx_fields);
    CHECK(!std::memcmp(automatic.addr, tcp.addr, sizeof(tcp.addr)));
    CHECK(!std::memcmp(automatic.param, tcp.param, sizeof(tcp.param)));
    CHECK(!std::memcmp(automatic.opcode, tcp.opcode, sizeof(tcp.opcode)));
    CHECK(automatic.len == tcp.len && automatic.n_payload == tcp.n_payload);
    CHECK(!std::memcmp(automatic.payload, tcp.payload, sizeof(tcp.payload)));
    CHECK(automatic.csum == tcp.csum);
    CHECK(automatic.calculate_checksum() == tcp.calculate_checksum());
    CHECK(automatic.to_hgi80() == tcp.to_hgi80());
    CHECK(automatic.to_uart_frame() == tcp.to_uart_frame());
    CHECK(automatic.to_fifo_frame() == tcp.to_fifo_frame());
    CHECK(automatic.is_valid());
    if (tcp.opcode[0] == 0x30 && tcp.opcode[1] == 0xC9 && tcp.payload[0] == 0) {
      const auto golden = hex(
        "55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 "
        "7F C0 16 65 55 65 4A B2 D4 B3 2B 4A B3 2D 35 33 4A B4 CC AB "
        "54 D3 55 2D 4B 2A CB 54 B4 AB 4A CA B2 AD 55 54 D5 95 57");
      CHECK(golden.size() == 59 && automatic.to_fifo_frame() == golden);
    }
  }
}
static void check_type(const RamsesMessageBuilder &builder, RamsesMsgType type) {
  const auto m = builder.build();
  CHECK(m.type == type && (m.fields & RAMSES_F_MASK) == static_cast<uint8_t>(type));
}
static void test_builder_variants() {
  using Packed = binary::Struct<"!BH">;
  const std::array<uint8_t, 3> bytes{0x12, 0x34, 0x56};
  const std::vector<uint8_t> vector(bytes.begin(), bytes.end());
  for (auto type : {RAMSES_MSG_RQ, RAMSES_MSG_I, RAMSES_MSG_W, RAMSES_MSG_RP}) {
    for (unsigned layout = 0; layout < 4; ++layout) {
      // Independent address/header layout constants, not a parser round-trip.
      const uint8_t address_flags[] = {0x70, 0x40, 0x50, 0x30};
      for (unsigned params = 0; params < 4; ++params) {
        for (unsigned variant = 0; variant < 7; ++variant) {
          auto b = RamsesMessage::builder(type);
          b.fields(address_flags[layout]); check_type(b, type);
          for (unsigned i = 0; i < 3; ++i)
            if (address_flags[layout] & (RAMSES_F_ADDR0 << i)) b.addr(i, gateway);
          check_type(b, type);
          if (params & 1) b.param0(0x17);
          if (params & 2) b.param1(0x29);
          check_type(b, type);
          if (variant % 2) b.opcode(uint16_t(0x30C9));
          else b.opcode(0x30, 0xC9);
          check_type(b, type);
          switch (variant) {
            case 0: b.payload(bytes.data(), bytes.size()); break;
            case 1: b.payload(std::span<const uint8_t>(bytes)); break;
            case 2: b.payload(vector); break;
            case 3: b.payload({0x12, 0x34, 0x56}); break;
            case 4: b.payload_byte(0x12).payload_byte(0x34).payload_byte(0x56); break;
            case 5: b.payload_packed<Packed>(uint8_t(0x12), uint16_t(0x3456)); break;
            case 6: b.payload(nullptr, 0); break;
          }
          check_type(b, type);
          b.rssi(42).timestamp("test"); check_type(b, type);
          auto m = b.build();
          const uint8_t expected_header = (static_cast<uint8_t>(type) << 4) |
              (layout << 2) | ((params & 1) ? 2 : 0) | ((params & 2) ? 1 : 0);
          CHECK(wire_header(m) == expected_header);
          CHECK((m.rx_fields & 3) == 3 && m.is_valid());
          CHECK((m.rx_fields & address_flags[layout]) == address_flags[layout]);
          CHECK((m.rx_fields & (RAMSES_F_PARAM0 | RAMSES_F_PARAM1)) ==
                (((params & 1) ? RAMSES_F_PARAM0 : 0) | ((params & 2) ? RAMSES_F_PARAM1 : 0)));
          CHECK(m.len == (variant == 6 ? 0 : 3));
          if (variant != 6) CHECK(!std::memcmp(m.payload, bytes.data(), bytes.size()));
          // Set type last and reverse the opcode/payload order.
          auto reversed = RamsesMessage::builder(RAMSES_MSG_RP);
          reversed.payload(m.payload, m.len).opcode(0x30, 0xC9).fields(address_flags[layout]);
          for (unsigned i = 0; i < 3; ++i)
            if (address_flags[layout] & (RAMSES_F_ADDR0 << i)) reversed.addr(i, gateway);
          if (params & 1) reversed.param0(0x17);
          if (params & 2) reversed.param1(0x29);
          reversed.type(type);
          CHECK(reversed.build().to_fifo_frame() == m.to_fifo_frame());
        }
      }
    }
    auto binding = RamsesMessage::builder(type);
    binding.from(gateway).to(controller).opcode(0x1FC9).append_binding(0, 0x30C9, gateway);
    check_type(binding, type);
    CHECK(binding.build().len == 6 && binding.build().is_valid());
    auto from_to = RamsesMessage::builder(type);
    from_to.from(gateway).to(controller).opcode(0).payload({});
    CHECK(wire_header(from_to.build()) == ((static_cast<uint8_t>(type) << 4) | 0x0C));
  }
  CHECK(RamsesMessage::query().build().type == RAMSES_MSG_RQ);
  CHECK(RamsesMessage::info().build().type == RAMSES_MSG_I);
  CHECK(RamsesMessage::write().build().type == RAMSES_MSG_W);
  CHECK(RamsesMessage::reply().build().type == RAMSES_MSG_RP);
  auto raw = RamsesMessage::query();
  raw.fields(RAMSES_F_ADDR0 | RAMSES_F_ADDR1 | RAMSES_MSG_W);
  check_type(raw, RAMSES_MSG_W); // Raw fields explicitly supplied type bits.
}
int main() {
  test_poll_equivalence();
  test_builder_variants();
  std::cout << "Builder: seven poll/parser pairs, golden FIFO and four message types passed\n";
}
