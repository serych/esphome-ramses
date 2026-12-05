#include "components/ramses_esp/ramses_message.h"
#include "components/ramses_esp/ramses_codec.h"
#include "components/ramses_esp/ramses_poller.h"
#include "components/ramses_esp/ramses_frame.h"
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
// No radio is attached to the native frame handler. Satisfy the optional RSSI
// link dependency without linking or invoking the hardware CC1101 driver.
uint8_t esphome::ramses_esp::CC1101Driver::read_rssi() { return 0; }

static std::vector<uint8_t> wire_body(const RamsesMessage &m) {
  const auto uart = m.to_uart_frame();
  std::vector<uint8_t> body;
  for (size_t i = 21; i + 2 < uart.size(); i += 2) {
    CHECK(manchester_code_valid(uart[i]) && manchester_code_valid(uart[i + 1]));
    body.push_back((manchester_decode(uart[i]) << 4) | manchester_decode(uart[i + 1]));
  }
  unsigned sum = 0;
  for (uint8_t b : body) sum += b;
  CHECK((sum & 255) == 0);
  return body;
}
static void compare_protocol(const RamsesMessage &a, const RamsesMessage &b) {
  CHECK(a.type == b.type);
  CHECK((a.fields & 0x7F) == (b.fields & 0x7F)); // RSSI is host metadata.
  CHECK((a.rx_fields & 0x7F) == (b.rx_fields & 0x7F));
  CHECK(!std::memcmp(a.addr, b.addr, sizeof(a.addr)));
  CHECK(!std::memcmp(a.param, b.param, sizeof(a.param)));
  CHECK(!std::memcmp(a.opcode, b.opcode, sizeof(a.opcode)));
  CHECK(a.len == b.len && a.n_payload == b.n_payload);
  CHECK(!std::memcmp(a.payload, b.payload, a.len));
  CHECK(a.csum == b.csum && a.is_valid() && b.is_valid());
  CHECK(wire_body(a) == wire_body(b));
  CHECK(a.to_uart_frame() == b.to_uart_frame());
  CHECK(a.to_fifo_frame() == b.to_fifo_frame());
}
class NativeFrameDecoder : public RamsesFrameHandler {
 public:
  RamsesMessage decode(const RamsesMessage &source) {
    unsigned callbacks = 0;
    RamsesMessage decoded;
    this->set_on_message_callback([&](const RamsesMessage &m) { decoded = m; ++callbacks; });
    this->reset_rx(); this->rx_state_ = FRM_RX_IDLE;
    const auto fifo = source.to_fifo_frame();
    const size_t characters = source.to_uart_frame().size();
    auto bit = [&](size_t position) { return (fifo[position / 8] >> (7 - position % 8)) & 1; };
    // Simulate just the hardware UART, then use the real production RX decoder.
    for (size_t i = 0; i < characters; ++i) {
      CHECK(bit(i * 10) == 0 && bit(i * 10 + 9) == 1);
      uint8_t byte = 0;
      for (unsigned j = 0; j < 8; ++j) byte |= bit(i * 10 + 1 + j) << j;
      this->process_rx_byte(byte);
    }
    for (size_t i = characters * 10; i < fifo.size() * 8; ++i) CHECK(bit(i) == 1);
    CHECK(callbacks == 1);
    this->set_on_message_callback(nullptr);
    return decoded;
  }
};
static void test_parser_type_vectors() {
  struct Case { const char *verb; RamsesMsgType type; uint8_t fields, header, checksum, man_header, man_checksum;
                uint8_t fifo26, fifo53, fifo54; };
  // Fixed values independently derived from the protocol layout. RQ retains
  // the experimental vector; other types use manually checked header/checksum.
  const Case cases[] = {
    {"RQ", RAMSES_MSG_RQ, 0x30, 0x0C, 0xF7, 0xAA, 0x55, 0x4A, 0xAD, 0x55},
    {" I", RAMSES_MSG_I,  0x31, 0x1C, 0xE7, 0xA9, 0x56, 0x52, 0xAC, 0xD5},
    {" W", RAMSES_MSG_W,  0x32, 0x2C, 0xD7, 0xA6, 0x59, 0x4C, 0xAD, 0x35},
    {"RP", RAMSES_MSG_RP, 0x33, 0x3C, 0xC7, 0xA5, 0x5A, 0x54, 0xAC, 0xB5}};
  for (const auto &c : cases) {
    const std::string text = std::string("--- ") + c.verb + " --- 18:000730 01:067539 --:------ 30C9 001 00";
    RamsesMessage m;
    CHECK(m.from_hgi80(text));
    CHECK(m.type == c.type && m.fields == c.fields);
    CHECK((m.fields & RAMSES_F_MASK) == static_cast<uint8_t>(c.type));
    CHECK(m.rx_fields == 0x33); // Opcode+length, addresses; never type bits.
    CHECK(wire_header(m) == c.header && m.csum == c.checksum);
    auto expected_body = hex("0C 48 02 DA 05 07 D3 30 C9 01 00 F7");
    expected_body[0] = c.header; expected_body.back() = c.checksum;
    CHECK(wire_body(m) == expected_body);
    auto expected_uart = hex(
      "55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 "
      "FF 00 33 55 53 AA 5A 9A 6A AA A6 59 66 AA 99 "
      "AA 95 59 A5 A5 AA 5A 69 AA A9 AA AA 55 95 35 55");
    expected_uart[21] = c.man_header; expected_uart[43] = c.man_checksum;
    CHECK(m.to_uart_frame() == expected_uart);
    auto expected_fifo = hex(
      "55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 55 "
      "7F C0 16 65 55 65 4A B2 D4 B3 2B 4A B3 2D 35 33 4A B4 CC AB "
      "54 D3 55 2D 4B 2A CB 54 B4 AB 4A CA B2 AD 55 54 D5 95 57");
    expected_fifo[26] = c.fifo26; expected_fifo[53] = c.fifo53; expected_fifo[54] = c.fifo54;
    CHECK(m.to_fifo_frame() == expected_fifo);
    CHECK(m.to_hgi80() == text);
    auto built = RamsesMessage::builder(c.type).from(gateway).to(controller).opcode(0x30C9).payload({0}).build();
    compare_protocol(m, built);
    NativeFrameDecoder decoder;
    compare_protocol(m, decoder.decode(m));
  }
}
static void test_parser_builder_matrix() {
  const uint8_t addresses[] = {0x70, 0x40, 0x50, 0x30};
  const uint8_t type_bits[] = {0x00, 0x10, 0x20, 0x30};
  for (unsigned type = 0; type < 4; ++type) {
    for (unsigned layout = 0; layout < 4; ++layout) {
      for (unsigned params = 0; params < 4; ++params) {
        for (unsigned length : {0u, 3u, 64u}) {
          auto b = RamsesMessage::builder(static_cast<RamsesMsgType>(type));
          for (unsigned i = 0; i < 3; ++i)
            if (addresses[layout] & (RAMSES_F_ADDR0 << i)) b.addr(i, i == 1 ? controller : gateway);
          if (params & 1) b.param0(23);
          if (params & 2) b.param1(41);
          std::vector<uint8_t> payload(length, 0x42);
          b.opcode(0x30C9).payload(payload).rssi(45);
          auto built = b.build();
          const uint8_t expected_header = type_bits[type] | (layout << 2) |
                                         ((params & 1) ? 2 : 0) | ((params & 2) ? 1 : 0);
          CHECK(wire_header(built) == expected_header);
          NativeFrameDecoder decoder;
          compare_protocol(built, decoder.decode(built)); // Both optional binary parameters.
          if (params & 2) continue; // HGI80 text has no representation for param1.
          const auto text = built.to_hgi80();
          RamsesMessage parsed;
          CHECK(parsed.from_hgi80(text));
          CHECK(parsed.to_hgi80() == text && wire_header(parsed) == expected_header);
          CHECK(parsed.fields == built.fields && parsed.rx_fields == built.rx_fields);
          CHECK(parsed.rssi == 45);
          compare_protocol(built, parsed);
        }
      }
    }
  }
}
static void test_live_messages() {
  const char *messages[] = {
    "RQ --- 18:000730 01:067539 --:------ 30C9 001 00",
    "RP --- 01:067539 18:000730 --:------ 30C9 003 0008DB",
    "I --- 01:067539 --:------ 01:067539 1F09 003 FF0780",
    "I --- 01:067539 --:------ 01:067539 2309 012 0008FC0108FC0208CA03092E"};
  const uint8_t expected_headers[] = {0x0C, 0x3C, 0x18, 0x18};
  const uint8_t expected_checksums[] = {0xF7, 0xE2, 0x79, 0xDB};
  for (size_t i = 0; i < 4; ++i) {
    const char *text = messages[i];
    RamsesMessage parsed, reparsed;
    CHECK(parsed.from_hgi80(text));
    CHECK(wire_header(parsed) == expected_headers[i]);
    CHECK(parsed.csum == expected_checksums[i]);
    const auto canonical = parsed.to_hgi80();
    CHECK(reparsed.from_hgi80(canonical) && reparsed.to_hgi80() == canonical);
    compare_protocol(parsed, reparsed);
    NativeFrameDecoder decoder;
    compare_protocol(parsed, decoder.decode(parsed));
  }
}
int main() {
  test_parser_type_vectors();
  test_parser_builder_matrix();
  test_live_messages();
  test_poll_equivalence();
  test_builder_variants();
  std::cout << "Builder/parser: seven poll pairs, four fixed type vectors, 96 text pairs, "
               "192 binary round trips and four live messages passed\n";
}
