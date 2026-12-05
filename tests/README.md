# RAMSES ESP Testing & Parity Framework

This directory contains the automated test suite, mock hardware simulators, and dual-sided parity verification harness for `esphome-ramses`.

---

## 1. Why We Test This Way

The Honeywell RAMSES II protocol and multi-vendor MVHR ecosystem (Orcon, Itho, Vasco, Zehnder) have been reverse-engineered over many years in Python by the `ramses_rf` / `ramses_cc` community. 

When porting this functionality to high-performance, zero-heap C++ in ESPHome, we face two critical testing challenges:
1. **Physical RF Hardware Constraints**: We cannot rely on having physical Evohome controllers, TRVs, or MVHR units connected to CI runners.
2. **Behavioral Divergence Risk**: Subtle protocol edge cases (sentinel error values like `0x7FFF`, multi-zone array packing, fixed-point scalings, OEM byte signatures) could silently break if our C++ decoders disagree with standard `ramses_rf` decoding.

To solve both challenges, we use a **Dual-Sided Parity Testing Architecture**:

```
                         ┌────────────────────────────────────┐
                         │   Canonical Test Fixtures (JSON)   │
                         │   `tests/fixtures/parity_cases.json`│
                         └─────────────────┬──────────────────┘
                                           │ Input Packet (HGI80) & Expected Values
                  ┌────────────────────────┴────────────────────────┐
                  │                                                 │
                  ▼                                                 ▼
     ┌─────────────────────────┐                       ┌─────────────────────────┐
     │    C++ Decoder Suite    │                       │    Python ramses_rf     │
     │  `test_parity_cases`    │                       │  `test_parity_harness`  │
     └────────────┬────────────┘                       └────────────┬────────────┘
                  │ Decoded C++ Values                              │ Decoded Python Values
                  │                                                 │
                  └────────────────────────┬────────────────────────┘
                                           │
                                           ▼
                         ┌────────────────────────────────────┐
                         │   Assert 100% Differential Parity  │
                         └────────────────────────────────────┘
```

---

## 2. Directory Structure

* **`fixtures/parity_cases.json`**:  
  The single source of truth containing canonical test cases across all supported opcodes (`1F09`, `2309`, `30C9`, `0004`, `22F1`, `10E0`, `3150`, `1060`, `3220`, `10D0`). It specifies the raw HGI80 packet and the exact expected decoded fields.
* **`mock/mock_ramses_esp.h` / `mock_ramses_esp.cpp`**:  
  Universal simulation engine containing configurable virtual devices:
  * `MockEvohomeController`: Simulates multi-zone heating controllers with ASCII zone name queries (`RQ 0004`), structure queries (`RQ 0005`), setpoint queries (`RQ 2309`), and setpoint/mode writes (`W 2309`, `W 1F09`).
  * `MockMvhrVentilator`: Simulates MVHR units with configurable vendor profiles (Orcon, Itho, Vasco, Zehnder), OEM signatures (`RQ 10E0`), and fan speed commands (`W 22F1`).
  * `MockTrv`: Simulates radiator valves broadcasting heat demand (`0x3150`) and battery telemetry (`0x1060`).
  * `MockOpenThermBridge`: Simulates boiler bridges broadcasting modulation and status (`0x3220`).
* **`test_protocol.cpp`**:  
  Low-level unit tests for Manchester codecs, address parsing/formatting, and HGI80 framing.
* **`test_mock.cpp`**:  
  Integration tests verifying virtual device simulation and bidirectional query/reply flows.
* **`test_parity_cases.cpp`**:  
  C++ test runner that validates the parity fixture structure, parses each HGI80 frame, and verifies the currently covered semantic fields.
* **`test_parser_corpus.cpp`**:  
  Bulk corpus regression test runner that recursively ingests the local corpus of **170 `packet.log` files**. It reports candidate frames, invalid packets, per-opcode coverage, and known-opcode decode failures; supported inbound payloads must decode successfully.
* **`test_payload_structure.cpp`**:
  Native minimum-length contract test covering every supported payload decoder.
* **`test_devices_sensors.cpp`**:  
  Integration tests for sensor and binary sensor types, including relay-index filtering and HVAC diagnostics such as bypass position/activity and filter lifetime.
* **`test_devices_climate.cpp`**:  
  Unit tests for multi-zone heating climate entities, target setpoint overrides, and mode synchronizations.
* **`test_devices_fan.cpp`**:  
  Unit tests for ventilation / fan platform across OEM schemes (Orcon, Vasco, Itho, Zehnder).
* **`test_devices_water_heater.cpp`**:  
  Unit tests for Domestic Hot Water (DHW) cylinder temperatures, setpoints, and operating states.

---

## 3. How to Run the Tests

### C++ Native Unit Tests & Corpus Regression (Instant Native Execution)
```bash
mkdir -p tests/build && cd tests/build
cmake ..
make -j4
ctest --output-on-failure
```

### Full Python & C++ Parity Harness
```bash
uv run python tests/test_parity_harness.py
```

The Python half requires the `ramses_rf`/`ramses_tx` dependencies to be installed in
the active environment. The native C++ parity target can be run independently with
`ctest --test-dir tests/build -R ParityJsonTest`.

### Regression Corpus Parity Subset
```bash
uv run python tests/test_parity_corpus.py
```

Run the native semantic bridge over the subset with:

```bash
uv run python tests/test_parity_corpus_native.py
```

### ESPHome Example Validation
```bash
python3 tests/validate_examples.py
```

This validates the base gateway, static device, and separate discovery examples
with `esphome config`. It checks the generated YAML contract without compiling
firmware or moving discovery behavior into `ramses_devices`.

This deterministically selects one inbound packet for each supported opcode and
payload-length variant from `ramses_rf/tests/fixtures/regression_packets_sorted.txt`.
The accompanying regression test also streams every structurally valid supported
inbound frame from the full 32,325-line fixture through `ramses_rf`.
Generate the JSON selection for inspection or future native differential tests with:

```bash
uv run python tests/extract_parity_corpus.py --output /tmp/parity_corpus.json
```

### C. Adding a New Test Case
To add coverage for a new opcode or vendor quirk:
1. Open `tests/fixtures/parity_cases.json`.
2. Add an entry with the test case name, description, raw HGI80 line, and expected decoded fields.
3. Run `python3 tests/test_parity_harness.py` to verify that both `ramses_rf` and the C++ decoders pass.

## CC1101 SPI safety regression

`CC1101SpiTest` compiles the production CC1101 driver with target-local ESP-IDF
stubs in `cc1101_stubs/`. The SPI double fills the complete receive region and
checks transaction lengths, inline storage, DMA allocation, header status,
FIFO burst segmentation, error latching, and allocation cleanup. Run it with
`ctest --test-dir tests/build -R CC1101SpiTest --output-on-failure`.
The TX tests model radio states and FIFO drain against a simulated microsecond clock.
The stubs do not emulate actual DMA, task scheduling, or GPIO routing.
GDO0 input mode and the receive-only UART mapping still require an ESP-IDF build
and later hardware verification. SPI errors stop further transfers until restart;
this test does not imply that an unreachable radio can be forced into IDLE.

## CC1101 TX procedure

`CC1101SpiTest` also covers prefill-before-STX, fixed packet configuration,
1/63/64/65/229-byte frames, the reference codec frame, bounded status sampling,
FIFO streaming without overflow, skipped observation of TX for a short packet,
start/completion/IDLE timeouts, underflow, status glitches, RX rearming order,
and an SPI failure injected at every transaction of a successful long transfer.

The production task polls every 500 us using a one-shot `esp_timer` and a private
semaphore (no FreeRTOS tick rounding). Between waits it uses short polling SPI
transactions. Refill begins at 48 FIFO bytes or fewer, normally leaving about
10 ms of airtime. The timer and DMA workspace are allocated before radio setup;
refills reuse the DMA workspace. Real scheduling delays still need measurement;
`max poll gap` in the DEBUG log exposes them. The model also checks that a 20 ms
scheduling gap is reported as underflow rather than success.

Successful TX restores only the RX packet registers; forced aborts reset and
reconfigure the radio to avoid the CC1101 extra-byte erratum. PATABLE is rewritten
only following that reset. UART FIFO/events and decoder state are cleared before
SRX via the host callback. A latched SPI error prevents verified RX recovery.

Hardware review sources:
- [CC1101 datasheet, packet handling and state control](https://www.ti.com/lit/ds/symlink/cc1101.pdf)
- [CC1101 silicon errata, SPI read synchronization and extra TX byte](https://www.ti.com/lit/er/swrz020e/swrz020e.pdf)

First hardware check: submit one read-only reference RQ, capture RF independently,
and compare the pre-STX state/FIFO count, final state, TX result and RX restoration
before testing long frames. Do not treat successful FIFO consumption as proof of
valid RF modulation or of an Evohome response.

## SPI initialization diagnostics

The fixed SPI clock is 4 MHz, matching the hardware reference and remaining below
CC1101 Table 22's 6.5 MHz continuous-burst limit. Initialization reports the device
configuration and queries the actual frequency on ESP-IDF 5.1 or later. Older
versions explicitly report that the query API is unavailable. `CC1101SpiLegacyTest`
compiles and runs the same SPI tests with the pre-5.1 API surface.

PATABLE configuration captures the complete 9-byte write TX/RX buffers, then
three consecutive rounds of `BE 00`, `FE 00 00 00 00 00 00 00 00`, `BE 00`.
Every call is a separate hardware-CS transaction. DEBUG output is emitted after
capture, including raw status bytes. Write RX bytes are status, not a data echo.
All reads must match the expected table; a data mismatch is latched only after
all samples have been captured. A transport error stops capture immediately and
marks its RX data unavailable. No retry rewrites the table.

Tests enforce mode 0, 4 MHz, unchanged timing fields, dummy-byte contents and
transaction lengths. They cover single/burst disagreement, corruption of the
first or last table entry, failures at each diagnostic read, and a failed actual
frequency query. These tests do not model electrical timing or prove that the
physical board no longer reads 0xA0; that requires a new serial startup log.

## Message builder regression

`MessageBuilderTest` compares seven real `RamsesPoller::build_poll_message()`
queries with the RQ parser path, including complete UART/FIFO output and the
independent 59-byte hardware vector. It was first run against the original
builder and failed on the first query's binary header (RP instead of RQ).

Builder-only checks cover RQ/I/W/RP, all four supported address layouts, both
optional parameters, both opcode setters, pointer/span/vector/list/byte/packed
payload APIs, empty payload, appended bindings, and reversed construction order.
Expected type bits come from fixed protocol layout. Parser tests additionally
check literal RQ/I/W/RP headers, checksums and complete UART/FIFO vectors.
Presence bits for opcode/length belong to `rx_fields`; the same low bits in
`fields` encode type.

## HGI80 parser consistency and binary round trips

`MessageBuilderTest` also compares builder/parser results for all four message
types, four address layouts, optional param0, RSSI and payload lengths 0/3/64
(96 cases). A further matrix includes both optional binary parameters (192 cases).
FIFO bits are unpacked by a small test UART reader and fed to the unchanged
production `RamsesFrameHandler` decoder. No radio or UART driver is activated.
`native_ramses_frame.cpp` adapts only MinGW's timeval/time_t timestamp mismatch;
`cc1101_stubs/driver/uart.h` supplies the hardware-facing API declarations.

The expanded test was run before the parser fix and failed on the I type's
`fields` value. Tests preserve the E1 seven-query regression and the independent
59-byte reference vector. Real RQ, RP, 1F09 and 2309 examples are also round-tripped.

Text round trips use the existing canonical HGI80 formatting (RSSI marker and
padded one-character verbs). The existing text format has no param1 field;
param1 is covered by binary round trips rather than silently discarded in a
text-equivalence assertion. Timestamp and measured RSSI are host metadata and
are not expected to survive RF serialization. W examples run only natively.

## Climate current temperature capability

`DevicesClimateTest` verifies the declared current-temperature feature as well as
real four-zone 30C9 data, individual RP routing, publication counts, initial NAN,
7FFF/7EFF sentinel handling, zero/negative measurements, HR92 address filtering,
2309 setpoints and 2E04 mode. The capability assertion was run against the original
implementation and failed before the one-line traits fix. The climate stub models
feature flags and counts publish_state calls; this is not a test of ESPHome API
serialization, transport, or Home Assistant rendering.

The production API is verified against ESPHome 2026.11.1:
- [ClimateTraits::add_feature_flags](https://raw.githubusercontent.com/esphome/esphome/2026.11.1/esphome/components/climate/climate_traits.h)
- [API current-temperature feature gate](https://raw.githubusercontent.com/esphome/esphome/2026.11.1/esphome/components/api/api_connection.cpp)

The project documentation does not promise a pre-feature-flags ESPHome version;
CI installs current ESPHome without a legacy version matrix. This fix uses the
modern feature-flags API directly. Releases predating that API require the older
set_supports_current_temperature setter and are not covered by this compatibility
claim. ESP-IDF 5.5.6 does not affect the traits API; no radio code is changed.

Poller observation (documented only): a 30C9 aggregate updates controller liveness
but does not reschedule individual temperature queries based on per-zone data
freshness. A 000C role-04 binding can mark a zone as having a sensor and remove its
30C9 and 000C tasks. Neither that policy nor HR92 mapping or temperature aging is
changed by the climate-capability fix.
