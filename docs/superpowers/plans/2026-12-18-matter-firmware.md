# Matter-Firmware TyNet RS485 Bridge - Implementation Plan

> Details changed during implementation. Where this plan and the code differ, the code is right.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** ESP-IDF/esp-matter firmware for the TyNet ESP32-S3 board: Hörmann series-4 drive (HCP over Modbus RTU) as Matter Window Covering + On/Off Light, signed HTTP OTA with rollback, testable without the motor.

**Architecture:** All protocol and decision logic lives in a hardware-free C++17 component `components/core` (ported `hoermann.cpp`, Matter mapping, OTA health gate) and is unit-tested on the Mac. A host binary wraps the core behind a line protocol so a Python drive simulator can test it end-to-end without an ESP; the same line protocol is exposed as console command `hcp` in a sim firmware build, so the simulator also drives the real board over USB. `main/` holds only the ESP glue (UART, esp-matter endpoints, OTA HTTP endpoint, factory reset).

**Tech Stack:** ESP-IDF (version required by the chosen esp-matter release), esp-matter (prefer `espressif/esp_matter` from the component registry), C++17, Python 3 + pyserial (via `uv run --with pyserial`), plain `make` + clang for host tests.

**Spec:** `docs/superpowers/specs/2026-12-18-matter-firmware.md`

## Global Constraints

- Target `esp32s3`; partition layout must fit **4 MB** flash: nvs, otadata, phy_init, `ota_0` and `ota_1` at **0x1E0000** each, no factory app. App larger than a slot = build error.
- RS485: **TX GPIO17, RX GPIO18, 57600 baud, 8E1**, no DE pin (board switches direction). Modbus slave id **2**; address **0** = broadcast (process, never reply).
- HCP registers/values exactly as in `hoermann.cpp` of 14yannick/esphome-hcpbridge (MIT, keep copyright notice in `components/core/NOTICE`): commands 0x9C41, status broadcast 0x9D31 (9 regs), read block 0x9CB9; key press start → end after **100 ms**; `setPosition` ≤ **5** → close, ≥ **95** → open.
- Hörmann position 0.0 = closed, 1.0 = open (register byte / 200). Matter lift percent100ths 0 = open, 10000 = closed.
- Matter: endpoint 1 Window Covering (Lift + PositionAwareLift), endpoint 2 On/Off Light. Test VID **0xFFF1**, PID **0x8000**, esp-matter test DAC.
- Setup passcode/discriminator **never** the public defaults (20202021/3840): generated into gitignored `secrets/chip_project_config.h`.
- OTA: `POST /ota` on port 80, image must be signed with `secrets/ota_signing_key.pem` (IDF signed-apps-without-secure-boot); rollback if WLAN, Matter or bus not all up within **300 s**.
- Factory reset: BOOT button (**GPIO0**) held **10 s**.
- Toolchains live in `/Library/Repos/esp` (excluded from the endpoint scanner); scratch in `/Library/Repos/temp`. Disk has ~22 GB free: shallow clones only.

## Review Focus

1. **Uncommissioned board, public passcode:** anyone in BLE range could pair and open the garage → Task 4 `static_assert` breaks the build on the public default.
2. **Stale command after bus outage:** a command queued while the drive is silent must not fire minutes later → Task 1 test `command_expires_after_2s`.
3. **Stop right after open:** a second command while the first is still being "pressed" must not be dropped silently → Task 1 test `command_queued_behind_running_press`.
4. **Feedback loops:** device-side attribute updates (light state, target from remote) must not trigger new drive commands → Task 2 test `reporter_emits_only_changes` + suppress flag in Task 6.
5. **Broken or competing OTA uploads:** truncated, oversized, unsigned or parallel uploads leave the running firmware untouched → Task 7 handler rules + manual check.

---

### Task 1: HCP core (port of hoermann.cpp)

**Files:**
- Create: `components/core/include/core/hoermann.h`, `components/core/src/hoermann.cpp`, `components/core/NOTICE`, `components/core/CMakeLists.txt` (`idf_component_register(SRCS src/*.cpp INCLUDE_DIRS include)`; list files explicitly)
- Create: `Makefile` (target `test`: `c++ -std=c++17 -Wall -Wextra -Werror -Icomponents/core/include components/core/src/*.cpp test/host/test_core.cpp -o build-host/test_core && build-host/test_core`)
- Test: `test/host/test_core.cpp` (own `CHECK(cond)` macro, prints failures, non-zero exit)
- Modify: `.gitignore` (+ `build-host/`, `build-sim/`, `secrets/`)

**Interfaces:**
- Produces (namespace `hcp`):
  - `uint16_t crc16(const uint8_t* data, size_t len);` Modbus CRC (init 0xFFFF, poly 0xA001), appended low byte first.
  - `enum class DoorState { Open, Opening, Closed, Closing, HalfOpen, MoveVenting, Vent, MoveHalf, Stopped };`
  - `struct Status { float currentPosition = 0; float targetPosition = 0; DoorState state = DoorState::Closed; bool lightOn = false; bool valid = false; uint32_t lastFrameMs = 0; };`
  - `class Engine { public: std::vector<uint8_t> handleFrame(const uint8_t* frame, size_t len, uint32_t nowMs); void open(uint32_t nowMs); void close(uint32_t nowMs); void stop(uint32_t nowMs); void setPosition(int percentOpen, uint32_t nowMs); void setLight(bool on, uint32_t nowMs); const Status& status() const; };` Not thread-safe; callers lock.

Port rules (deviations from the original, all deliberate):
- No Arduino, no ModbusRTU lib: `handleFrame` checks CRC (bad → ignore, empty result), address (2 → reply, 0 → process silently, other → ignore), then implements FC 0x10 (write multiple, reply = echo of addr/fc/start/qty + CRC) and FC 0x17 (read/write multiple) with the original order: set read block per request type (command poll 2w/8r, empty poll 2w/2r, bus scan 3w/5r), then apply the write to 0x9C41 (`r0 |= val & 0xFF00`, `r1 |= (val & 0x00FF) << 8`), then answer `addr, 0x17, byteCount, regs…, crc`. Unknown FC → ignore.
- Register change handlers compare with the previously stored register value like the original (`onDoorPositonChanged`, `onCurrentStateChanged` incl. the `0x00`/`0x61` → Vent case, `onRegSevenChanged` for light; relay is dropped).
- Command slot: one running press + one queued command. A new command while nothing is sent replaces the pending one (latest wins); while a press is running it becomes the queued one (latest wins). A command not fetched by a command poll within **2000 ms** of being set is discarded.
- `stop` only when moving (as original); `setLight(on)` only when `on != lightOn`; `setPosition` as original, plus no command when the target equals the current position (rounded percent).

- [ ] **Step 1: Write failing tests** in `test/host/test_core.cpp` (helper `frame(std::vector<uint8_t>)` appends `crc16`; helper `regs(response)` decodes FC 0x17 reply registers):
  - `crc_known_vector`: `crc16({01 03 00 00 00 0A})` → bytes `CD C5`.
  - `bad_crc_ignored`, `other_address_ignored` → empty response.
  - `bus_scan_reply`: write `[0x1234,0,0]` → regs `[0x1200, 0x3405, 0x0430, 0x10FF, 0xA845]`.
  - `empty_poll_reply`: write `[0x0500, 0x0000]` → regs `[0x0504, 0x0000]`.
  - `broadcast_updates_status_no_reply`: addr 0, FC 0x10, 0x9D31, regs[1]=`0xC864`, regs[2]=`0x0100`, regs[6]=`0x0010` → empty reply, `currentPosition==0.5f`, `targetPosition==1.0f`, `state==Opening`, `lightOn`, `valid`.
  - `addressed_fc10_echo`: addr 2 → reply `02 10 9D 31 00 09` + crc.
  - `open_press_sequence`: `open(0)`; poll t=0 → r2=`0x0210`, r3=0; poll t=50 → r2=0; poll t=150 → r2=`0x0110`; poll t=200 → r2=0.
  - `light_toggle_values`: `setLight(true,0)` → r2=`0x0100`, r3=`0x0200`; `setLight(false,0)` with light already off → no command.
  - `command_expires_after_2s`: `open(0)`, first poll at t=3000 → r2=0.
  - `command_queued_behind_running_press`: state Opening via broadcast; `open(0)`, poll t=0, `stop(20)`, poll t=150 → `0x0110`, poll t=160 → `0x0240`.
  - `latest_pending_wins`: `close(0)`, `open(10)`, poll t=20 → `0x0210`.
  - `position_stop_on_reach`: broadcast pos 0.30 Opening; `setPosition(50,0)`; broadcast pos 0.50 Opening → next command poll r2=`0x0240`.
  - `position_limits`: `setPosition(4)` → close (`0x0220`); `setPosition(96)` → open (`0x0210`).
  - `state_decode`: high byte `0x20/0x40/0x02/0x00` → Open/Closed/Closing/Stopped; `0x0061` → Vent.
- [ ] **Step 2:** `make test` → FAIL (does not compile / missing symbols).
- [ ] **Step 3:** Implement `hoermann.h/.cpp` per the interface and port rules; `NOTICE` with the MIT text of esphome-hcpbridge (copyright Jochen Scheib) and the Gifford47 credit line.
- [ ] **Step 4:** `make test` → all PASS.
- [ ] **Step 5:** Commit `feat(core): HCP engine ported from esphome-hcpbridge`.

### Task 2: Matter mapping, reporter and OTA health gate

**Files:**
- Create: `components/core/include/core/door_mapping.h`, `components/core/src/door_mapping.cpp`, `components/core/include/core/health_gate.h`, `components/core/src/health_gate.cpp`
- Modify: `components/core/CMakeLists.txt`, `test/host/test_core.cpp`

**Interfaces:**
- Consumes: `hcp::Status`, `hcp::DoorState`.
- Produces (namespace `door`):
  - `uint16_t toMatter100ths(float hoermannPos);` rounded, clamped 0..10000.
  - `enum class Action { None, Open, Close, Stop, GoTo }; struct Decision { Action action; int percentOpen; };`
  - `Decision onTargetChanged(uint16_t target100ths);` 0 → Open, 10000 → Close, else GoTo with `percentOpen = 100 - round(target/100)`.
  - `uint8_t operationalStatus(const hcp::Status& s);` Opening → `0x05`, Closing → `0x0A`; MoveVenting/MoveHalf → `0x05` if `targetPosition > currentPosition` else `0x0A`; else `0`.
  - `struct Reported { int32_t current100ths = -1; int32_t target100ths = -1; int16_t opStatus = -1; int8_t light = -1; };`
  - `struct Updates { std::optional<uint16_t> current, target; std::optional<uint8_t> opStatus; std::optional<bool> light; bool any() const; };`
  - `Updates diff(const hcp::Status& s, Reported& last);` returns only fields whose value differs from `last`, and updates `last`.
- Produces (namespace `ota`): `enum class Verdict { Wait, MarkValid, Rollback }; Verdict evaluate(bool wifiUp, bool matterUp, bool busUp, uint32_t elapsedMs, uint32_t limitMs = 300000);`

- [ ] **Step 1: Failing tests:** `to_matter_100ths` (1.0→0, 0.0→10000, 0.5→5000); `target_decisions` (0→Open, 10000→Close, 2500→GoTo 75); `op_status` (Opening→0x05, Closing→0x0A, Open→0, MoveHalf with target 0.5 from current 1.0→0x0A); `reporter_emits_only_changes` (first diff emits all four; same status again → `!any()`; only light flipped → only `light` set); `health_gate` (all up at 10 s → MarkValid; bus down at 299 s → Wait; bus down at 300 s → Rollback).
- [ ] **Step 2:** `make test` → FAIL.
- [ ] **Step 3:** Implement.
- [ ] **Step 4:** `make test` → PASS.
- [ ] **Step 5:** Commit `feat(core): Matter mapping and OTA health gate`.

### Task 3: Host bridge + drive simulator (end-to-end without ESP)

**Files:**
- Create: `test/host/hcp_host.cpp`, `tools/hoermann_sim.py`, `tools/test_sim_e2e.py`
- Modify: `Makefile` (targets `host` → `build-host/hcp_host`, `e2e` → `python3 tools/test_sim_e2e.py build-host/hcp_host`)

**Interfaces:**
- Line protocol (stdin → device, stdout ← device), identical on host binary and sim firmware:
  - `hcp <hex>` → device prints `HCP> <hex>` (reply) or `HCP> -` (no reply). Every other output line is log.
  - Host binary only: `cmd open|close|stop|pos <n>|light on|light off` → `OK`; `state` → `STATE pos=<0..100> target=<0..100> state=<Name> light=<0|1> valid=<0|1>`.
- `tools/hoermann_sim.py`: class `Drive` (position 0..200, travel time `--travel 15` s, state codes per Task 1, light) and class `Master` that loops: bus scan once, then every 50 ms alternately status broadcast (addr 0, FC 0x10) and command poll (addr 2, FC 0x17 with incrementing counter). Decodes r2/r3 start values: `0x0210` open, `0x0220` close, `0x0240` stop if moving else impulse (open/close toggle), `0x0100`+`0x0200` light toggle; ignores end values. Own CRC implementation (do not import the C++ one). Transports: `--host <path>` (subprocess pipes) or `--serial <port>` (pyserial, lazy import). Interactive stdin: `remote open|close|stop`, `light`, `quiet <s>` (bus silent), `q`. Prints state changes.

- [ ] **Step 1: Failing e2e test** `tools/test_sim_e2e.py` with `--travel 2`: (a) `cmd open` → drive reaches 200 within 4 s and host `state` shows `Open`; (b) `cmd pos 50` from closed → drive stops with position 90..110; (c) `cmd light on` → drive light on, host `light=1`; (d) sim `remote open` → host shows `Opening` within 1 s; (e) `quiet 3` + `cmd open` during silence → after resume drive does not move.
- [ ] **Step 2:** `make host e2e` → FAIL.
- [ ] **Step 3:** Implement `hcp_host.cpp` (uses steady clock ms), simulator.
- [ ] **Step 4:** `make test host e2e` → PASS.
- [ ] **Step 5:** Commit `feat(sim): drive simulator and host bridge`.

### Task 4: Toolchain, ESP project skeleton, secrets

**Files:**
- Create: `CMakeLists.txt`, `main/CMakeLists.txt`, `main/idf_component.yml` (esp_matter dependency), `main/app_main.cpp` (esp-matter node with endpoint 1 Window Covering Lift+PA_LF and endpoint 2 On/Off Light, no logic yet), `partitions.csv`, `sdkconfig.defaults`, `tools/gen_secrets.sh`
- Modify: `Makefile` (`fw` → normal build in `build/`, `fw-sim` → `build-sim/` with `sdkconfig.defaults.sim`, via `SDKCONFIG_DEFAULTS="sdkconfig.defaults[;sdkconfig.defaults.sim]"` and a separate `SDKCONFIG` per build dir; both fail with a clear message if `secrets/` is missing), `README.md` (setup, build, first flash over USB with BOOT held)

Decisions:
- Toolchain is installed: ESP-IDF v6.0.2 in `/Library/Repos/esp`, `espressif/esp_matter` 1.6.1~1 from the component registry (pin exactly). Record both in README with the activation lines.
- `sdkconfig.defaults`: target esp32s3, 4 MB flash, custom `partitions.csv`, size optimisation, NimBLE for commissioning, console on USB-Serial-JTAG with esp-matter console enabled, `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`, signed apps without secure boot + `CONFIG_SECURE_BOOT_SIGNING_KEY="secrets/ota_signing_key.pem"`. Verify each Kconfig name against the installed IDF/esp-matter; if S3 offers no signed-apps-without-secure-boot option, stop and report (fallback would be an own signature check in the app).
- `gen_secrets.sh`: refuses to overwrite; writes `secrets/ota_signing_key.pem` (`espsecure.py generate_signing_key --version 2 --scheme rsa3072`) and `secrets/chip_project_config.h` (referenced by `CONFIG_CHIP_PROJECT_CONFIG`) defining `CHIP_DEVICE_CONFIG_USE_TEST_SETUP_PIN_CODE` (random 1..99999998, not one of the invalid codes in the Matter spec, not 20202021) and `CHIP_DEVICE_CONFIG_USE_TEST_SETUP_DISCRIMINATOR` (random 0..4095, not 3840). Prints a warning to back up `secrets/`. `main/app_main.cpp` has `static_assert`s that neither value is the public default, so a build without the secrets header cannot succeed.
- At boot the serial log prints the QR payload and the manual pairing code.

- [ ] **Step 1:** Activate the toolchain, verify `idf.py --version`.
- [ ] **Step 2:** Create files, `tools/gen_secrets.sh`, `make fw` → build succeeds, app fits slot, `espsecure.py verify_signature --version 2 --keyfile secrets/ota_signing_key.pem build/hoermann-matter.bin` OK, same with a throwaway key in `/Library/Repos/temp` → fails.
- [ ] **Step 3:** Temporarily set the passcode in the secrets header to 20202021 → `make fw` fails on the static_assert; revert and rebuild.
- [ ] **Step 4:** Commit `feat(fw): esp-matter skeleton, partitions, signing`.

### Task 5: HCP transport on the ESP

**Files:**
- Create: `main/hcp_transport.h`, `main/hcp_transport.cpp`, `main/Kconfig.projbuild` (`HCP_TRANSPORT_CONSOLE` bool, default n), `sdkconfig.defaults.sim` (`CONFIG_HCP_TRANSPORT_CONSOLE=y`)
- Modify: `main/app_main.cpp`, `main/CMakeLists.txt`, `README.md` (sim usage: `uv run --with pyserial tools/hoermann_sim.py --serial /dev/cu.usbmodem…`)

**Interfaces:**
- Produces: `template <class F> auto with_hcp(F f)` (locks, samples the clock under the lock, returns `f(engine, nowMs)`) and `void hcp_transport_start();`.
- UART variant: UART1 on GPIO17/18, 57600 8E1, `uart_set_rx_timeout` ~3 symbols, task pinned to core 1 at `configMAX_PRIORITIES - 1`; accumulate bytes from `UART_DATA` events until `timeout_flag`, then `handleFrame` under the mutex and write the reply immediately.
- Console variant: register esp_console command `hcp <hex>` on the esp-matter console; reply printed with `printf("HCP> …\n")`.

- [ ] **Step 1:** Implement both variants.
- [ ] **Step 2:** `make fw fw-sim` → both build, `make test e2e` still PASS.
- [ ] **Step 3:** Commit `feat(fw): HCP transport over RS485 and console`.

### Task 6: Matter glue

**Files:**
- Modify: `components/core/src/hoermann.cpp`, `components/core/include/core/hoermann.h`, `test/host/test_core.cpp` (engine adjustments below)
- Create: `main/matter_door.h`, `main/matter_door.cpp`
- Modify: `main/app_main.cpp`, `main/CMakeLists.txt`

**Interfaces:**
- Consumes: `with_hcp`, `door::*`.
- Produces: `void matter_door_init(uint16_t coverEndpoint, uint16_t lightEndpoint);` and `esp_err_t matter_door_on_attribute(…)` called from the esp-matter attribute callback.
- Commands: implement `chip::app::Clusters::WindowCovering::Delegate` (`HandleMovement` reads `TargetPositionLiftPercent100ths`, calls `door::noteControllerTarget`, then `engine.setPosition(door::percentOpen(target), now)`; `HandleStopMotion` → `stop`), set via `WindowCovering::SetDefaultDelegate`. Light: OnOff PRE_UPDATE → `setLight`. Verify these names in the installed SDK.
- Reporting: periodic task every 100 ms takes a snapshot of `status()` and the clock via `with_hcp`, runs `door::diff(status, reported, now)` (emits nothing until the status is valid; Matter position attributes start null), and applies updates (`CurrentPositionLiftPercent100ths` with deferred NVS persistence so a moving door doesn't wear the flash, `TargetPositionLiftPercent100ths`, `OperationalStatus`, OnOff) with `esp_matter::attribute::update` under the CHIP stack lock. While applying, a `suppressing` flag makes the delegate and the light callback ignore the resulting calls.

Engine adjustments (TDD in `test_core.cpp`, needed so Matter shows the truth):
- `goto_target_reported`: while an intermediate target is active, `status().targetPosition` is that target, not the drive's end stop.
- `goto_cleared_by_foreign_stop`: door moving in the target's direction, then a broadcast with a non-moving state (wall button) → target cleared; a later movement past it sends no stop. A stop while moving *against* the target's direction (reversal) keeps it.
- `light_no_double_toggle`: `setLight(true)` twice before the drive reports the lamp → exactly one toggle; `setLight(true)` then `setLight(false)` before the poll → no toggle. If the drive never confirms, a new `setLight` works again after the 2000 ms TTL.

- [ ] **Step 1:** Engine adjustments with tests, commit `fix(core): report real target, no double light toggle`.
- [ ] **Step 2:** Implement the glue.
- [ ] **Step 3:** `make fw fw-sim` → build OK, `make test e2e` PASS.
- [ ] **Step 4:** Commit `feat(fw): window covering and light over Matter`.

### Task 7: OTA upload, rollback, factory reset

**Files:**
- Create: `main/ota.h`, `main/ota.cpp`, `tools/ota_push.sh` (`curl --fail --data-binary @"${2:-build/hoermann-matter.bin}" "http://$1/ota"`)
- Modify: `main/app_main.cpp`, `main/CMakeLists.txt`, `README.md` (OTA, rollback, factory reset, back up `secrets/`, Go-controller pairing: WLAN via `matter esp wifi connect` or ecosystem pairing first)

**Interfaces:**
- Consumes: `ota::evaluate`, `with_hcp` (bus up = `valid && now - lastFrameMs < 10000`), esp-matter event callback (WLAN IP up, server ready).
- Produces: `void ota_start(); void ota_note_wifi(bool up); void ota_note_matter(bool up);`
- HTTP handler `POST /ota`: busy flag → 409; door moving (`hcp::isMoving`) → 409, because flash erases stall the bus replies; `esp_ota_begin` with `OTA_WITH_SEQUENTIAL_WRITES` so each stall is one sector; `Content-Length` missing or > slot size → 413; stream with `esp_ota_begin/write/end`; any error or short read → `esp_ota_abort`, 400; `esp_ota_end`/`esp_ota_set_boot_partition` failure (bad signature) → 400; success → 200, then reboot after 500 ms, but only once the door stands (a reboot would lose a partial target and the door would run to the end stop). If the door starts moving during the upload → abort, 409. A rejected image never changes the boot partition. HCP task keeps priority over the HTTP task.
- Rollback: the check starts before Matter, so a hang in start-up also rolls back. Healthy also requires that the OTA HTTP server itself runs (otherwise the board could never be updated again). If running image state is `ESP_OTA_IMG_PENDING_VERIFY`, a 1 s timer calls `ota::evaluate` and then `esp_ota_mark_app_valid_cancel_rollback()` or `esp_ota_mark_app_invalid_rollback_and_reboot()`.
- Factory reset: poll GPIO0 every 100 ms; held 10 s → `esp_matter::factory_reset()`.

- [ ] **Step 1:** Implement.
- [ ] **Step 2:** `make fw fw-sim` → build OK; `make test e2e` PASS.
- [ ] **Step 3:** Commit `feat(fw): signed HTTP OTA with rollback and factory reset`.

## Manual checks on the board (Testschleife, board on USB, not on the motor)

Flash `fw-sim`, run simulator over USB serial: pairing with Go controller (WLAN via console), Google/Apple pairing over BLE, door open/close/stop/position, light, remote press, OTA with signed / unsigned / foreign-signed image, rollback (image whose bus never comes up: run without simulator), factory reset.
