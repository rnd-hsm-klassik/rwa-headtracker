# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

The version is `FW_VERSION` in `rwaht/rwaht.ino`, printed on serial at boot and
bumped together with this file. History before 0.1.0 (the original "rwaht_new"
firmware for the H.E.I. Guide projects) predates this changelog.

## [Unreleased]

## [0.3.0] - 2026-08-29

### Added

- Binary heading characteristic `713D0005` (notify-only): the 16-byte packed
  frame from rtk-rover >= 0.46.0: `seq`, `t_dev_ms`, Q14 quaternion
  (ARVR-stabilized rotation vector), linear acceleration z in cm/s^2, at the
  100 Hz sensor rate (measured 100.2 Hz, `t_dev_ms` deltas 10 ms +- 1). Raw
  quaternion on the wire; consumers do the canonical quat->azimuth/elevation
  math and derive rotation speed from `t_dev_ms` deltas instead of an assumed
  sample interval.

- **Per-connection path selection via CCCD**: subscribing to `713D0005` silences
  the ASCII path entirely (no Euler math, no `snprintf`, no notify); otherwise
  the legacy ASCII path on `713D0002` runs unchanged (~66 Hz measured at a 15 ms
  connection interval), so pre-0.3.0 clients need no changes. Subscriptions are
  reset on disconnect (the Bluedroid wrapper does not clear CCCD values itself,
  so the next client would otherwise inherit the previous client's format
  choice).

- `tools/ble-test.py`: BLE acceptance test covering both paths' rates
  and frame integrity, the subscription-based selection, and the CCCD reset
  across a reconnect. Verified against a flashed unit: PASS.

### Changed

- The unused `dataFormat` enum scaffolding in `loop()` is replaced by the
  subscription-based dispatch.

## [0.2.1] - 2026-08-28

### Fixed

- The advertisement now carries the tracker service UUID (`713D0000-...`), with
  the device name in the scan response. In recent versions of RWA Player scans
  filtered on that UUID (needed for backgrounded discovery) and therefore could
  not discover an RWAHT headset assemlby; only unfiltered scanners (RWA Creator)
  found it. Same advertising pattern as the rtk-rover firmware.

## [0.2.0] - 2026-08-04

### Added

- `DIAGNOSTICS` flag (default on): 5 s serial heartbeat with sensor reports
  since the last beat, reset count and connection state, for diagnosing stream
  cutoffs (see section "Fixed" below).
- **Unit-aware flash tooling** (ported from RTK Rover): `tools/known-boards.txt`
  registers each assembly's USB serial with its BLE device name;
  `tools/find-board.sh` resolves the attached unit (unknown / unplugged /
  ambiguous are three distinct errors); `tools/flash.sh` builds into a
  per-unit `build/<name>/` dir with the unit's name injected as `DEVICE_NAME`
  and uploads. The sketch falls back to `rwaht00` so plain IDE builds are
  recognizable in a BLE scan.
- `rwaht/sketch.yaml` pins the board FQBN and 115200 upload speed for
  arduino-cli and the Arduino IDE (2.2+) alike.

### Fixed

- **BNO080 reset self-healing**: a spontaneous sensor reset wipes its report
  configuration and silently stops the data stream (BLE stays healthy).
  `hasReset()` is now checked every loop pass; on reset the reports are
  re-enabled and a serial message is printed.

## [0.1.0] - 2026-08-03

### Added

- `FW_VERSION` constant in the sketch, printed on serial at boot.
- **README** documenting hardware, build/flash (incl. the 115200-baud upload
  workaround for flaky boards), the BLE interface and wire format, the latency
  design, and the repository layout.
- **Status LED** on the Huzzah32's onboard red LED (GPIO 13): off = connected
  and battery OK, 1 s blink = waiting for a BLE connection, 100 ms blink = low
  battery (takes priority). Non-blocking state machine; the old code never lit
  anything (missing `pinMode`, and `LED_PIN` pointed at GPIO 4 where no LED
  is).
- **Low-battery detection**: pack voltage sampled every 10 s on `A13`
  (ADC1, never contends with the radio) with 3.30 V trip / 3.40 V clear
  hysteresis so the LED cannot flicker between modes.
- `DEBUGGING` flag: hot-path serial output (payload, quaternion accuracy) is
  now opt-in, off by default.

### Changed

- **Latency optimisations** on the sensor→BLE hot path (rationale for each in
  `rwaht/optimisations.md`):
  - Serial printing removed from the send path (~80 blocking UART chars per
    sample cost 7–9 ms each).
  - ARVR-stabilized rotation vector at 100 Hz instead of the plain rotation
    vector at 50 Hz; linear accelerometer to 100 Hz (parity with RTK Rover).
  - Loop poll delay reduced from 10 ms to 1 ms (was up to 10 ms of sampling
    jitter per report).
  - Advertising now requests a 7.5–45 ms connection interval (iOS grants
    ~15 ms instead of its ~30 ms default); notifies paced to one per 12 ms so
    stale samples never queue in the BT stack.
  - Payload built with `snprintf` into a stack buffer instead of five
    per-sample `String` heap allocations; wire format unchanged.
- `utility/` (vendored imumaths) moved into the sketch folder so the Arduino
  IDE finds it without installation.

### Fixed

- **Compiles on Arduino ESP32 core 3.x**: `BLECharacteristic::getValue()`
  returns Arduino `String` since core 3.0; the sketch no longer assigns it to
  `std::string`. Core 2.x is no longer supported.
- **BLE reconnect**: advertising is resumed in `onDisconnect`. Previously it
  was only started once in `setup()`, so after the first disconnect the device
  was invisible until a power cycle.

### Removed

- Dead `onConnect`/`onDisconnect` methods on `MyCharacteristicCallbacks`
  (`BLECharacteristicCallbacks` has no such hooks; they never ran).
