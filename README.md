# RWA Headtracker (RWAHT)

Firmware for a Bluetooth Low Energy headtracker built from an ESP32 and a BNO080
IMU. It streams heading (yaw), pitch and vertical acceleration to the
[RWA Player](https://github.com/rnd-hsm-klassik/rwa-client) app over a BLE notify
characteristic, tuned for ultra-low-latency head tracking for tight binaural
audio rendering.

This is the IMU-only sibling of
[RTK Rover]([../RTKRover_mod](https://github.com/rnd-hsm-klassik/rtk-rover)), which
combines the same headtracking pipeline with RTK GNSS positioning. RWAHT has no
GPS, no WiFi and no FreeRTOS tasks, a single polling loop is the whole firmware.

## Hardware

- Adafruit HUZZAH32 Feather (ESP32-D0WDQ6)
- SparkFun BNO080 breakout, connected via I2C (400 kHz)
- LiPo battery on the Feather's JST connector

Battery voltage is measured on `A13` (GPIO 35), which halves the pack voltage
through the Feather's onboard 2:1 divider. `A13` is on ADC1, so the reading
never contends with the radio.

The onboard red LED (GPIO 13) shows status:

- off = connected, battery OK
- 1 s blinking = waiting for a BLE connection
- 100 ms blinking = low battery (trips below 3.3 V, clears above 3.4 V;
  wins over the connection blink)

## Building and flashing

Dependencies:

- [Arduino ESP32 core](https://github.com/espressif/arduino-esp32) 3.x
  (tested with 3.3.11; 2.x needs the pre-3.0 `std::string` BLE API and no
  longer matches this code)
- [SparkFun BNO080 Arduino Library](https://github.com/sparkfun/SparkFun_BNO080_Arduino_Library)

Quaternion to Euler math is vendored in [rwaht/utility/](rwaht/utility/)
([Adafruit BNO055 `imumaths`](https://github.com/eliwoods/arduino/tree/master/libraries/Adafruit_BNO055_t3/utility)),
no install needed.

The usual way to flash is via the unit-aware script (see
[Managing units](#managing-units)):

```bash
tools/flash.sh
```

It discovers the attached unit, bakes the unit's BLE device name into the
build, and uploads. Board FQBN and upload speed come from
[rwaht/sketch.yaml](rwaht/sketch.yaml), which arduino-cli and the Arduino IDE
(2.2+) both read. `arduino-cli` is looked up on `PATH` first, falling back to
the copy bundled with the Arduino IDE.

Building in the Arduino IDE also works (open
[rwaht/rwaht.ino](rwaht/rwaht.ino) and upload), but such builds advertise the
fallback name `rwaht00` since no unit name is injected.

The upload speed is pinned to 115200: the default 921600 baud is flaky with
these boards ("Unable to verify flash chip connection" while chip detection
succeeds). Uploads also want a short USB cable plugged directly into the
computer.

### Manual procedures

```bash
alias arduino-cli='/Applications/Arduino\ IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli'
BOARD_ID="01643F64"
DEVICE_NAME="rwaht51"

# build and upload
arduino-cli compile --fqbn esp32:esp32:featheresp32:UploadSpeed=115200 rwaht \
    --build-property "compiler.cpp.extra_flags=-DDEVICE_NAME=\"$DEVICE_NAME\"" \
    --upload -p /dev/cu.usbserial-$BOARD_ID

# only upload
arduino-cli upload rwaht -p /dev/cu.usbserial-$BOARD_ID -b esp32:esp32:featheresp32:UploadSpeed=115200
```

**Warning:** upload-only flashes whatever binary the *last* compile left in the
default build cache, including that build's `DEVICE_NAME`. Fine for re-flashing
the same unit; when switching units, recompile, or use `tools/flash.sh` (using
per unit build-folders).

## Managing units

Every physical assembly gets a line in
[tools/known-boards.txt](tools/known-boards.txt) mapping its USB-serial number
(the `/dev/cu.usbserial-<SERIAL>` suffix) to its BLE device name:

```txt
01643F64 rwaht51
```

`tools/flash.sh` resolves the attached unit against this list (via
`tools/find-board.sh`) and injects the name as `DEVICE_NAME`. No sketch edit
when switching units, and flashing an unknown board is a clear error instead
of a mystery device advertising the wrong name. With several units attached,
pick one with `tools/flash.sh <serial-or-name>`. Each unit builds into its own
`build/<name>/` directory (gitignored), so switching units never reuses a
cached binary carrying the wrong name.

## BLE interface

|                         |                                                                                            |
| ----------------------- | ------------------------------------------------------------------------------------------ |
| Device name             | per unit, from [tools/known-boards.txt](tools/known-boards.txt) (`rwaht00` = IDE build)    |
| Service UUID            | `713D0000-503E-4C75-BA94-3148F18D941E`                                                     |
| ASCII heading (legacy)  | `713D0002-503E-4C75-BA94-3148F18D941E` (read / write / notify / indicate, CCCD descriptor) |
| Binary heading (0.3.0+) | `713D0005-503E-4C75-BA94-3148F18D941E` (notify only, CCCD descriptor)                      |

Both characteristics carry the same head tracking, in two formats. One path is
active per connection, selected by the client's notify subscription (CCCD).
Subscribing to the binary characteristic silences the ASCII path; with only the
ASCII subscription (or none at all) the legacy path runs, so pre-0.3.0 clients
work unchanged. The switchover takes one connection-event round-trip.
Subscriptions reset on disconnect.

### Binary heading frame (`713D0005`, firmware >= 0.3.0)

Identical wire contract to rtk-rover >= 0.46.0 (PROJECT-PLAN.md §5.5 in the
rtk-rover repo). One notification = one frame = 16 bytes, little-endian, packed
(fits the 20-byte default-MTU notify payload; no reassembly):

| Offset | Field       | Type    | Meaning                                                            |
| ------ | ----------- | ------- | ------------------------------------------------------------------ |
| 0      | `seq`       | u16     | frame counter; starts at 1 each boot, wraps at 65535; gaps = drops |
| 2      | `t_dev_ms`  | u32     | device `millis()` when the frame was built                         |
| 6      | `qi`        | i16 Q14 | $Q_x \cdot 16384$                                                  |
| 8      | `qj`        | i16 Q14 | $Q_y \cdot 16384$                                                  |
| 10     | `qk`        | i16 Q14 | $Q_z \cdot 16384$                                                  |
| 12     | `qw`        | i16 Q14 | $Q_w (real) \cdot 16384$                                           |
| 14     | `linAccelZ` | i16     | linear acceleration z in cm/$s^2$ ($m/s^2 \cdot 100$)              |

The quaternion is the BNO080 ARVR-stabilized rotation vector. Consumers use the
canonical quat->azimuth/elevation math from PROJECT-PLAN.md, so a given frame
renders the same everywhere.

**Rates, and deriving rotation speed.** The binary path notifies at the 100 Hz
sensor rate (measured: 100.2 Hz, `t_dev_ms` deltas 10 ms +- 1). The ASCII path
stays paced by its 12 ms gate, whose effective rate depends on the central's
connection interval (measured ~66 Hz on macOS; ~50 Hz is typical on iOS):
integer-degree resolution, no timestamp. Consumers that compute rotation speed
(e.g. pure-data patches driving sound design from the first derivative of head
rotation) must derive it as delta angle / delta `t_dev_ms` from the binary
frames, not from an assumed sample interval: that makes them exact per-frame and
immune to any rate difference between paths.

### ASCII heading (`713D0002`, legacy)

Tracking data is notified as an ASCII string of four space-separated fields:

```txt
<yaw> <pitch> <lin_accel_z> <steps>
```

| Field         | Type              | Unit    | Notes                                                                        |
| ------------- | ----------------- | ------- | ---------------------------------------------------------------------------- |
| `yaw`         | int               | degrees | heading, wrapped to 0–360                                                    |
| `pitch`       | int               | degrees | signed                                                                       |
| `lin_accel_z` | float, 2 decimals | m/s^2   | vertical linear acceleration (gravity removed)                               |
| `steps`       | uint              | count   | always `0` (step counter disabled, conflicts with the linear accelerometer)  |

Writes to the same characteristic are received as commands; currently they are
only echoed to serial.

## Latency design

The hot path is tuned end to end; the remaining floor is the BLE connection
interval the central grants (~15 ms on iOS with the requested parameters):

- ARVR-stabilized rotation vector at 100 Hz, the fusion variant made for
  headtracking; magnetometer corrections blend in gradually instead of as
  visible heading jumps
- 1 ms sensor poll, so sampling jitter is negligible
- Advertising requests a 7.5–45 ms connection interval instead of the iOS ~30 ms
  default
- Binary path: one 16-byte notify per 10 ms sensor report (100 Hz), raw
  quaternion on the wire. No Euler conversion on the device, ~0.006° angular
  resolution instead of the ASCII path's integer degrees.
- ASCII path: notifies are paced to one per 12 ms and always carry the freshest
  sample, nothing stale queues up in the BT stack.
- No serial output and no heap allocations on the send path

The reasoning behind each change is logged in
[rwaht/optimisations.md](rwaht/optimisations.md).

## Debugging

Set `#define DEBUGGING 1` at the top of the sketch to print each payload and the
quaternion accuracy to serial (115200 baud). This costs several milliseconds per
sample — leave it off for latency measurements and production builds.

[tools/ble-test.py](tools/ble-test.py) runs an end-to-end acceptance test
against a powered unit: rates and frame integrity on both heading paths, the
subscription-based path selection, and the CCCD reset across a reconnect (needs
`pip install bleak`, and Bluetooth permission for the terminal app; keep the
unit still during the ~30 s run).

## Repository layout

```txt
rwaht/
  rwaht.ino          the firmware (single sketch)
  sketch.yaml        board FQBN + upload speed defaults (arduino-cli, IDE 2.2+)
  utility/           vendored imumaths (quaternion/vector/matrix)
  optimisations.md   log of latency optimisations and their rationale
tools/
  known-boards.txt   unit registry: USB serial -> BLE device name
  find-board.sh      resolve which known unit is attached
  flash.sh           build + upload with the unit's name baked in
  ble-test.py        BLE acceptance test for the dual heading protocol
build/               per-unit build dirs (gitignored)
```

## History

- Original firmware ("rwaht_new.ino").
- Compared to another version of the code ("headtrackernewBn080.ino") without
  finding differences beyond the device name.
- Code formatting / whitespace cleaned up.
- Latency optimisations ported back from the RTKRover project.
