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

In the Arduino IDE: open [rwaht/rwaht.ino](rwaht/rwaht.ino), select board
**Adafruit ESP32 Feather**, and upload. Or with `arduino-cli`:

```bash
arduino-cli compile --fqbn esp32:esp32:featheresp32 rwaht --upload -p /dev/cu.usbserial-XXXX
```

If uploading fails with *"Unable to verify flash chip connection"* while chip
detection succeeds, set **Tools → Upload Speed** to 115200 and use a short USB
cable plugged directly into the computer, the default 921600 baud is flaky with
these boards.

## BLE interface

Change the **Device name** to whatever device you're currently uploading to.

|                     |                                                                                            |
| ------------------- | ------------------------------------------------------------------------------------------ |
| Device name         | `rwaht51` (`deviceName` in the sketch)                                                     |
| Service UUID        | `713D0000-503E-4C75-BA94-3148F18D941E`                                                     |
| Characteristic UUID | `713D0002-503E-4C75-BA94-3148F18D941E` (read / write / notify / indicate, CCCD descriptor) |

Tracking data is notified as an ASCII string of four space-separated fields:

```txt
<yaw> <pitch> <lin_accel_z> <steps>
```

| Field         | Type              | Unit    | Notes                                                                        |
| ------------- | ----------------- | ------- | ---------------------------------------------------------------------------- |
| `yaw`         | int               | degrees | heading, wrapped to 0–360                                                    |
| `pitch`       | int               | degrees | signed                                                                       |
| `lin_accel_z` | float, 2 decimals | m/s²    | vertical linear acceleration (gravity removed)                               |
| `steps`       | uint              | count   | always `0` — step counter disabled (conflicts with the linear accelerometer) |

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
- Notifies are paced to one per 12 ms and always carry the freshest sample,
  nothing stale queues up in the BT stack
- No serial output and no heap allocations on the send path

The reasoning behind each change is logged in
[rwaht/optimisations.md](rwaht/optimisations.md).

## Debugging

Set `#define DEBUGGING 1` at the top of the sketch to print each payload and the
quaternion accuracy to serial (115200 baud). This costs several milliseconds per
sample — leave it off for latency measurements and production builds.

## Repository layout

```txt
rwaht/
  rwaht.ino          the firmware (single sketch)
  utility/           vendored imumaths (quaternion/vector/matrix)
  optimisations.md   log of latency optimisations and their rationale
```

## History

- Original firmware ("rwaht_new.ino").
- Compared to another version of the code ("headtrackernewBn080.ino") without
  finding differences beyond the device name.
- Code formatting / whitespace cleaned up.
- Latency optimisations ported back from the RTKRover project.
