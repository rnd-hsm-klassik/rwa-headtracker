# TODO

## Diagnostics

Port-over the BLE battery status transmission of RTK Rover
(and other useful data, like firmware version, commit hash, etc).

## Sensor read interval

Try dropping the 100kHz i2c bus speed, and test if it improves stability without compromising latency.

## Data-format optimisation

Save some bytes by moving to binary packed sensor-data transmission
(needs coordination with rtk-rover and rwa-player).

## Internal step counter

Since we're now using ARVR-stabilized rotation vector instead of
`LinearAccelerometer`, it's worth evaluating if we can use the
BNO 080 internal step counter:

```cpp
check after optimisations, and compare to RTK Headtracker
// Kommt anscheinend mit LinearAccelerometer in Konflikt - getrennt testen
// bno080.enableStepCounter(500);
```
