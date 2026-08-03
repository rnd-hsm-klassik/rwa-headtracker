# Optimisations

**Remove serial printing from the BLE send hot path**

~80 blocking UART chars per sample at 115200 baud cost 7-9 ms each;
debug output is now opt-in via the DEBUGGING flag.

**Use ARVR-stabilized rotation vector at 100 Hz**

Switch from the plain rotation vector to the ARVR-stabilized variant, which
applies magnetometer corrections gradually instead of as visible heading jumps,
and halve the report interval from 20 ms to 10 ms for both rotation vector and
linear accelerometer (parity with rtk-rover).

**Reduce loop poll delay from 10 ms to 1 ms**

The 10 ms delay added up to 10 ms of sampling jitter on top of each
100 Hz sensor report; 1 ms still yields to the scheduler but makes
polling latency negligible.

**Request short BLE connection interval and pace notifies to 12 ms**

Advertise preferred connection parameters (7.5-45 ms, same values as
RTKRover_mod) so iOS grants ~15 ms instead of its ~30 ms default, and gate
notifies to one per 12 ms: sensor reports still drain at 100 Hz, but stale
samples are no longer queued in the BT stack, so each notify carries the
freshest orientation.

**Build the data payload with snprintf instead of String**

Replaces five per-sample String heap allocations with one snprintf into a stack
buffer. Wire format is unchanged ("yaw pitch lin_accel_z steps", 2 decimals on
lin_accel_z); setValue now uses the raw-buffer overload, avoiding the temporary
String copy as well.
