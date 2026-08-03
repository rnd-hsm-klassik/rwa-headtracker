# Optimisations

**Remove serial printing from the BLE send hot path**

~80 blocking UART chars per sample at 115200 baud cost 7-9 ms each;
debug output is now opt-in via the DEBUGGING flag.

**Use ARVR-stabilized rotation vector at 100 Hz**

Switch from the plain rotation vector to the ARVR-stabilized variant, which
applies magnetometer corrections gradually instead of as visible heading jumps,
and halve the report interval from 20 ms to 10 ms for both rotation vector and
linear accelerometer (parity with rtk-rover).
