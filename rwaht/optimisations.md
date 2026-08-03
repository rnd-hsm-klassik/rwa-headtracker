# Optimisations

**Remove serial printing from the BLE send hot path**

~80 blocking UART chars per sample at 115200 baud cost 7-9 ms each;
debug output is now opt-in via the DEBUGGING flag.
