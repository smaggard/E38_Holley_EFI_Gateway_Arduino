# Firmware changelog

Add each new release above the previous entries under a heading such as
`## v1.0.10`. GitHub Actions uses the matching section as the release notes.

## v1.0.10

- Added distance to empty on the gateway dashboard and Holley CAN Serial 2,
  Input #7 (`0x1E21A002`). It uses the GM ECU fuel level, a 26-gallon tank,
  and rolling MPG. The estimate subtracts a 20-mile reserve and floors at
  zero. Range output stops when GM fuel level expires.
- Rolling 300-mile MPG on Holley Input #6 (`0x1E216002`) and distance to
  empty on Input #7 now transmit at 10 Hz. Both calculations run once per
  second, and the gateway repeats the latest valid values between updates.
- The Raspberry Pi bench and Flask suite include distance-to-empty and
  rolling MPG checks. The distance-to-empty test also verifies the 10 Hz
  frame rate and one-second value changes.
- The Raspberry Pi verified the reserve calculation and fuel-level
  timeout. Simulated tests verified the 10 Hz and one-second timing checks.
