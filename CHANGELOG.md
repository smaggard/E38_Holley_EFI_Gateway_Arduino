# Firmware changelog

Add each new release above the previous entries under a heading such as
`## v1.0.10`. GitHub Actions uses the matching section as the release notes.

## v1.0.14

- Added TurboLamik Stream V2 RX on the Holley bus with standard CAN IDs
  `0x600` and `0x601` at the default base address. The gateway forwards
  RPM, MAP, accelerator position, signed torque and coolant.
- TurboLamik's brake flag follows valid GM Brake Sensing Module data
  (`0x0F1`), and Idle Active follows zero accelerator position. The
  dashboard compares the brake inputs with the outgoing TurboLamik flag.
- All 64 checks passed in the 21.25-second Raspberry Pi TurboLamik bench
  run, including brake and idle flags, invalid and expired brake data,
  signed torque, the internal-torque fallback, and pedal-loss recovery.

## v1.0.13

- Added signed estimated crank torque in N·m on Holley CAN Serial 2,
  Input #8 (`0x1E21E002`), at approximately 50 Hz. This uses the same
  estimate as the lb-ft output on CAN Serial 1, Input #7.
- The Raspberry Pi estimator-load test matched all 791 Input #8 frames
  across the 13 active phases, with mean rates of 50.1–50.7 Hz. It verified
  negative torque, silence when fuel flow expired, and recovery when
  the fuel-flow signal returned. See the
  [bench results](https://github.com/smaggard/E38_Holley_EFI_Gateway_Arduino/blob/main/bench/README.md#input-8-torque-in-nm-bench-results).

## v1.0.12

- Split the firmware into separate Arduino source files for CAN I/O,
  transmission, wheel speed and slip, fuel economy, power estimation,
  the dashboard, and Bluetooth. The main sketch handles startup and
  loop scheduling.
- Retained the GM transmit intervals and the 19 ms minimum spacing for
  the Holley outputs that run at approximately 50 Hz.
- The 30-second Raspberry Pi steady run at 10 Hz stimulus passed all 17
  output checks using the normal tolerances. See the
  [bench results](https://github.com/smaggard/E38_Holley_EFI_Gateway_Arduino/blob/main/bench/README.md#firmware-module-refactor-30-second-bench-run).

## v1.0.11

- Added Bluetooth Low Energy telemetry for the iPhone companion app. Reads
  and notifications require authenticated pairing and an encrypted link.
- The gateway generates a six-digit PIN and saves it across restarts. Sign
  in to the **Firmware update** page as `admin` to find it under
  **Bluetooth pairing**, then enter it in the iPhone pairing prompt.
- Verified the ESP32-S3 build and OTA image metadata. Pairing and
  reconnection on an iPhone are pending hardware verification.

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

## v1.0.9

- Extended the rolling fuel economy window to 300 miles. The gateway
  publishes the first average after five miles of valid data and imports
  saved 10-mile history from v1.0.8.
- Updated the Raspberry Pi MPG bench to check startup, the full window,
  and power-cycle restore over Holley CAN.

## v1.0.8

- Added a rolling 10-mile MPG average to the dashboard and Holley CAN
  Serial 2, Input #6 (`0x1E216002`). The gateway saves the window to flash
  about once a minute.
- The Raspberry Pi verified the rolling average and confirmed that 15.00 MPG
  was restored after a power cycle before any new wheel or fuel data arrived.

## v1.0.7

- Removed the 5 MPH threshold from rear-wheel slip. With the front wheels
  stopped, the gateway reports 100% if the rear wheels are turning and 0%
  if both axles are stopped. At a crawl, calculated slip can exceed 100%.
- All 11 Raspberry Pi regression runs passed, including the new low-speed
  cases.

## v1.0.6

- Tightened the CAN2 receive filters, drained up to four frames before
  transmitting, and added receive-overflow and stale-input counters to the
  dashboard. GM timing and the 19 ms Holley spacing stayed the same.
- Kept torque and horsepower publishing during fuel cut with no usable AFR
  or Flex Fuel reading. During fuel cut, the gateway reports modeled losses
  as signed torque and publishes 0 hp.
- Replaced generator-current logging with a nominal alternator-load estimate.
  All 11 Raspberry Pi Flask runs passed, including replay of the Holley
  112629 fuel-cut and flat-spot log.

## v1.0.5

- Added below-baro A/C and power steering loss estimates. The A/C model uses
  compressor command, high-side pressure, and RPM. The steering model uses
  RPM and steering-angle rate with an 850 psi, 2 GPM pump rating.
- Added GM generator-current logging from `0x1C3` on Holley CAN Serial 2,
  Input #6, and Raspberry Pi checks for accessory loads and generator current.

## v1.0.4

- Added MAP-based pumping loss below barometric pressure while preserving
  the boosted calibration. When losses exceed gross power, the gateway
  publishes negative torque and 0 hp.
- Added a Raspberry Pi and Flask regression for boost, cruise, atmospheric
  MAP, and signed torque.

## v1.0.3

- Stopped publishing rear slip after both GM axle speed frames are absent
  for 500 ms. Output resumes at 0% as the rolling speed windows recover.
- The OTA update and Raspberry Pi wheel-fault regression passed, including
  the timeout, recovery, and single-axle dropout.

## v1.0.2

- Added GitHub Actions builds for the ESP-CAN-X2. Matching version tags
  publish the verified OTA application binary and SHA-256 checksum.
- Added a manual workflow option to publish a tagged release.

## v1.0.1

- Added password-protected browser OTA with firmware version and build
  information for the running firmware and selected binary.
- Added a dashboard form to change and save the password used for both
  Wi-Fi and OTA sign-in.
- Verified the v1.0.0 to v1.0.1 browser OTA update on the ESP-CAN-X2.
