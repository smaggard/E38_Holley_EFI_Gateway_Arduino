# E38 Holley EFI Gateway for Arduino

Extract the ZIP and open `E38_Holley_EFI_Gateway.ino` inside the same-named folder.
In Arduino IDE, select **AutosportLabs ESP-CAN-X2** from the Espressif Arduino
ESP32 boards package. Install Cory Fowler's [MCP_CAN library](https://github.com/coryjfowler/MCP_CAN_lib)
if it is missing. The sketch uses the library's SPI-class constructor and
three-argument receive overload. Open Serial Monitor at 115200 baud to see
controller initialization and transmit failure counts.

## Wi-Fi dashboard

CAN2 uses tighter MCP2515 receive filters and drains up to four received
frames before trying to send. The filters retain all 13 required message
groups and reduce unrelated matches in the Holley HP/Dominator V6 DBC from
75 to 34. See [Holley CAN input frequencies](#holley-can-input-frequencies)
for the transmit intervals.

The dashboard reports receive overflow events for each CAN2 buffer and
stale events for each engine input since boot. Multiple drops between
polls can set one overflow flag. A stale event counts once when a required,
previously valid sample ages past 500 ms.

On a device with no saved password, connect to **E38-Holley-Gateway** with
the factory password `E38_H0ll3Y` and open **http://192.168.4.1/**. Keep
the Wi-Fi connection if your device reports that the network has no Internet
access. The Serial Monitor prints the dashboard address.

To change the password, open **Firmware update**, sign in as `admin` with
the current Wi-Fi password, and use **Dashboard password** on the update
page. Choose 8–63 printable ASCII characters. The gateway restarts after
saving. Reconnect to its Wi-Fi and sign in to the OTA page with the new
password. The saved password persists across power cycles and OTA uploads.

Source builds can set the initial SSID and factory password in `Dashboard.h`.
A saved password takes precedence. WiFi, WebServer, and Preferences come
with the Arduino ESP32 core.

The page refreshes about twice per second and displays all six GM-to-Holley
parameters, Holley park and gear inputs, and the GM gear output. Rows include
CAN IDs, data bytes, update counts, age, and the most recent transmit result.
Park and gear input IDs are displayed as masked groups because the gateway
accepts the low 11 bits from any matching Holley sender.
Values are marked stale after three seconds. This is a display threshold
independent of the Holley ECU timeout. A disconnected browser labels the
displayed values as frozen.

CAN2 statistics distinguish completed calls, pending-at-timeout returns,
unavailable TX buffers, and other errors. The display also includes CAN2 TEC
and EFLG plus CAN1 queue failures and missed receive frames. Counters are
cumulative since startup. CAN1 Queued reports acceptance into the TWAI queue.
CAN2 Completed reports the MCP library return value. Receiver acceptance
must be checked at the receiving ECU.

HTTP runs in a separate FreeRTOS task. It reads a synchronized snapshot.
The CAN loop owns all MCP2515 operations. The page is served entirely by the
board and can be used without an Internet connection.

This update is based on the previously delivered sketch. If you made additional
local edits, merge those into this version before uploading.

### Browser firmware updates

Flash the OTA-enabled sketch once over USB-C with the **AutosportLabs ESP-CAN-X2**
board selected and an OTA-capable partition scheme, such as the default
8 MB scheme. Once OTA is enabled, use the application binary attached to the
GitHub release or export one from Arduino IDE.

1. In Arduino IDE, select **Sketch → Export Compiled Binary**. Open the
   sketch folder and look in its build output for
   `E38_Holley_EFI_Gateway.ino.bin`. This application image is the file for
   the browser upload. Arduino's merged, bootloader, and partition binary
   files are for USB flashing.
2. Join the ESP-CAN-X2 dashboard Wi-Fi. Open **Firmware update** on
   `http://192.168.4.1` and sign in as `admin` using the current gateway Wi-Fi password.
3. Choose the application binary and compare the running and selected
   versions and build times. Select **Upload and restart** while parked or
   on the bench. Keep power connected.
4. After restart, reconnect to the dashboard Wi-Fi and reload the update
   page to verify the running version and build time.

Set `GATEWAY_FIRMWARE_VERSION` in `FirmwareVersion.h` before exporting a
release binary. Versioned binaries embed the release version and compile
time. Older binaries can appear as **Unversioned** in the file preview.

### iPhone Bluetooth pairing

1. Join the gateway's Wi-Fi and open **Firmware update** at
   `http://192.168.4.1/update`. Sign in as `admin` with the current Wi-Fi
   password and find the six-digit PIN under **Bluetooth pairing**.
2. Select **E38 Holley Gateway** in the iPhone companion app and enter the
   PIN when iOS prompts you. The gateway saves its PIN across restarts.

Bluetooth telemetry reads and notifications require an authenticated,
encrypted link. Firmware uploads use the password-protected Wi-Fi page.

#### Passing hardware OTA test

The ESP-CAN-X2 was first flashed over USB-C with firmware **1.0.0**. A
compiled **1.0.1** application binary was then uploaded through the
password-protected firmware update page. After the gateway restarted, the
page reported **1.0.1** as the running version.

## CAN hardware

The original Python script uses externally configured SocketCAN bitrates.
The sketch uses the settings from the existing ESP-CAN-X2 sketch. It processes
both directions in Arduino's `loop()`, which owns the MCP2515 SPI interface.
Each input triggers its corresponding output. Both DBCs were loaded by the
Python program, but its translations used explicit IDs and byte offsets.
Those translations are built into the sketch.

## CAN1 GM to CAN2 Holley

Incoming IDs are standard. Outgoing IDs are extended and carry one 32-bit
big-endian IEEE 754 float. Byte offsets are zero-based.

| GM ID | Signal | Holley ID | Conversion |
|---|---|---|---|
| `0x4D1` | Fuel level (%) | `0x1E202001` | Byte 5 × 0.392157 |
| `0x4D1` | Reduced power | `0x1E20E001` | Byte 3, bit 7 |
| `0x3D1` | A/C kick | `0x1E206001` | Byte 4, bit 5 |
| `0x3F9` | A/C high-side pressure (psi) | `0x1E20A001` | Byte 7 × 14 ÷ 6.895 |
| `0x3F1` | Outside air (°F) | `0x1E212001` | (Byte 7 × 0.5 − 40) × 1.8 + 32 |
| `0x1E5` | Steering wheel angle (degrees) | `0x1E216001` | Signed big-endian bytes 1–2 ÷ 16, when byte 0 bit 7 is clear |

### Holley CAN input frequencies

| Input | CAN Serial 1 signal | Send rate | CAN Serial 2 signal | Send rate |
|---|---|---:|---|---:|
| #1 | Fuel level | ~50 Hz | Left front wheel speed | ~50 Hz |
| #2 | A/C request | ~50 Hz | Right front wheel speed | ~50 Hz |
| #3 | A/C high-side pressure | ~50 Hz | Left rear wheel speed | ~50 Hz |
| #4 | Reduced power | ~50 Hz | Right rear wheel speed | ~50 Hz |
| #5 | Outside air temperature | ~50 Hz | Rear wheel slip | ~50 Hz |
| #6 | Steering wheel angle | ~50 Hz | Rolling 300-mile MPG | 10 Hz |
| #7 | Estimated crank torque | ~50 Hz | Distance to empty | 10 Hz |
| #8 | Estimated crank horsepower | ~50 Hz | Estimated crank torque (N·m) | ~50 Hz |

The ~50 Hz outputs have a **19 ms minimum interval** between transmit
attempts for each CAN ID. Rolling MPG and distance to empty use a **100 ms
minimum interval** and recalculate **once per second**. The gateway repeats
the latest valid result between calculations. Check the spacing between
frames with the same CAN ID to measure an individual channel.

### Holley CAN I/O steering input

Select CAN I/O Module, Input #6, and CAN Serial 1 in the Holley I/O ICF.
Use the CAN bus connected to the gateway and configure the input to display
signed degrees. Confirm Input #6 is free in your tune and verify the reading
on the ECU before relying on it. The extended ID follows the gateway's
existing CAN Serial 1 input assignments.

GM GMW8762 (March 2011), pages 178–179 and 240, defines this signal.
It is broadcast on the GM bus by the platform's EPS, steering angle sensor,
or EBCM, depending on the vehicle. An E38-only bench may have no sender.
Counterclockwise is positive. The GM sender broadcasts nominally at 100 Hz.
The gateway queues the latest valid angle for Holley at the rate listed above
and skips invalid or truncated frames. If valid frames stop, the dashboard
ages the previous reading.

An earlier 300-second hardware run with the 20 ms setting recorded one
CAN2 transmit timeout.

## Individual wheel speeds

For the rear-wheel-drive Silverado, the gateway reads front wheel pulse
counts from GM `0x0C5` and rear wheel pulse counts from `0x0C1`.

| Wheel | Holley CAN I/O | Extended CAN ID |
|---|---|---|
| Left front | CAN Serial 2, Input #1 | `0x1E202002` |
| Right front | CAN Serial 2, Input #2 | `0x1E206002` |
| Left rear | CAN Serial 2, Input #3 | `0x1E20A002` |
| Right rear | CAN Serial 2, Input #4 | `0x1E20E002` |

Each output targets approximately 50 Hz and reports MPH over a rolling 250 ms pulse-count
window. Reset, invalid data, and a receive gap over 100 ms require a new
window. Starting calibrations are 34,762.31 counts/mile front (55 teeth)
and 20,225.35 rear (32 teeth), based on nominal 275/55R20 circumference
and one CAN count per reluctor tooth. Verify against a known road speed
and adjust for actual rolling circumference if necessary.

Rear wheel slip is sent as a percentage on **CAN Serial 2, Input #5**
(extended ID `0x1E212002`) at approximately 50 Hz. Use a numeric input with units
`%`. The estimate is 100 × (rear axle average MPH − front axle average MPH) /
front axle average MPH, with negative results reported as zero. Values above
100% are possible. Slip is calculated at any positive front speed.
With the front axle stopped, the gateway reports 100% if the rear axle is
turning and 0% if both axles are stopped. Low-speed readings are limited by
wheel pulse resolution in the 250 ms window. If neither GM axle sends a
wheel-speed frame for 500 ms, publishing stops. When either axle resumes,
0% is published until all four readings are valid.

## Rolling fuel economy

The gateway dashboard shows Holley **Fuel Economy** (instant MPG) alongside
a rolling average over up to 300 miles. The average divides distance from
the front wheel speeds by fuel volume calculated from Holley fuel flow.
It includes idle fuel and starts after five miles of valid distance and
fuel data. The window grows to 300 miles, then uses the latest 300 miles.
The gateway saves changes to flash about once a minute. It imports the
saved 10-mile history when upgrading from v1.0.8.
A valid average is sent at 10 Hz to Holley CAN Serial 2, Input #6
(`0x1E216002`), as a 4-byte big-endian float in MPG.

Distance to empty is sent at 10 Hz to Holley CAN Serial 2, Input #7
(`0x1E21A002`), as a 4-byte big-endian float in miles. It uses the GM ECU
fuel level from `0x4D1`, a 26-gallon tank, and rolling MPG. The estimate
subtracts 20 miles for reserve and floors the result at zero. Output
requires a valid rolling MPG and a fresh GM fuel-level frame. Both values
are recalculated once per second and the latest results are repeated at 10 Hz.

## Holley airflow and crank power estimates

The gateway reads HP/Dominator V6 CAN telemetry for RPM, measured average AFR,
fuel flow, MAP, barometric pressure, and ECU Input #2 (Flex Fuel, 0–100%).
Configure the AFR channel on the gasoline 14.7 scale and fuel flow as the
uncompensated gasoline-referenced value in lb/hr. The model uses gasoline SG
0.750 and ethanol SG 0.794 to correct fuel flow and derive blend stoichiometry
by mass. Airflow is based on the resulting fuel mass flow and measured lambda.

| Estimated value | Holley CAN I/O channel | Extended frame ID |
|---|---|---|
| Crank torque (lb-ft) | CAN Serial 1, Input #7 | `0x1E21A001` |
| Crank torque (N·m) | CAN Serial 2, Input #8 | `0x1E21E002` |
| Crank horsepower (hp) | CAN Serial 1, Input #8 | `0x1E21E001` |

Select the two free channels in the Holley I/O ICF. The gateway sends
big-endian floats at approximately 50 Hz while the required source signals
are valid and at most 500 ms old. The Wi-Fi dashboard requests updates about
five times per second. During a fresh zero fuel-flow report, the combustion
and airflow estimates go to zero and the gateway continues to publish modeled
losses as signed torque. AFR and Flex Fuel are optional during fuel cut.
Missing fuel flow or zero engine RPM stops publication.
Incoming Holley status bytes 1–20 and 32 are rejected. Other status codes
are accepted, with the normal frame length, range, and freshness checks.
The torque and horsepower CAN IDs each have a minimum 19 ms interval
between transmit attempts. If multiple updates arrive before the next attempt, the gateway
keeps the latest. These estimates are for display and logging. The dashboard also shows
calculated airflow and measured post-rotor MAT. MAT is independent of the
estimate.

The 454 LS/Whipple model assumes 10.5 gross hp per lb/min of air, an 80 °F
blower inlet, and 78% compressor efficiency. It subtracts modeled blower
drive power using MAP divided by barometric pressure (pressure ratio floored
at 1). Below barometric pressure, it also estimates pumping loss from
`max(Baro − MAP, 0)` and the 454 in³ swept volume. Each kPa of vacuum costs
about 0.437 lb-ft in this four-stroke model. The gateway converts that loss
to horsepower at the current RPM. When modeled losses exceed gross power,
the torque output reports the signed estimate and the horsepower output
reports 0 hp. Set the Holley torque input range to include negative values.
Pumping loss is zero at or above barometric pressure, preserving the
boosted calibration. Actual losses vary with exhaust pressure, cam timing,
and operating conditions.

The A/C estimate uses the GM compressor command (`0x3D1`), valid high-side
gauge pressure (`0x3F9`), and engine RPM. The Sanden SD7H15 baseline is
approximately 1.5 kW at 1,000 compressor RPM and a 1,474 kPa pressure rise.
The model scales this by compressor speed and estimated pressure rise,
using 196 kPa gauge as the initial suction pressure assumption. The
initial compressor-to-engine pulley ratio is 1.0 and is adjustable in
`estimateAcDriveHp()`. The correction requires a fresh ON command and
valid pressure, tapers over the last 10 kPa below baro, and reaches zero
at atmospheric MAP and in boost.

The Type II steering estimate uses a nominal 850 psi and 2 GPM with 60%
pump efficiency. It scales flow up to the rated value at 800 engine RPM
and scales pressure with the absolute steering-angle rate up to the rated
value at 180 degrees/s. The result is an estimate of the incremental load
while the wheel is moving. The gateway requires fresh valid steering data
and applies the same 10 kPa taper below baro as the A/C correction.

The model uses a nominal 1.5 hp alternator load at 750 RPM and above, with
linear scaling below 750 RPM. It applies the same 10 kPa taper below baro,
so the alternator term is zero at atmospheric MAP and in boost.

A bench vector with 6,887 rpm, gasoline-scale AFR 12.20, fuel flow
845.8 lb/hr, E80, MAP 183.3336 kPa, and barometric pressure 101.3529 kPa
should produce about 123.57 lb/min, 1,208 hp, and 921 lb-ft. Varying
post-rotor MAT should only change its dashboard reading.

## CAN2 Holley to CAN1 GM

CAN2 receives extended ID groups `0x1E52D000` (park) and `0x1E4FD000`
(gear), using mask `0x1FFFF800`. The first four bytes carry a big-endian
float. Park starts true and updates from the latest valid park frame. Each
valid gear frame updates the cached value. The gateway sends standard GM
`0x1F5` (DLC 8) every 25 ms while the gear reading is at most 500 ms old.

| Selected gear | Expected GM payload |
|---|---|
| Park (gear 0, park true) | `0F 0F 00 01 00 00 00 00` |
| Neutral (gear 0, park false) | `0D 0D 00 03 00 00 00 00` |
| Reverse (gear −1) | `0E 0E 00 02 00 00 02 00` |
| Forward gear 3 | `03 03 00 04 00 00 03 00` |

The port writes forward gears as numeric bytes. The Python helper returned
hex strings for those two bytes, which cannot be used directly as a
`python-can` payload.

The gear examples above show the converter unlocked. In a forward gear,
byte 0 bits 7–5 report converter lock. Fresh Holley Input #28 slip at or
below 5% indicates locked. If slip is unavailable, fresh nonzero apply
pressure from Input #31 is the fallback. Park, Neutral, and Reverse are
reported unlocked.

| GM CAN1 frame | Interval | Gateway output |
|---|---:|---|
| `0x0F9` (DLC 8) | 12.5 ms | Estimated output shaft RPM from Holley Input #30 divided by the engaged 8HP70 ratio. Park and Neutral report zero. Torque ratio is valid at zero in Park/Neutral and uses the 8HP70 ratio in locked forward gear after a 500 ms hold following a detected gear change. |
| `0x4C9` (DLC 4) | 500 ms | Holley Input #21 transmission oil temperature in °C, encoded as rounded °C plus 40. The gateway marks the temperature invalid if stale or rejected. |
| `0x77F` (DLC 7) | 1 s | Clear diagnostic payload `00 18 00 00 00 00 00`. E38 heartbeat behavior is unverified. |

The torque-ratio hold uses changes in reported gear because a direct shift
flag has not been mapped. The gateway does not generate `0x0C7`; its pulse
and timestamp scales have not been verified.

## Raspberry Pi bench testing

See the [bench README](bench/README.md) for SocketCAN wiring, the
command-line tests, and the Flask bench app.

## Automated firmware builds and releases

Add the new version's section to the [firmware changelog](CHANGELOG.md).
GitHub Actions copies that section into the GitHub release notes.

GitHub Actions builds the ESP-CAN-X2 OTA application binary after firmware
changes reach `main`. To build it on demand, open **Actions → Firmware
build and release → Run workflow**. The completed run has a `gateway-ota`
artifact containing the OTA `.bin` and its SHA-256 checksum.

To publish a release, first update `GATEWAY_FIRMWARE_VERSION` in
`FirmwareVersion.h` and merge or push that change to `main`. Then tag the
matching commit. For example, if the firmware version is `1.0.2`:

```bash
git switch main
git pull --ff-only
git tag v1.0.2
git push origin v1.0.2
```

The tag push starts the workflow. It checks that the tag and application
binary both match the source version, then publishes the GitHub release
with the `.bin` and SHA-256 checksum attached. A version with a
pre-release suffix is published as a pre-release.
To retry publishing an existing tag manually, select that tag in **Run
workflow** and enable **Publish a release from the selected tag**.
