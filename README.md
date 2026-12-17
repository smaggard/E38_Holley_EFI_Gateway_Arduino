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

| Raspberry Pi | ESP-CAN-X2 | Bus | Bitrate | Pins |
|---|---|---|---|---|
| `can0` | CAN1 (TWAI) | GM HS-CAN | 500 kbps | RX GPIO6, TX GPIO7 |
| `can1` | CAN2 (MCP2515) | Holley EFI | 1 Mbps | HSPI CS GPIO10, SCK GPIO12, MOSI GPIO11, MISO GPIO13, 16 MHz MCP2515 clock |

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
| #8 | Estimated crank horsepower | ~50 Hz | Unassigned | — |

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

## Raspberry Pi bench tester

From the repository root, run [gateway_can_bench.py](bench/gateway_can_bench.py) with Python 3.9+ on an
isolated, terminated SocketCAN bench. Connect Pi `can0` at 500 kbps to
gateway CAN1 (GM) and Pi `can1` at 1 Mbps to gateway CAN2 (Holley). Bring
both Pi interfaces up before running the script. The Pi simulates the
GM and Holley messages, so leave the vehicle network and Holley ECU
disconnected during this test.

```bash
python3 bench/gateway_can_bench.py --seconds 6
```

Run the full regression suite with:

```bash
python3 bench/gateway_can_bench.py --all-tests
```

The full run takes about 3½ minutes by default. It runs the 30-second steady
test at 10 Hz and 5 Hz, then runs each phased test. It prints a summary and
returns a nonzero exit status if a run fails. Use `--scenario` to run one
test, or `--stimulus-hz 5` to run the phased tests at 5 Hz.

| Scenario | What it verifies |
|---|---|
| `steady` | Output values and per-ID timing, including duplicate sends |
| `status` | Flex Fuel status acceptance, invalid and missing telemetry, and torque and horsepower recovery |
| `estimator-load` | Pumping, A/C and nominal alternator corrections, original boosted outputs, signed torque during fuel cut, and fuel-flow dropout and recovery. |
| `log-replay` | Replays the 112629 Holley log through a positive-fuel flat spot and a zero-fuel cut. Checks for changing crank torque, changing horsepower while fueled, zero hp during fuel cut, and continuous CAN output in both sections. |
| `transmission` | Park, Neutral, Reverse, converter state, and the 500 ms torque-ratio hold after a locked shift |
| `converter` | Lock at 5.0% slip, unlock at 5.01% despite positive pressure, and pressure fallback with stale slip |
| `wheel-faults` | Single-wheel invalid and reset flags, 10-bit count rollover, and axle-frame dropout. Checks that rear slip stays at 0% during a single-axle fault, goes silent after 500 ms with neither axle reporting, and resumes when the frames return. |
| `rear-slip` | Continuous output when stopped, when the rear spins with the front stopped, above 100% at a crawl, on both sides of 5 MPH, and with equal or slower rear speeds. |
| `steering-load` | Steering rate, pump flow versus RPM, invalid and missing steering, and unchanged boosted outputs |
| `gm-recovery` | Outside-air expiry and recovery at a new temperature without a burst of frames. Other outputs remain active. |

The `log-replay`, `estimator-load`, and `steering-load` scenarios use the
v1.0.6 estimator behavior, including the nominal alternator correction and
signed torque during fuel cut. Use v1.0.6 or the matching test firmware.

Run the 112629 replay on its own:

```bash
python3 bench/gateway_can_bench.py --scenario log-replay
```

In the Flask app, choose **112629 fuel cut and flat spot**. The replay also
runs in the full regression suite.
It replays six engine inputs from 93.916–99.666 s and 193.464–199.196 s of the
112629 export using the selected 5 or 10 Hz stimulus rate. The Pi checks
the gateway's CAN output at approximately 50 Hz. The fixture contains the
needed samples, so the Pi does not need the original CSV. The test checks for
changing outputs while fueled and changing negative torque with continuously
published zero horsepower during fuel cut. A gap over 100 ms fails the test.

### Rolling MPG and power-cycle test

Flash firmware with rolling MPG CAN output, then run the test on the
isolated SocketCAN bench:

```bash
python3 bench/gateway_mpg_bench.py
```

The Pi sends GM traffic on `can0` and Holley traffic on `can1` by default.
Use `--gm` or `--holley` to override them. The test reads the rolling
MPG frames directly on CAN.

The test checks 30, 20, and 15 MPG as older fuel history rolls out of the
300-mile window. It takes about 16 minutes plus the manual power cycle.
For a gateway with empty MPG history, add `--fresh-history` to verify that
the first CAN output appears after five miles. It waits 65 seconds for the periodic flash save, then asks
you to turn the gateway off and checks that the rolling MPG frames stop.
Keep the Pi powered. At the second prompt, turn the gateway back on.
The test checks that the saved average returns before it sends any more
wheel or fuel messages.


### Distance-to-empty test

On the isolated SocketCAN bench, run:

```bash
python3 bench/gateway_mpg_bench.py --distance-to-empty
```

The Pi reads rolling MPG from Holley Input #6, sends simulated GM ECU
fuel levels, and checks the resulting miles on Input #7. It verifies the
20-mile reserve, zero miles inside the reserve, and output expiry when
the GM fuel-level frames stop. It also measures 10 Hz transmission and
one-second value changes on Holley Inputs #6 and #7 while simulating fuel
use at idle.

### v1.0.8 rolling MPG validation

The rolling 10-mile MPG test passed on the Raspberry Pi using Holley CAN
Serial 2, Input #6 (`0x1E216002`).

| Bench step | Expected MPG | Received MPG | Result |
|---|---:|---:|---|
| Fill the window at 30 MPG | 30.00 | 30.00 | PASS |
| Mix five miles at each fuel rate | 20.00 | 20.02 | PASS |
| Replace the older fuel history | 15.00 | 15.00 | PASS |
| Wait for the flash save | 15.00 | 15.00 | PASS |
| Power-cycle restore | 15.00 | 15.00 | PASS |

After the gateway was powered back on, it sent the saved 15.00 MPG on
Holley CAN before the Pi sent any new wheel-speed or fuel-flow frames.

### v1.0.7 Raspberry Pi validation

The full Raspberry Pi regression suite passed with the low-speed rear-slip
firmware. The rear-slip run verified output below 5 MPH, rear-wheel spin
with the front wheels stopped, and readings above 100% at a crawl.

| Scenario | Stimulus | Result |
|---|---:|---|
| `steady` | 10 Hz | PASS |
| `steady` | 5 Hz | PASS |
| `status` | 10 Hz | PASS |
| `estimator-load` | 10 Hz | PASS |
| `log-replay` | 10 Hz | PASS |
| `steering-load` | 10 Hz | PASS |
| `transmission` | 10 Hz | PASS |
| `converter` | 10 Hz | PASS |
| `wheel-faults` | 10 Hz | PASS |
| `rear-slip` | 10 Hz | PASS |
| `gm-recovery` | 10 Hz | PASS |

### v1.0.6 Raspberry Pi validation

The Raspberry Pi Flask app passed all 11 runs of the full suite on the
`1.0.6-can2-test` firmware. The release promotes that firmware to v1.0.6.

| Bench run | Result |
|---|---|
| Steady at 10 Hz | PASS |
| Steady at 5 Hz | PASS |
| Holley status and recovery | PASS |
| Horsepower and torque calculations | PASS |
| 112629 fuel cut and flat spot | PASS |
| Power steering load | PASS |
| Transmission and locked-shift hold | PASS |
| Converter slip and pressure | PASS |
| Wheel sensor faults | PASS |
| Rear-slip boundaries | PASS |
| GM outside-air recovery | PASS |

The 112629 replay verified continuous CAN publication through both logged
sections, changing torque and horsepower while fueled, and changing
negative torque with repeated 0 hp frames during fuel cut.

Each GM wheel frame carries both sensors on one axle. The invalid and reset
tests change only the left rear sensor record. The dropout tests first stop
the rear axle frame alone, then stop wheel frames from both axles while
leaving other GM traffic active. The low-speed slip cases allow for pulse quantization in the 250 ms wheel window.
Run them with `python3 bench/gateway_can_bench.py --scenario rear-slip` on a gateway
running v1.0.7 or the matching low-speed rear-slip test firmware.

The tester checks the payload and receive rate of each of the 18 gateway
outputs after a 1.25-second warm-up. Per-ID rate limits detect over- and
under-transmission, including when extra frames have identical payloads.

| Output | Accepted receive rate |
|---|---:|
| GM `0x0F9` | 77–83 Hz |
| GM `0x1F5` | 38–42 Hz |
| GM `0x4C9` | 1.8–2.2 Hz |
| GM `0x77F` | 0.9–1.1 Hz |
| Each Holley output | 47–54 Hz |

The tester allows a one-frame margin when comparing the count to these
limits. It also reports median and mean receive timing. Use `--verbose`
to print matching raw frames or `--gm` and `--holley` to override the
default interface names.

If the tester reports unexpected frames, compare two source rates:

```bash
python3 bench/gateway_can_bench.py --seconds 30 --stimulus-hz 10
python3 bench/gateway_can_bench.py --seconds 30 --stimulus-hz 5
```

This varies only the simulated non-wheel input rate. The wheel stimulus
remains at 100 Hz per GM wheel message. If the unexpected output rate tracks
the stimulus rate, that points to an input-triggered transmit path. The
report shows the mean receive rate, the first mismatch time, and the most
common unexpected payloads.

### Horsepower and torque calculation regression

```bash
python3 bench/gateway_can_bench.py --scenario estimator-load
```

In Flask, select **Horsepower and torque calculations**. The regression
compares signed torque and horsepower for the original boost vector and
for below-baro operation. It exercises A/C command, high-side pressure,
engine RPM, the taper approaching baro, and expired or invalid GM inputs.

| Representative test phase | Expected torque | Expected horsepower |
|---|---:|---:|
| Original boosted vector, A/C on | 921.30 lb-ft | 1,208.11 hp |
| Cruise at 36.4 kPa MAP, A/C off | 32.18 lb-ft | 10.23 hp |
| Same cruise inputs, A/C on at 241.6 psi high-side | 21.65 lb-ft | 6.88 hp |
| Same cruise inputs, A/C on at 142.1 psi high-side | 26.56 lb-ft | 8.45 hp |
| Atmospheric MAP, A/C on | 59.30 lb-ft | 18.86 hp |
| Vacuum with gross power below pumping loss | −21.79 lb-ft | 0 hp |

### Power steering load regression

```bash
python3 bench/gateway_can_bench.py --scenario steering-load
```

In Flask, select **Power steering load**. The bench compares a stationary
steering wheel with left and right turns,
checks the RPM and pressure limits and the taper near baro, and verifies
that invalid or expired steering data does not reduce the estimate.

### Holley status and recovery

```bash
python3 bench/gateway_can_bench.py --scenario status
```

This 25.25-second run varies the status byte of Holley Flex Fuel Input #2
at E80. It checks that torque and horsepower publish with accepted statuses
0, 21, 23, and 33, stop with rejected statuses 1, 20, and 32 or when the
input disappears, and resume after valid data returns. Each phase allows
800 ms for the gateway's 500 ms source timeout and bus scheduling before
checking both outputs. The other 15 outputs are checked throughout the run.
Both scenarios return a nonzero exit status if any check fails or if the Pi
drops a send due to a full transmit queue.

### Passing rear-slip and wheel-fault bench runs

Both focused tests passed on the Raspberry Pi with the firmware that keeps
rear slip publishing during low speed and wheel-data loss.

```bash
python3 bench/gateway_can_bench.py --scenario rear-slip
python3 bench/gateway_can_bench.py --scenario wheel-faults
```

- **Rear slip** continued publishing 0% at standstill and below the 5 MPH
  front reference threshold. It also reported 0% with equal axle speeds or
  slower rear wheels, and positive slip when the rear wheels ran faster
  above the threshold.
- **Wheel faults** covered an invalid rear-left sensor, a counter reset,
  10-bit counter rollover, and a rear axle frame dropout. During that
  single-axle loss and while the rolling window rebuilt, rear slip kept
  publishing 0%. Calculated slip resumed after valid wheel data returned.

### Passing v1.0.3 rear-slip timeout bench run

The [v1.0.3 OTA update](https://github.com/smaggard/E38_Holley_EFI_Gateway_Arduino/releases/tag/v1.0.3)
succeeded, and the updated `wheel-faults` scenario passed on the Raspberry Pi.

With both GM wheel-speed frames absent and other GM traffic still active,
Holley rear slip (CAN Serial 2, Input #5) reported 0% once the wheel
readings went stale, then stopped publishing at the 500 ms timeout.
When the axle frames returned, rear slip resumed at 0% while the rolling
windows rebuilt, then returned to calculated slip. The single-axle
dropout case also passed with rear slip continuing at 0%.

### Passing Raspberry Pi regression runs

With the 19 ms Holley spacing, both 30-second steady runs passed all 17
payload and timing checks at 10 Hz and 5 Hz non-wheel stimulus. Every
received frame matched its expected payload or value tolerance, and every
output stayed within its receive-rate limits.

| Output | Mean receive rate | Median receive gap | Frames matched at 10 Hz | Frames matched at 5 Hz |
|---|---:|---:|---:|---:|
| GM `0x0F9` shaft speed and torque ratio | 80.0 Hz | 12.5 ms | 2,300 / 2,300 | 2,300 / 2,300 |
| GM `0x1F5` third gear, converter locked | 40.0 Hz | 25.0 ms | 1,150 / 1,150 | 1,150 / 1,150 |
| GM `0x4C9` transmission temperature | 2.0 Hz | 500.0 ms | 58 / 58 | 57 / 57 |
| GM `0x77F` diagnostics | 1.0 Hz | 1,000.0 ms | 29 / 29 | 29 / 29 |
| All 13 Holley outputs | 50.8 Hz per ID | 19.8–19.9 ms | All frames matched | All frames matched |

The earlier extra unlocked `0x1F5` frames disappeared after stopping
the old Python converter.

The 25.25-second Holley status run at 10 Hz stimulus passed all 39 checks.
The other 15 gateway outputs passed their payload and timing checks
throughout the run.

| Flex Fuel Input #2 condition | Observed torque and horsepower outputs |
|---|---|
| E80 with status 0, 21, 23, or 33 | Both published at 921.30 lb-ft and 1,208.11 hp |
| Rejected status 1, 20, or 32 | Zero frames on both output IDs after the 800 ms settling window |
| Flex Fuel input absent | Zero frames on both output IDs after the settling window |
| Valid data returned after each rejection or dropout | Both outputs resumed at the expected values |

### Locked-shift torque ratio hold

```bash
python3 bench/gateway_can_bench.py --scenario transmission
```

The current transmission scenario takes 15.25 seconds by default. It finishes
with a fourth-to-third shift while converter slip stays at 2.5%, indicating
lockup. The Pi times `0x0F9` from its first third-gear stimulus. The output
must report third-gear shaft speed with an invalid torque ratio during the
500 ms hold, then restore the valid third-gear ratio and continue publishing.
The timing check accepts the first valid ratio at 498–550 ms, allowing for
millisecond clock resolution, the 12.5 ms CAN publish interval, and scheduling
latency. It also checks for gaps during the hold.

The Raspberry Pi run passed, including the locked 4→3 shift. `0x0F9`
reported third-gear shaft speed with the torque ratio marked invalid during
the hold, then restored the valid third-gear ratio within the test's
498–550 ms acceptance window. The prior six transmission phases also passed.

### Passing transmission bench run

```bash
python3 bench/gateway_can_bench.py --scenario transmission
```

The 13.25-second Raspberry Pi run passed all 27 checks at 10 Hz non-wheel
stimulus. The test held Holley Input #30 at 3,000 RPM and checked each
transmission phase after a 300 ms settling window. In each phase,
`0x1F5` matched 68/68 frames with a 25.0 ms median receive gap, and
`0x0F9` matched 136/136 frames with a 12.5 ms median receive gap.
The other 15 outputs passed their payload and timing checks throughout.

| Phase | Observed `0x1F5` payload | Observed `0x0F9` payload | Output shaft RPM | Torque ratio |
|---|---|---|---:|---|
| Park | `0F 0F 00 01 00 00 00 00` | `00 00 40 00 00 00 00 00` | 0 | Valid zero |
| Neutral | `0D 0D 00 03 00 00 00 00` | `00 00 40 00 00 00 00 00` | 0 | Valid zero |
| Reverse | `0E 0E 00 02 00 00 02 00` | `80 00 40 0E 22 00 00 00` | 904.50 | Invalid |
| Third gear, unlocked | `03 03 00 04 00 00 03 00` | `80 00 40 16 42 00 00 00` | 1,424.50 | Invalid |
| Fourth gear after the unlocked 3→4 shift | `04 04 00 04 00 00 03 00` | `80 00 40 1C 1F 00 00 00` | 1,799.75 | Invalid |
| Fourth gear, locked | `64 04 00 04 00 00 03 00` | `01 AB 40 1C 1F 00 00 00` | 1,799.75 | Valid, 1.668:1 |

### Post-refactor 60-second bench run

Arduino IDE compilation succeeded. With the 19 ms Holley spacing and the
old Python converter stopped, the Raspberry Pi test passed all 17 output
checks at 10 Hz non-wheel stimulus, after a 1.25-second warm-up.

| Output | Mean receive rate | Matching frames |
|---|---:|---:|
| GM `0x0F9` shaft speed and torque ratio | 80.0 Hz | 4,700 / 4,700 |
| GM `0x1F5` third gear, converter locked | 40.0 Hz | 2,348 / 2,348 |
| GM `0x4C9` transmission temperature | 2.0 Hz | 117 / 117 |
| GM `0x77F` diagnostics | 1.0 Hz | 59 / 59 |
| All 13 Holley outputs | 50.8 Hz per ID | Every checked frame matched its tolerance |

## Raspberry Pi browser bench

The Flask app runs the command-line bench tests and displays pass and fail
checks as output arrives. **Full regression suite** includes the standard
gateway tests, distance to empty, and rolling MPG with power-cycle restore.
Allow about 20 minutes plus the time needed to power-cycle the gateway.
The app runs one test at a time and can stop a run or save its log.

Choose **Distance to empty** or **Rolling MPG and power-cycle restore** to
run that test by itself. **Rolling MPG from empty history** also checks the
five-mile startup threshold and requires empty MPG history. When a rolling
MPG test pauses, follow the power instructions in the browser and confirm
each step. Leave the Pi powered. The Pi reads both measurements directly
on the isolated CAN bench.

On the Pi, run these commands from the repository root:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r bench/requirements-web.txt
.venv/bin/python bench/gateway_can_web.py
```

The app listens on `0.0.0.0:8000` on every launch. From another computer on
the bench network, open `http://PI_HOST:8000` using the Pi's hostname or IP
address. On the Pi itself, open `http://localhost:8000`.

Sign in as `bench` with the password printed in the Pi terminal. Set
`BENCH_WEB_PASSWORD` before launch to use a fixed password. Browser access
uses HTTP. Use `--port` to change the default port.

### Passing full regression suite through Flask

All eight runs passed on the Raspberry Pi when launched with **Full
regression suite** in the Flask app.

| Scenario | Non-wheel stimulus | Result |
|---|---:|---|
| `steady` | 10 Hz | PASS |
| `steady` | 5 Hz | PASS |
| `status` | 10 Hz | PASS |
| `transmission` | 10 Hz | PASS |
| `converter` | 10 Hz | PASS |
| `wheel-faults` | 10 Hz | PASS |
| `rear-slip` | 10 Hz | PASS |
| `gm-recovery` | 10 Hz | PASS |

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

## Bench check

With an ACK-capable CAN interface on each bus, send standard `0x3D1` with
payload `00 00 00 00 20` on CAN1. Expect extended `0x1E206001` with payload
`3F 80 00 00` on CAN2. Send extended `0x1E4FD001` with payload
`40 40 00 00` on CAN2. Expect the forward-gear 3 frame listed above on CAN1.

For steering, inject standard `0x1E5` with the following CAN1 payloads and
check extended `0x1E216001` (DLC 4) on CAN2. Verify the signed value in
the dashboard and the Holley input.

| CAN1 payload | Angle | CAN2 payload |
|---|---|---|
| `40 05 A0 00 00 00 00 00` | +90° | `42 B4 00 00` |
| `40 FA 60 00 00 00 00 00` | −90° | `C2 B4 00 00` |
| `C0 05 A0 00 00 00 00 00` | Invalid | No steering frame |
| `40 05` | Truncated | No steering frame |

Build verification was attempted with Arduino ESP32 core 3.3.12. Windows
returned an Illegal System DLL Relocation error while launching the ESP32-S3
compiler. Arduino IDE Verify and hardware tests are still pending.

The Wi-Fi update's browser script passed checks for parameter rendering, pending
status, waiting for initial data, stale data, and loss of connection using
simulated data. A new build attempt reached the same compiler launch error.
Wi-Fi connections and CAN behavior still need testing on the physical board.
