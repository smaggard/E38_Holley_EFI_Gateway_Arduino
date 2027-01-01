# Raspberry Pi bench testing

## SocketCAN setup

Use Python 3.9+ on an isolated, terminated SocketCAN bench. Connect the Pi
interfaces as shown below and bring them up at the listed bitrates. The Pi
simulates both buses, so disconnect the vehicle network and Holley ECU
during these tests.

| Raspberry Pi | ESP-CAN-X2 | Bus | Bitrate | Pins |
|---|---|---|---|---|
| `can0` | CAN1 (TWAI) | GM HS-CAN | 500 kbps | RX GPIO6, TX GPIO7 |
| `can1` | CAN2 (MCP2515) | Holley EFI | 1 Mbps | HSPI CS GPIO10, SCK GPIO12, MOSI GPIO11, MISO GPIO13, 16 MHz MCP2515 clock |

## Command-line tests

Run the commands below from the repository root. Start with a short run of
[gateway_can_bench.py](gateway_can_bench.py):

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
| `turbolamik` | Stream V2 frame payloads and timing, GM brake and idle flags, signed torque, fallback and recovery |
| `wheel-faults` | Single-wheel invalid and reset flags, 10-bit count rollover, and axle-frame dropout. Checks that rear slip stays at 0% during a single-axle fault, goes silent after 500 ms with neither axle reporting, and resumes when the frames return. |
| `rear-slip` | Continuous output when stopped, when the rear spins with the front stopped, above 100% at a crawl, on both sides of 5 MPH, and with equal or slower rear speeds. |
| `steering-load` | Steering rate, pump flow versus RPM, invalid and missing steering, and unchanged boosted outputs |
| `gm-recovery` | Outside-air expiry and recovery at a new temperature without a burst of frames. Other outputs remain active. |

The `log-replay`, `estimator-load`, and `steering-load` scenarios use the
v1.0.6 estimator behavior, including the nominal alternator correction and
signed torque during fuel cut. The `estimator-load` scenario also requires
firmware that publishes N·m on Holley CAN Serial 2, Input #8.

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

### TurboLamik Stream V2 and GM brake

Run the TurboLamik scenario with a firmware build that has the
Stream V2 bridge and the GM Brake Sensing Module mapping:

```bash
python3 bench/gateway_can_bench.py --scenario turbolamik
```

In Flask, select **TurboLamik Stream V2 and GM brake**. The Pi simulates
Holley RPM, MAP, pedal position and coolant, as well as GM brake messages.
It checks both 8-byte standard frames (`0x600` and `0x601`) on `can1`
with the default RX base ID `0x600`. Each active phase must match the
expected payload and pass the 47–54 Hz receive-rate check.

The checks include all four brake/idle combinations, invalid and expired
`0x0F1` brake data, signed torque, the `0x8000` torque fallback, and
silence and recovery when pedal data is lost. Simulated ABS and ECM brake
flags stay asserted to verify that only `0x0F1` drives the outgoing brake bit.

#### v1.0.14 TurboLamik hardware bench results

The Raspberry Pi `turbolamik` run passed all 64 checks across 10 phases.
The 21.25-second run used 10 Hz non-wheel stimulus and a 1.25-second
warm-up. Both TurboLamik frames averaged 48.3–48.7 Hz across the active
phases, within the bench's 47–54 Hz acceptance range.

| Bench condition | `0x601` byte 5 (zero-based) | Result |
|---|---:|---|
| Idle, brake released | `08` | PASS |
| Idle, brake applied | `0C` | PASS |
| Idle, applied brake marked invalid | `08` | PASS |
| Part throttle, brake applied | `04` | PASS |
| Part throttle, brake released or expired | `00` | PASS |

The run also verified −43 N·m during fuel cut, the `0x8000` internal-torque
fallback when fuel flow was absent, and silence on both frames until pedal
data returned. All four GM outputs matched, with mean rates of 80.0 Hz
(`0x0F9`), 39.9 Hz (`0x1F5`), 2.0 Hz (`0x4C9`), and 1.0 Hz (`0x77F`).

### Horsepower and torque calculation regression

```bash
python3 bench/gateway_can_bench.py --scenario estimator-load
```

The scenario checks Input #8 (`0x1E21E002`) at approximately 50 Hz
(47–54 Hz accepted), validates positive and negative N·m against the reference
torque, and checks for silence when fuel flow expires. In Flask, select
**Horsepower and torque calculations**. The regression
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

#### Input #8 torque in N·m bench results

The Raspberry Pi passed the 29.25-second `estimator-load` run at 10 Hz
stimulus with a 1.25-second warm-up. Holley CAN Serial 2, Input #8
(`0x1E21E002`) matched all 791 frames across the 13 active phases.
Mean receive rates were 50.1–50.7 Hz, with median gaps of 19.8–20.0 ms.

| Test phase | Observed Input #8 (N·m) | Matching frames | Mean rate |
|---|---:|---:|---:|
| Boost with A/C on | 1,249.12 | 60 / 60 | 50.1 Hz |
| A/C on at higher RPM | −1.71 | 61 / 61 | 50.6 Hz |
| Pumping loss exceeds gross power | −35.94 | 61 / 61 | 50.6 Hz |
| Fuel cut with valid zero flow | −43.16 | 61 / 61 | 50.7 Hz |
| Fuel-flow signal absent | Expected silence | 0 frames | — |
| Fuel flow restored at cruise | 37.24 | 60 / 60 | 50.3 Hz |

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

### Firmware module refactor 30-second bench run

The Raspberry Pi steady test passed all 17 output checks on the v1.0.11
firmware refactor. The run used 10 Hz non-wheel stimulus and a 1.25-second
warm-up. All received frames matched their normal payload or value
tolerance, including the four wheel speeds and rear slip. The bench's
isolated-deviation allowance was unused.

```bash
python3 bench/gateway_can_bench.py --seconds 30 --stimulus-hz 10
```

| Output | Median receive gap | Mean receive rate | Matching frames |
|---|---:|---:|---:|
| GM `0x0F9` shaft speed and torque ratio | 12.5 ms | 80.0 Hz | 2,300 / 2,300 |
| GM `0x1F5` gear and converter | 25.1 ms | 39.6 Hz | 1,139 / 1,139 |
| GM `0x4C9` transmission temperature | 500.0 ms | 2.0 Hz | 58 / 58 |
| GM `0x77F` diagnostics | 1,000.0 ms | 1.0 Hz | 28 / 28 |
| All 13 Holley outputs | 19.8–19.9 ms | 50.6 Hz per ID | Every frame matched |

The firmware retains the GM timing and 19 ms minimum spacing for the Holley
outputs checked in this run. The final wheel readings were 29.75 MPH front
and 32.92 MPH rear, with 10.68% rear slip.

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

## Manual CAN frame check

With an ACK-capable CAN interface on each bus, send standard `0x3D1` with
payload `00 00 00 00 20` on CAN1. Expect extended `0x1E206001` with payload
`3F 80 00 00` on CAN2. Send extended `0x1E4FD001` with payload
`40 40 00 00` on CAN2. Expect the [forward-gear 3 frame](../README.md#can2-holley-to-can1-gm) on CAN1.

For steering, inject standard `0x1E5` with the following CAN1 payloads and
check extended `0x1E216001` (DLC 4) on CAN2. Verify the signed value in
the dashboard and the Holley input.

| CAN1 payload | Angle | CAN2 payload |
|---|---|---|
| `40 05 A0 00 00 00 00 00` | +90° | `42 B4 00 00` |
| `40 FA 60 00 00 00 00 00` | −90° | `C2 B4 00 00` |
| `C0 05 A0 00 00 00 00 00` | Invalid | No steering frame |
| `40 05` | Truncated | No steering frame |

### Early build verification

Build verification was attempted with Arduino ESP32 core 3.3.12. Windows
returned an Illegal System DLL Relocation error while launching the ESP32-S3
compiler. Arduino IDE Verify and hardware tests are still pending.

The Wi-Fi update's browser script passed checks for parameter rendering, pending
status, waiting for initial data, stale data, and loss of connection using
simulated data. A new build attempt reached the same compiler launch error.
Wi-Fi connections and CAN behavior still need testing on the physical board.
