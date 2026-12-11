#!/usr/bin/env python3
"""Exercise the E38/Holley gateway on an isolated two-bus SocketCAN bench."""

import argparse
from collections import Counter
from contextlib import ExitStack
from dataclasses import dataclass, field
import errno
import math
import selectors
import socket
import statistics
import struct
import sys
import time


CAN_FRAME = struct.Struct("=IB3x8s")
CAN_EFF_FLAG = 0x80000000
CAN_RTR_OR_ERR = 0x60000000
CAN_ID_MASK = 0x1FFFFFFF
AF_CAN = getattr(socket, "AF_CAN", 29)
CAN_RAW = getattr(socket, "CAN_RAW", 1)
WARMUP_SECONDS = 1.25
HOLLEY_RATE_BOUNDS = (47.0, 54.0)
GM_STEERING_ID = 0x1E5
HOLLEY_STEERING_ID = 0x1E216001
GM_GENERATOR_STATUS_ID = 0x1C3
HOLLEY_GENERATOR_CURRENT_ID = 0x1E216002
GM_AC_INDICATOR_ID = 0x3D1
GM_AC_PRESSURE_ID = 0x3F9
HOLLEY_AC_INDICATOR_ID = 0x1E206001
HOLLEY_AC_PRESSURE_ID = 0x1E20A001
ENGINE_RPM_ID = 0x1E005000
AVERAGE_AFR_ID = 0x1E021000
FUEL_FLOW_ID = 0x1E045000
MAP_ID = 0x1E071000
BARO_ID = 0x1E081000
FLEX_FUEL_ID = 0x1E4AD000
FLEX_FUEL_PERCENT = 80
POWER_OUTPUT_IDS = (0x1E21A001, 0x1E21E001)
STATUS_SETTLE_SECONDS = 0.8
PHASE_MIN_SECONDS = 2.0
TRANSMISSION_SETTLE_SECONDS = 0.3
SHIFT_CAPTURE_SECONDS = 0.6
SHIFT_HOLD_MIN_SECONDS = 0.498  # Allow 2 ms for millisecond clock granularity and drift.
SHIFT_HOLD_MAX_SECONDS = 0.550  # Allow the next 0x0F9 tick plus bench scheduling latency.
SHIFT_FRAME_GAP_MAX_SECONDS = 0.040
THIRD_LOCKED_SHAFT = "02 1B 40 16 42 00 00 00"
FOURTH_LOCKED_SHAFT = "01 AB 40 1C 1F 00 00 00"
THIRD_INVALID_SHAFT = "80 00 40 16 42 00 00 00"
PARK_ID = 0x1E52D000
GEAR_ID = 0x1E4FD000
CONVERTER_SLIP_ID = 0x1E515000
SHAFT_STATUS_ID = 0x0F9
GEAR_STATUS_ID = 0x1F5
CONVERTER_PRESSURE_ID = 0x1E521000
OUTSIDE_AIR_ID = 0x3F1
OUTSIDE_AIR_OUTPUT = 0x1E212001
FRONT_WHEEL_ID = 0x0C5
REAR_WHEEL_ID = 0x0C1
FRONT_COUNTS_PER_MILE = 34762.31
REAR_COUNTS_PER_MILE = 20225.35
WHEEL_OUTPUTS = (0x1E202002, 0x1E206002, 0x1E20A002, 0x1E20E002)
REAR_SLIP_OUTPUT = 0x1E212002
WHEEL_INVALID = 0x04
WHEEL_RESET = 0x08
WHEEL_SETTLE_SECONDS = 0.45
AIR_SETTLE_SECONDS = 0.9

# Only Flex Fuel changes during this scenario. None omits that input entirely.
STATUS_PHASES = (
    ("Accept status 0", 0, True),
    ("Accept status 21", 21, True),
    ("Accept status 23", 23, True),
    ("Accept status 33", 33, True),
    ("Reject status 1", 1, False),
    ("Recover with status 23", 23, True),
    ("Reject status 20", 20, False),
    ("Recover with status 21", 21, True),
    ("Reject status 32", 32, False),
    ("Recover with status 0", 0, True),
    ("Flex Fuel absent", None, False),
    ("Recover after dropout", 23, True),
)
# Hold Input #30 at 3,000 RPM. Keep apply pressure positive to verify that
# fresh slip takes precedence. Each vector contains the complete GM payloads.
# Columns: label, park flag, actual gear, slip %, 0x1F5, 0x0F9.
TRANSMISSION_PHASES = (
    ("Park", 1, 0, 2.5, "0F 0F 00 01 00 00 00 00", "00 00 40 00 00 00 00 00"),
    ("Neutral", 0, 0, 2.5, "0D 0D 00 03 00 00 00 00", "00 00 40 00 00 00 00 00"),
    ("Reverse", 0, -1, 2.5, "0E 0E 00 02 00 00 02 00", "80 00 40 0E 22 00 00 00"),
    ("Third gear, unlocked", 0, 3, 8, "03 03 00 04 00 00 03 00", THIRD_INVALID_SHAFT),
    ("3–4 shift, converter still unlocked", 0, 4, 8,
     "04 04 00 04 00 00 03 00", "80 00 40 1C 1F 00 00 00"),
    ("Fourth gear, locked", 0, 4, 2.5, "64 04 00 04 00 00 03 00", FOURTH_LOCKED_SHAFT),
    ("4–3 shift with converter locked", 0, 3, 2.5, "63 03 00 04 00 00 03 00", THIRD_LOCKED_SHAFT),
)
# Fresh slip takes precedence over pressure. When slip is absent for 500 ms,
# positive pressure supplies lock state. Each phase holds third gear.
CONVERTER_PHASES = (
    ("Slip at 5.0%, no pressure", 5.0, 0, True),
    ("Slip at 5.01%, positive pressure", 5.01, 40, False),
    ("Slip stale, positive pressure", None, 40, True),
    ("Slip stale, no pressure", None, 0, False),
    ("Slip returns at 5.0%, no pressure", 5.0, 0, True),
)
# Each entry specifies the rear-left status flag and whether the front frame is absent.
# A None rear flag omits the rear frame.
WHEEL_FAULT_PHASES = (
    ("Rear-left sensor invalid", WHEEL_INVALID, False),
    ("Recover after invalid sensor", 0, False),
    ("Rear-left counter reset", WHEEL_RESET, False),
    ("Recover after counter reset", 0, False),
    ("Rear axle frame absent", None, False),
    ("Recover after axle frame dropout", 0, False),
    ("Both GM wheel frames absent", None, True),
    ("Recover after both axle frames return", 0, False),
    ("Rear-left 10-bit counter rollover", 0, False),
)
SLIP_PHASES = (
    ("Equal axle speeds", 30, 30, 0, 5),
    ("Rear slower", 30, 27, 0, 0.01),
    ("Rear faster", 30, 33, 10, 7),
    ("Stopped", 0, 0, 0, 0.01),
    ("Front below minimum reference", 4.4, 8.4, 0, 0.01),
    ("Front above minimum reference", 5.6, 8.4, 50, 35),
)
AIR_PHASES = (
    ("Outside air at 68 F", bytes.fromhex("00 00 00 00 00 00 00 78"), 68),
    ("Outside-air source absent", None, None),
    ("Outside air restored at 86 F", bytes.fromhex("00 00 00 00 00 00 00 8C"), 86),
)
# Columns: phase, MAP kPa, RPM, fuel lb/hr, A/C command, pressure byte,
# invalid-pressure flag, expected lb-ft and hp. A None command or pressure
# omits that GM frame. A None MAP selects the original boosted Holley input.
ESTIMATOR_LOAD_PHASES = (
    ("Boosted estimate with A/C on", None, None, None, 1, 119, False, 921.30, 1208.11),
    ("Cruise with A/C off", 36.4, 1670, 11.14, 0, 119, False, 32.18, 10.23),
    ("Cruise with A/C on", 36.4, 1670, 11.14, 1, 119, False, 21.65, 6.88),
    ("A/C on at lower high-side pressure", 36.4, 1670, 11.14, 1, 70, False, 26.56, 8.45),
    ("A/C on at higher RPM", 36.4, 2505, 11.14, 1, 119, False, 1.88, 0.90),
    ("A/C correction tapers near baro", 93.5, 1670, 11.14, 1, 119, False, 51.85, 16.49),
    ("Atmospheric MAP with A/C on", 98.5, 1670, 11.14, 1, 119, False, 59.30, 18.86),
    ("Cruise with A/C command absent", 36.4, 1670, 11.14, None, 119, False, 32.18, 10.23),
    ("Cruise with A/C pressure absent", 36.4, 1670, 11.14, 1, None, False, 32.18, 10.23),
    ("Cruise with A/C pressure invalid", 36.4, 1670, 11.14, 1, 119, True, 32.18, 10.23),
    ("Pumping loss exceeds gross power", 36.4, 1670, 1.0, 0, 119, False, -21.79, 0),
)
GENERATOR_CURRENT_PHASES = (
    ("Generator current at zero", 0, 0),
    ("Generator current at 48 A", 48, 48),
    ("Generator current at the 127 A limit", 127, 127),
    ("Generator status absent", None, None),
    ("Generator status returns", 48, 48),
    ("GM marks generator current invalid", 0xB0, None),
    ("Valid zero returns", 0, 0),
)
# Columns: label, MAP kPa, RPM, steering rate in degrees/sec, angle status,
# expected lb-ft and hp. A None MAP keeps the original boosted inputs.
STEERING_LOAD_PHASES = (
    ("Steering held at 90 degrees", 36.4, 1670, 0, "valid", 32.18, 10.23),
    ("Steering left at 90 degrees/sec", 36.4, 1670, -90, "valid", 29.58, 9.41),
    ("Steering right at 90 degrees/sec", 36.4, 1670, 90, "valid", 29.58, 9.41),
    ("Fast steering below rated pump flow", 36.4, 600, 240, "valid", 127.09, 14.52),
    ("Steering correction tapers near baro", 93.5, 1670, 180, "valid", 54.52, 17.34),
    ("Steering under boost", None, None, 180, "valid", 921.30, 1208.11),
    ("Steering frame absent", 36.4, 1670, 0, "absent", 32.18, 10.23),
    ("Steering frame invalid", 36.4, 1670, 180, "invalid", 32.18, 10.23),
)
SCENARIO_PHASE_COUNTS = {
    "status": len(STATUS_PHASES),
    "estimator-load": len(ESTIMATOR_LOAD_PHASES),
    "generator-current": len(GENERATOR_CURRENT_PHASES),
    "steering-load": len(STEERING_LOAD_PHASES),
    "transmission": len(TRANSMISSION_PHASES),
    "converter": len(CONVERTER_PHASES),
    "wheel-faults": len(WHEEL_FAULT_PHASES),
    "rear-slip": len(SLIP_PHASES),
    "gm-recovery": len(AIR_PHASES),
}
SCENARIO_MIN_SECONDS = {"steady": 4.0, **{
    name: WARMUP_SECONDS + PHASE_MIN_SECONDS * count
    for name, count in SCENARIO_PHASE_COUNTS.items()
}}


def frame_bytes(can_id, payload, extended=False):
    """Pack Linux's classic SocketCAN struct can_frame."""
    return CAN_FRAME.pack(can_id | (CAN_EFF_FLAG if extended else 0), len(payload), payload)


def holley_value(value, status=0):
    return struct.pack(">f3xB", value, status)


def wheel_packet(mph, counts_per_mile, elapsed, sequence, start_count=0, fault_flags=0):
    # The gateway measures elapsed time on receipt; the simulated timestamp
    # here uses an arbitrary 4 us tick and is not a vehicle calibration.
    total = int(mph * counts_per_mile * elapsed / 3600)
    ticks = int(total * 3600 / (mph * counts_per_mile) / 0.000004) if mph else 0
    flags = ((ticks >> 16) & 3) << 6 | (sequence & 3) << 4 | fault_flags
    return struct.pack(">HH", (flags << 8) | ((total + start_count) & 1023), ticks & 65535)


def generator_status_frame(current_byte):
    # Preserve the capture's torque bytes and clear the generator control flag.
    return bytes.fromhex("07 F3 07 07 00") + bytes([current_byte, 0, 0])


def input_schedule(stimulus_hz=10.0):
    """Return (bus, ID, period, start offset, payload function) entries."""
    gm_inputs = [
        (0x4D1, bytes.fromhex("00 00 00 80 00 80 00 00")),
        (GM_AC_INDICATOR_ID, bytes.fromhex("00 00 00 00 20 00 00 00")),
        (GM_AC_PRESSURE_ID, bytes.fromhex("00 00 00 00 00 00 00 32")),
        (OUTSIDE_AIR_ID, bytes.fromhex("00 00 00 00 00 00 00 78")),
        (GM_STEERING_ID, bytes.fromhex("40 FA 60 00 00 00 00 00")),
        (GM_GENERATOR_STATUS_ID, generator_status_frame(48)),
    ]
    holley_inputs = [
        (ENGINE_RPM_ID, 6887, 0),    # Engine RPM
        (AVERAGE_AFR_ID, 12.2, 0),  # Gasoline-scale measured AFR
        (FUEL_FLOW_ID, 845.8, 0),  # Fuel flow
        (MAP_ID, 183.3336, 0),
        (BARO_ID, 101.3529, 0),
        (FLEX_FUEL_ID, FLEX_FUEL_PERCENT, 23),
        (0x1E079000, 125, 0),    # Post-rotor MAT
        (PARK_ID, 0, 0),      # Park off
        (GEAR_ID, 3, 0),      # Actual gear 3
        (0x1E4F9000, 17, 0),     # Input #21, fluid temp in Celsius
        (CONVERTER_SLIP_ID, 2.5, 0),    # Input #28, converter slip %
        (0x1E51D000, 3000, 0),   # Input #30, shaft RPM
        (CONVERTER_PRESSURE_ID, 40, 0),     # Input #31, converter apply pressure %
    ]

    stimulus_period = 1.0 / stimulus_hz
    entries = [
        (0, can_id, stimulus_period, 0.003 + i * 0.017, lambda t, n, p=payload: p)
        for i, (can_id, payload) in enumerate(gm_inputs)
    ]
    entries.extend(
        (1, can_id, stimulus_period, 0.002 + i * 0.007,
         lambda t, n, p=holley_value(value, status): p)
        for i, (can_id, value, status) in enumerate(holley_inputs)
    )
    # Simulate 30 MPH front and 33 MPH rear, which gives 10% rear slip.
    entries.extend(
        (0, can_id, 0.010, offset,
         lambda t, n, mph=mph, scale=scale: wheel_packet(mph, scale, t, n) * 2)
        for can_id, offset, mph, scale in (
            (REAR_WHEEL_ID, 0.000, 33, REAR_COUNTS_PER_MILE),
            (FRONT_WHEEL_ID, 0.005, 30, FRONT_COUNTS_PER_MILE),
        )
    )
    return entries


@dataclass
class Check:
    label: str
    expected: object
    tolerance: float = 0.0
    rate_bounds: tuple = HOLLEY_RATE_BOUNDS
    expect_silence: bool = False
    count: int = 0
    matches: int = 0
    last: object = None
    previous_time: float = None
    intervals: list = field(default_factory=list)
    mismatches: Counter = field(default_factory=Counter)
    first_mismatch_time: float = None

    def observe(self, payload, now):
        self.count += 1
        if self.expect_silence:
            return
        if self.previous_time is not None:
            self.intervals.append(now - self.previous_time)
        self.previous_time = now

        if isinstance(self.expected, bytes):
            self.last = payload
            match = payload == self.expected
        elif len(payload) == 4:
            self.last = struct.unpack(">f", payload)[0]
            match = math.isclose(self.last, self.expected, rel_tol=0, abs_tol=self.tolerance)
        else:
            self.last = payload
            match = False
        self.matches += match
        if not match:
            self.mismatches[payload] += 1
            if self.first_mismatch_time is None:
                self.first_mismatch_time = now

    def print_result(self, observation_seconds):
        if self.expect_silence:
            passed = self.count == 0
            result = "PASS" if passed else "FAIL"
            print(f"{result} {self.label:30s} {self.count} frames (expected silence)")
            return passed

        low, high = self.rate_bounds
        # Allow one frame of uncertainty at the edges of the observation window.
        timing_ok = low * observation_seconds - 1 <= self.count <= high * observation_seconds + 1
        passed = self.count > 0 and self.count == self.matches and timing_ok
        result = "PASS" if passed else "FAIL"
        rate = ""
        if self.intervals:
            gap = statistics.median(self.intervals)
            span = sum(self.intervals)
            mean_rate = f", mean {len(self.intervals) / span:.1f} Hz" if span > 0 else ""
            rate = f", median gap {gap * 1000:.1f} ms{mean_rate}"
        if self.last is None:
            print(f"{result} {self.label:30s} no frame received")
        else:
            pretty = lambda x: x.hex(" ").upper() if isinstance(x, bytes) else f"{x:.2f}"
            print(f"{result} {self.label:30s} got {pretty(self.last)} "
                  f"(expected {pretty(self.expected)}; {self.matches}/{self.count} matched{rate})")
            if self.mismatches:
                print(f"     First mismatch at +{self.first_mismatch_time:.3f}s.")
                for payload, count in self.mismatches.most_common(8):
                    message = payload.hex(" ").upper() or "(empty)"
                    print(f"     Unexpected [{len(payload)}] {message} × {count}")
                if len(self.mismatches) > 8:
                    print(f"     {len(self.mismatches) - 8} other unexpected payload variants")
        if not timing_ok:
            observed_rate = self.count / observation_seconds
            print(f"     Timing: {self.count} frames in {observation_seconds:.2f}s "
                  f"({observed_rate:.1f} Hz; expected {low:g}–{high:g} Hz, ±1 frame)")
        return passed


def expected_outputs():
    # Keys are (bus, raw SocketCAN ID including the extended-frame flag).
    gm = {
        SHAFT_STATUS_ID: Check("GM 0F9 shaft RPM and ratio", bytes.fromhex(THIRD_LOCKED_SHAFT),
                     rate_bounds=(77, 83)),
        GEAR_STATUS_ID: Check("GM 1F5 gear and converter", bytes.fromhex("63 03 00 04 00 00 03 00"),
                     rate_bounds=(38, 42)),
        0x4C9: Check("GM 4C9 transmission temp", bytes.fromhex("40 39 00 00"),
                     rate_bounds=(1.8, 2.2)),
        0x77F: Check("GM 77F diagnostics", bytes.fromhex("00 18 00 00 00 00 00"),
                     rate_bounds=(0.9, 1.1)),
    }
    holley = {
        0x1E202001: Check("Holley fuel level (%)", 50.1961, 0.02),
        HOLLEY_AC_INDICATOR_ID: Check("Holley A/C command", 1, 0.001),
        HOLLEY_AC_PRESSURE_ID: Check("Holley A/C pressure (psi)", 101.5228, 0.02),
        0x1E20E001: Check("Holley reduced power", 1, 0.001),
        OUTSIDE_AIR_OUTPUT: Check("Holley outside air (F)", 68, 0.02),
        HOLLEY_STEERING_ID: Check("Holley steering angle (deg)", -90, 0.02),
        POWER_OUTPUT_IDS[0]: Check("Holley torque (lb-ft)", 921.30, 0.5),
        POWER_OUTPUT_IDS[1]: Check("Holley horsepower", 1208.11, 0.5),
        WHEEL_OUTPUTS[0]: Check("Holley left front (MPH)", 30, 2),
        WHEEL_OUTPUTS[1]: Check("Holley right front (MPH)", 30, 2),
        WHEEL_OUTPUTS[2]: Check("Holley left rear (MPH)", 33, 2),
        WHEEL_OUTPUTS[3]: Check("Holley right rear (MPH)", 33, 2),
        REAR_SLIP_OUTPUT: Check("Holley rear slip (%)", 10, 7),
        HOLLEY_GENERATOR_CURRENT_ID: Check("Holley generator current (A)", 48),
    }
    return {(0, i): check for i, check in gm.items()} | {
        (1, i | CAN_EFF_FLAG): check for i, check in holley.items()
    }


@dataclass
class Phase:
    label: str
    inputs: dict
    checks: dict
    settle_seconds: float
    probe_source: tuple = None
    probe: object = None


@dataclass
class ShiftHoldCheck:
    sent_at: float = None
    frames: list = field(default_factory=list)

    def observe(self, key, payload, stamp):
        if key != (0, SHAFT_STATUS_ID):
            return
        if self.sent_at is not None and 0 <= stamp - self.sent_at < SHIFT_CAPTURE_SECONDS:
            self.frames.append((stamp - self.sent_at, payload))

    def print_result(self):
        previous = bytes.fromhex(FOURTH_LOCKED_SHAFT)
        held = bytes.fromhex(THIRD_INVALID_SHAFT)
        restored = bytes.fromhex(THIRD_LOCKED_SHAFT)
        invalid_times = []
        restored_at = None
        problems = []
        for elapsed, payload in self.frames:
            if payload == held and restored_at is None:
                invalid_times.append(elapsed)
            elif payload == restored:
                if restored_at is None:
                    restored_at = elapsed
            elif payload != previous or elapsed > 0.050 or invalid_times or restored_at is not None:
                problems.append(f"unexpected {payload.hex(' ').upper()} at {elapsed * 1000:.1f} ms")
                break

        if self.sent_at is None:
            problems.append("no new-gear stimulus was sent")
        if not invalid_times or invalid_times[0] > 0.050:
            problems.append("no invalid third-gear frame within 50 ms")
        if restored_at is None:
            problems.append("valid third-gear ratio never restored within the capture window")
        elif not SHIFT_HOLD_MIN_SECONDS <= restored_at <= SHIFT_HOLD_MAX_SECONDS:
            problems.append(f"valid third-gear ratio appeared at {restored_at * 1000:.1f} ms "
                            "(expected 498–550 ms)")
        if invalid_times:
            times = invalid_times + ([restored_at] if restored_at is not None else [])
            if any(second - first > SHIFT_FRAME_GAP_MAX_SECONDS
                   for first, second in zip(times, times[1:])):
                problems.append("gap over 40 ms while observing the hold")

        if problems:
            print("FAIL GM 0F9 locked-shift hold")
            for problem in problems:
                print(f"     {problem}")
        else:
            print(f"PASS GM 0F9 locked-shift hold        {len(invalid_times)} invalid frames; "
                  f"valid ratio restored at {restored_at * 1000:.1f} ms")
        return not problems


@dataclass
class RecoveryCheck:
    """Check the first live frames before the ordinary phase checks begin."""

    label: str
    outputs: dict
    earliest: float
    latest: float
    minimum_gap: float = 0.0
    zero_until_recovered: tuple = None
    sent_at: float = None
    frames: dict = field(default_factory=dict)

    def observe(self, key, payload, stamp):
        if self.sent_at is not None and key in self.outputs:
            elapsed = stamp - self.sent_at
            if 0 <= elapsed <= self.latest + 0.10:
                self.frames.setdefault(key, []).append((elapsed, payload))

    def print_result(self):
        problems = []
        timings = []
        for key, (expected, tolerance) in self.outputs.items():
            can_id = key[1] & CAN_ID_MASK
            frames = self.frames.get(key, [])
            if not frames:
                problems.append(f"{can_id:X}: no recovery frames")
                continue
            first = None
            first_zero = None
            last_zero = None
            for stamp, payload in frames:
                value = struct.unpack(">f", payload)[0] if len(payload) == 4 else math.nan
                if math.isclose(value, expected, abs_tol=tolerance, rel_tol=0):
                    if first is None:
                        first = stamp
                elif key == self.zero_until_recovered and first is None and value == 0:
                    if first_zero is None:
                        first_zero = stamp
                    last_zero = stamp
                else:
                    problems.append(f"{can_id:X}: unexpected recovery payload")
                    break
            if first is not None:
                timings.append(f"{can_id:X} at {first * 1000:.1f} ms")
            if first is None or not self.earliest <= first <= self.latest:
                problems.append(f"{can_id:X}: first frame outside the recovery window")
            if key == self.zero_until_recovered and (
                first_zero is None or first_zero > 0.050 or last_zero < self.earliest - 0.050
                or any(following[0] - previous[0] > 0.050
                       for previous, following in zip(frames, frames[1:]))
            ):
                problems.append(f"{can_id:X}: zero-slip output did not continue during wheel recovery")
            if any(following[0] - previous[0] < self.minimum_gap
                   for previous, following in zip(frames, frames[1:])):
                problems.append(f"{can_id:X}: recovery frame burst")
        print(f"{'FAIL' if problems else 'PASS'} {self.label:30s} {', '.join(timings)}")
        for problem in problems:
            print(f"     {problem}")
        return not problems


@dataclass
class WheelSlipTimeoutCheck:
    """Observe the transition from zero slip to silence during a complete dropout."""

    phase_start: float
    samples: list = field(default_factory=list)

    def observe(self, key, payload, stamp):
        elapsed = stamp - self.phase_start
        if key == holley_key(REAR_SLIP_OUTPUT) and elapsed >= 0.150:
            # Allow the previous 100 ms wheel window and queued output to expire first.
            zero_slip = len(payload) == 4 and struct.unpack(">f", payload)[0] == 0.0
            self.samples.append((elapsed, zero_slip))

    def print_result(self):
        problems = []
        if not self.samples:
            problems.append("No zero-slip frames observed before the 500 ms timeout.")
        else:
            first = self.samples[0][0]
            last = self.samples[-1][0]
            # The last input may precede the phase boundary by one 10 ms tick,
            # and the last output may precede the timeout by one 19 ms tick.
            if last < 0.465 or last > 0.525:
                problems.append(f"Last slip frame at {last * 1000:.1f} ms "
                                "(expected 465–525 ms after dropout began).")
            if first > 0.200 or any(current[0] - previous[0] > 0.055
                                    for previous, current in zip(self.samples, self.samples[1:])):
                problems.append("Zero-slip publication paused before the timeout.")
            if not all(zero for _, zero in self.samples):
                problems.append("Nonzero or malformed slip data sent after wheel readings went stale.")
        result = "FAIL" if problems else "PASS"
        details = f"last frame at {self.samples[-1][0] * 1000:.1f} ms" if self.samples else "no frames"
        print(f"{result} {'Holley rear-slip timeout':30s} {details}")
        for problem in problems:
            print(f"     {problem}")
        return not problems


def holley_key(can_id):
    return 1, can_id | CAN_EFF_FLAG


def phase_checks(checks, outputs):
    result = {}
    for key, (value, tolerance) in outputs.items():
        baseline = checks[key]
        result[key] = Check(baseline.label, value, tolerance, baseline.rate_bounds,
                            expect_silence=value is None)
    return result


def transmission_outputs(gear, shaft):
    return {(0, GEAR_STATUS_ID): (bytes.fromhex(gear), 0),
            (0, SHAFT_STATUS_ID): (bytes.fromhex(shaft), 0)}


def transmission_phases(checks, stimulus_hz):
    phases = []
    for label, park, gear, slip, gear_payload, shaft_payload in TRANSMISSION_PHASES:
        inputs = {holley_key(PARK_ID): holley_value(park),
                  holley_key(GEAR_ID): holley_value(gear),
                  holley_key(CONVERTER_SLIP_ID): holley_value(slip)}
        phases.append(Phase(label, inputs,
                            phase_checks(checks, transmission_outputs(gear_payload, shaft_payload)),
                            TRANSMISSION_SETTLE_SECONDS))
    final_shift = phases[-1]
    final_shift.settle_seconds = SHIFT_CAPTURE_SECONDS + 1.0 / stimulus_hz
    final_shift.probe_source = holley_key(GEAR_ID)
    final_shift.probe = ShiftHoldCheck()
    return phases


def converter_phases(checks):
    phases = []
    for label, slip, pressure, locked in CONVERTER_PHASES:
        inputs = {holley_key(CONVERTER_SLIP_ID): None if slip is None else holley_value(slip),
                  holley_key(CONVERTER_PRESSURE_ID): holley_value(pressure)}
        outputs = transmission_outputs(
            "63 03 00 04 00 00 03 00" if locked else "03 03 00 04 00 00 03 00",
            THIRD_LOCKED_SHAFT if locked else THIRD_INVALID_SHAFT,
        )
        phases.append(Phase(label, inputs, phase_checks(checks, outputs), STATUS_SETTLE_SECONDS))
    return phases


def wheel_fault_phases(checks, phase_seconds):
    front_left, front_right, rear_left, rear_right = map(holley_key, WHEEL_OUTPUTS)
    slip = holley_key(REAR_SLIP_OUTPUT)
    phases = []
    rollover_at = WARMUP_SECONDS + (len(WHEEL_FAULT_PHASES) - 0.5) * phase_seconds
    rollover_bias = -int(33 * REAR_COUNTS_PER_MILE * rollover_at / 3600)

    def rear_packet(elapsed, sequence, fault, bias=0):
        left = wheel_packet(33, REAR_COUNTS_PER_MILE, elapsed, sequence, bias, fault)
        right = wheel_packet(33, REAR_COUNTS_PER_MILE, elapsed, sequence)
        return left + right

    for index, (label, fault, front_absent) in enumerate(WHEEL_FAULT_PHASES):
        if fault is None:
            payload = None
        else:
            payload = lambda t, n, fault=fault: rear_packet(t, n, fault, rollover_bias)
        inputs = {(0, REAR_WHEEL_ID): payload}
        front_speed = None if front_absent else 30
        outputs = {front_left: (front_speed, 2), front_right: (front_speed, 2),
                   rear_left: (None if fault != 0 else 33, 2),
                   rear_right: (None if fault is None else 33, 2),
                   slip: (0, 0.01) if fault != 0 else (10, 7)}
        settling = WHEEL_SETTLE_SECONDS
        if front_absent:
            inputs[(0, FRONT_WHEEL_ID)] = None
            outputs[slip] = (None, 0)
            settling = 0.650

        phase = Phase(label, inputs, phase_checks(checks, outputs), settling)
        if front_absent:
            phase.probe = WheelSlipTimeoutCheck(WARMUP_SECONDS + index * phase_seconds)
        elif index and fault == 0 and WHEEL_FAULT_PHASES[index - 1][1] != 0:
            recovered = {rear_left: outputs[rear_left], slip: outputs[slip]}
            if WHEEL_FAULT_PHASES[index - 1][1] is None:
                recovered[rear_right] = outputs[rear_right]
            if WHEEL_FAULT_PHASES[index - 1][2]:
                recovered[front_left] = outputs[front_left]
                recovered[front_right] = outputs[front_right]
            phase.probe_source = (0, REAR_WHEEL_ID)
            phase.probe = RecoveryCheck("Wheel window rebuilt", recovered, 0.245, 0.400,
                                        zero_until_recovered=slip)
        phases.append(phase)
    return phases


def wheel_segment(mph, scale, phase_start, pulse_count):
    # Carry the prior phase's fractional pulse count across speed changes.
    bias = pulse_count - mph * scale * phase_start / 3600

    def payload(elapsed, sequence):
        total = int(mph * scale * elapsed / 3600 + bias)
        nominal = int(mph * scale * elapsed / 3600)
        return wheel_packet(mph, scale, elapsed, sequence, total - nominal) * 2

    return payload


def rear_slip_phases(checks, phase_seconds):
    phases = []
    front_counts = 30 * FRONT_COUNTS_PER_MILE * WARMUP_SECONDS / 3600
    rear_counts = 33 * REAR_COUNTS_PER_MILE * WARMUP_SECONDS / 3600
    for index, (label, front, rear, slip, tolerance) in enumerate(SLIP_PHASES):
        phase_start = WARMUP_SECONDS + index * phase_seconds
        inputs = {
            (0, FRONT_WHEEL_ID): wheel_segment(front, FRONT_COUNTS_PER_MILE, phase_start, front_counts),
            (0, REAR_WHEEL_ID): wheel_segment(rear, REAR_COUNTS_PER_MILE, phase_start, rear_counts),
        }
        front_counts += front * FRONT_COUNTS_PER_MILE * phase_seconds / 3600
        rear_counts += rear * REAR_COUNTS_PER_MILE * phase_seconds / 3600
        outputs = {holley_key(can_id): (mph, 2)
                   for can_id, mph in zip(WHEEL_OUTPUTS, (front, front, rear, rear))}
        outputs[holley_key(REAR_SLIP_OUTPUT)] = (slip, tolerance)
        phases.append(Phase(label, inputs, phase_checks(checks, outputs), WHEEL_SETTLE_SECONDS))
    return phases


def gm_recovery_phases(checks):
    output = holley_key(OUTSIDE_AIR_OUTPUT)
    source = (0, OUTSIDE_AIR_ID)
    phases = [
        Phase(label, {source: payload}, phase_checks(checks, {output: (value, 0.02)}),
              AIR_SETTLE_SECONDS)
        for label, payload, value in AIR_PHASES
    ]
    phases[-1].probe_source = source
    phases[-1].probe = RecoveryCheck("Outside-air source recovered", {output: (86, 0.02)},
                                    0, 0.125, minimum_gap=0.014)
    return phases


def estimator_load_phases(checks):
    torque, power = map(holley_key, POWER_OUTPUT_IDS)
    indicator = holley_key(HOLLEY_AC_INDICATOR_ID)
    pressure = holley_key(HOLLEY_AC_PRESSURE_ID)
    cruise = {holley_key(can_id): holley_value(value) for can_id, value in (
        (AVERAGE_AFR_ID, 13.41), (BARO_ID, 98.5), (FLEX_FUEL_ID, 79.22),
    )}
    phases = []
    for label, map_kpa, rpm, flow, command, raw_pressure, invalid, lbft, hp in ESTIMATOR_LOAD_PHASES:
        command_frame = None if command is None else bytes(4) + bytes([command << 5]) + bytes(3)
        pressure_frame = (None if raw_pressure is None else
                          bytes([0x02 if invalid else 0]) + bytes(6) + bytes([raw_pressure]))
        pressure_psi = None if raw_pressure is None else raw_pressure * 14 / 6.895
        inputs = {(0, GM_AC_INDICATOR_ID): command_frame, (0, GM_AC_PRESSURE_ID): pressure_frame}
        if map_kpa is not None:
            inputs.update(cruise)
            inputs[holley_key(MAP_ID)] = holley_value(map_kpa)
            inputs[holley_key(ENGINE_RPM_ID)] = holley_value(rpm)
            inputs[holley_key(FUEL_FLOW_ID)] = holley_value(flow)
        expected = {torque: (lbft, 0.10), power: (hp, 0.05 if hp > 0 else 0),
                    indicator: (command, 0.001), pressure: (pressure_psi, 0.02)}
        phases.append(Phase(label, inputs, phase_checks(checks, expected), STATUS_SETTLE_SECONDS))
    return phases


def steering_stimulus(rate, stamp_hz, valid):
    flag = 0x40 if valid else 0xC0
    if rate == 0:
        return struct.pack(">Bh5x", flag, 90 * 16)

    step_deg = abs(rate) / stamp_hz
    half_span = int(500 / step_deg)
    direction = 1 if rate > 0 else -1

    def payload_at(_, seq):
        # Reverse at discrete sample boundaries so long runs stay in range.
        position = half_span - abs(seq % (4 * half_span) - 2 * half_span)
        return struct.pack(">Bh5x", flag, round(direction * position * step_deg * 16))

    return payload_at


def steering_load_phases(checks, stimulus_hz):
    torque, power = map(holley_key, POWER_OUTPUT_IDS)
    steering = holley_key(HOLLEY_STEERING_ID)
    indicator = holley_key(HOLLEY_AC_INDICATOR_ID)
    cruise = {holley_key(can_id): holley_value(value) for can_id, value in (
        (AVERAGE_AFR_ID, 13.41), (FUEL_FLOW_ID, 11.14), (BARO_ID, 98.5), (FLEX_FUEL_ID, 79.22),
    )}
    phases = []
    for label, map_kpa, rpm, rate, status, lbft, hp in STEERING_LOAD_PHASES:
        payload = None if status == "absent" else steering_stimulus(rate, stimulus_hz, status == "valid")
        inputs = {(0, GM_STEERING_ID): payload, (0, GM_AC_INDICATOR_ID): bytes(8)}
        if map_kpa is not None:
            inputs.update(cruise)
            inputs[holley_key(MAP_ID)] = holley_value(map_kpa)
            inputs[holley_key(ENGINE_RPM_ID)] = holley_value(rpm)

        angle = None if status != "valid" else (0 if rate else 90)
        loss_active = map_kpa is not None and rate != 0 and status == "valid"
        expected = {torque: (lbft, 1.0 if loss_active else 0.10),
                    power: (hp, 0.12 if loss_active else 0.05),
                    steering: (angle, 500 if rate else 0.01), indicator: (0, 0.001)}
        phases.append(Phase(label, inputs, phase_checks(checks, expected), STATUS_SETTLE_SECONDS))
    return phases


def build_phases(scenario, checks, phase_seconds, stimulus_hz):
    if scenario == "status":
        source = holley_key(FLEX_FUEL_ID)
        outputs = {holley_key(can_id): checks[holley_key(can_id)].expected
                   for can_id in POWER_OUTPUT_IDS}
        phases = []
        for label, status, should_publish in STATUS_PHASES:
            inputs = {source: None if status is None else holley_value(FLEX_FUEL_PERCENT, status)}
            expected = {key: (value if should_publish else None, 0.5)
                        for key, value in outputs.items()}
            phases.append(Phase(label, inputs, phase_checks(checks, expected), STATUS_SETTLE_SECONDS))
        return phases
    if scenario == "estimator-load":
        return estimator_load_phases(checks)
    if scenario == "steering-load":
        return steering_load_phases(checks, stimulus_hz)
    if scenario == "generator-current":
        source = (0, GM_GENERATOR_STATUS_ID)
        output = holley_key(HOLLEY_GENERATOR_CURRENT_ID)
        return [
            Phase(label, {source: None if raw is None else generator_status_frame(raw)},
                  phase_checks(checks, {output: (amps, 0)}), STATUS_SETTLE_SECONDS)
            for label, raw, amps in GENERATOR_CURRENT_PHASES
        ]
    if scenario == "transmission":
        return transmission_phases(checks, stimulus_hz)
    if scenario == "converter":
        return converter_phases(checks)
    if scenario == "wheel-faults":
        return wheel_fault_phases(checks, phase_seconds)
    if scenario == "rear-slip":
        return rear_slip_phases(checks, phase_seconds)
    if scenario == "gm-recovery":
        return gm_recovery_phases(checks)
    return []


def phase_index_at(elapsed, phase_seconds, phase_count):
    index = math.floor((elapsed - WARMUP_SECONDS) / phase_seconds)
    return index if 0 <= index < phase_count else None


def run(gm_interface, holley_interface, duration, verbose, stimulus_hz=10.0, scenario="steady"):
    checks = expected_outputs()
    observation_seconds = duration - WARMUP_SECONDS
    phase_seconds = observation_seconds / SCENARIO_PHASE_COUNTS.get(scenario, 1)
    phases = build_phases(scenario, checks, phase_seconds, stimulus_hz)
    phased_outputs = {key for phase in phases for key in phase.checks}
    checks = {key: check for key, check in checks.items() if key not in phased_outputs}
    interfaces = (gm_interface, holley_interface)
    sent = [0, 0]
    drops = [0, 0]
    schedule = input_schedule(stimulus_hz)
    due = [item[3] for item in schedule]
    sequence = [0] * len(schedule)
    with ExitStack() as resources:
        poll = resources.enter_context(selectors.DefaultSelector())
        buses = []
        for bus, name in enumerate(interfaces):
            sock = resources.enter_context(socket.socket(AF_CAN, socket.SOCK_RAW, CAN_RAW))
            sock.bind((name,))
            sock.setblocking(False)
            poll.register(sock, selectors.EVENT_READ, bus)
            buses.append(sock)

        start = time.monotonic()
        print(f"Bench test: GM on {gm_interface}, Holley on {holley_interface}; "
              f"{duration:g}s total, first {WARMUP_SECONDS:g}s warm-up. "
              f"Non-wheel simulation inputs: {stimulus_hz:g} Hz. Scenario: {scenario}.")
        while True:
            elapsed = time.monotonic() - start
            if elapsed >= duration:
                break
            phase_index = phase_index_at(elapsed, phase_seconds, len(phases))
            phase = phases[phase_index] if phase_index is not None else None
            overrides = phase.inputs if phase is not None else {}
            for i, (bus, can_id, period, _, payload_at) in enumerate(schedule):
                if elapsed < due[i]:
                    continue
                sample = sequence[i]
                skipped = int((elapsed - due[i]) / period) + 1
                due[i] += skipped * period
                sequence[i] += skipped
                key = (bus, can_id | CAN_EFF_FLAG) if bus == 1 else (bus, can_id)
                stimulus = overrides.get(key, payload_at)
                if stimulus is None:
                    continue
                payload = stimulus(elapsed, sample) if callable(stimulus) else stimulus
                probe = phase.probe if phase is not None and phase.probe_source == key else None
                starts_probe = probe is not None and probe.sent_at is None
                try:
                    packet = frame_bytes(can_id, payload, extended=bus == 1)
                    if starts_probe:
                        send_stamp = time.monotonic() - start
                    buses[bus].send(packet)
                    if starts_probe:
                        probe.sent_at = send_stamp
                    sent[bus] += 1
                except OSError as error:
                    if error.errno not in (errno.EAGAIN, errno.ENOBUFS):
                        raise OSError(f"{interfaces[bus]} send failed: {error}") from error
                    drops[bus] += 1

            wait = max(0.0, min(min(due), duration) - (time.monotonic() - start))
            for event, _ in poll.select(wait):
                bus = event.data
                # Bound receive work so a busy interface can't starve the sender.
                for _ in range(64):
                    try:
                        raw = event.fileobj.recv(CAN_FRAME.size)
                    except BlockingIOError:
                        break
                    if len(raw) != CAN_FRAME.size:
                        continue
                    can_id, length, data = CAN_FRAME.unpack(raw)
                    if length > 8 or can_id & CAN_RTR_OR_ERR:
                        continue
                    stamp = time.monotonic() - start
                    key = (bus, can_id)
                    payload = data[:length]
                    check = checks.get(key)
                    receive_phase = phase_index_at(stamp, phase_seconds, len(phases))
                    if receive_phase is not None:
                        active = phases[receive_phase]
                        if active.probe is not None:
                            active.probe.observe(key, payload, stamp)
                        phase_start = WARMUP_SECONDS + receive_phase * phase_seconds
                        if stamp >= phase_start + active.settle_seconds:
                            check = active.checks.get(key, check)
                    if check is None:
                        continue
                    if verbose:
                        print(f"{stamp:8.3f} {interfaces[bus]} "
                              f"{can_id & CAN_ID_MASK:03X} [{length}] {payload.hex(' ').upper()}")
                    if WARMUP_SECONDS <= stamp < duration:
                        check.observe(payload, stamp)

    print(f"TX accepted on Pi: {gm_interface}={sent[0]}, {holley_interface}={sent[1]}")
    if any(drops):
        print(f"Pi TX queue drops: {gm_interface}={drops[0]}, {holley_interface}={drops[1]}")
    results = [check.print_result(observation_seconds) for check in checks.values()]
    for phase in phases:
        print(phase.label)
        for check in phase.checks.values():
            results.append(check.print_result(phase_seconds - phase.settle_seconds))
        if phase.probe is not None:
            results.append(phase.probe.print_result())
    return 0 if all(results) and not any(drops) else 1


def run_all(gm, holley, verbose, stimulus_hz):
    runs = [("steady", 30.0, 10.0), ("steady", 30.0, 5.0)]
    runs.extend((name, SCENARIO_MIN_SECONDS[name], stimulus_hz) for name in SCENARIO_PHASE_COUNTS)
    results = []
    for name, duration, rate in runs:
        print(f"\n=== {name} at {rate:g} Hz ===", flush=True)
        result = run(gm, holley, duration, verbose, rate, name)
        results.append((name, rate, result))
    print("\nRegression summary")
    for name, rate, result in results:
        print(f"{'PASS' if result == 0 else 'FAIL'} {name} at {rate:g} Hz")
    return int(any(result for _, _, result in results))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gm", default="can0", help="GM SocketCAN interface (default: can0)")
    parser.add_argument("--holley", default="can1", help="Holley SocketCAN interface (default: can1)")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--scenario", choices=SCENARIO_MIN_SECONDS, default="steady",
                      help="run one scenario (default: steady)")
    mode.add_argument("--all-tests", action="store_true",
                      help="run both steady rates and all phased scenarios")
    parser.add_argument("--seconds", type=float,
                        help="duration of a single scenario (default: 6 steady, 2s per phase plus warm-up)")
    parser.add_argument("--stimulus-hz", type=float, choices=(5.0, 10.0), default=10.0,
                        help="change the non-wheel source rate to isolate input-triggered frames")
    parser.add_argument("--verbose", action="store_true", help="print matching raw receive frames")
    args = parser.parse_args()
    if args.all_tests and args.seconds is not None:
        parser.error("--seconds applies to a single scenario")
    minimum_seconds = SCENARIO_MIN_SECONDS[args.scenario]
    if args.seconds is None:
        args.seconds = 6.0 if args.scenario == "steady" else minimum_seconds
    if not math.isfinite(args.seconds) or args.seconds < minimum_seconds:
        parser.error(f"--seconds must be a finite number of at least {minimum_seconds:g} "
                     f"for the {args.scenario} scenario")
    if args.gm == args.holley:
        parser.error("GM and Holley must use separate interfaces")
    if not sys.platform.startswith("linux"):
        parser.error("this test opens Linux SocketCAN interfaces")
    try:
        if args.all_tests:
            return run_all(args.gm, args.holley, args.verbose, args.stimulus_hz)
        return run(args.gm, args.holley, args.seconds, args.verbose, args.stimulus_hz,
                   args.scenario)
    except OSError as error:
        print(f"SocketCAN error: {error}. Check that both interfaces are up and the bench is connected.",
              file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
