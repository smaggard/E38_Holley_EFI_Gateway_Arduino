#!/usr/bin/env python3
"""Exercise the E38/Holley gateway on an isolated two-bus SocketCAN bench."""

import argparse
from bisect import bisect_right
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
PEDAL_POSITION_ID = 0x1E091000
ENGINE_COOLANT_ID = 0x1E07D000
GM_BRAKE_SENSING_ID = 0x0F1
GM_BRAKE_PRESSURE_ID = 0x1E9
GM_ECM_STATUS_ID = 0x0C9
TURBOLAMIK_ENGINE_ID = 0x600
TURBOLAMIK_STATUS_ID = 0x601
POWER_OUTPUT_IDS = (0x1E21A001, 0x1E21E001)
TORQUE_NM_OUTPUT_ID = 0x1E21E002
NEWTON_METERS_PER_LB_FT = 1.3558179483
STATUS_SETTLE_SECONDS = 0.8
PHASE_MIN_SECONDS = 2.0
LOG_REPLAY_MIN_PHASE_SECONDS = 6.0
LOG_REPLAY_SETTLE_SECONDS = 0.30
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
    ("Front stopped, rear spinning", 0, 8.4, 100, 0.01),
    ("Front creeping, slip above 100%", 2.2, 6.6, 200, 80),
    ("Rear faster with front below 5 MPH", 4.4, 8.4, 90.91, 35),
    ("Rear faster with front above 5 MPH", 5.6, 8.4, 50, 35),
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
    ("Cruise with A/C off", 36.4, 1670, 11.14, 0, 119, False, 27.47, 8.73),
    ("Cruise with A/C on", 36.4, 1670, 11.14, 1, 119, False, 16.93, 5.38),
    ("A/C on at lower high-side pressure", 36.4, 1670, 11.14, 1, 70, False, 21.85, 6.95),
    ("A/C on at higher RPM", 36.4, 2505, 11.14, 1, 119, False, -1.26, 0),
    ("A/C correction tapers near baro", 93.5, 1670, 11.14, 1, 119, False, 49.49, 15.74),
    ("Atmospheric MAP with A/C on", 98.5, 1670, 11.14, 1, 119, False, 59.30, 18.86),
    ("Cruise with A/C command absent", 36.4, 1670, 11.14, None, 119, False, 27.47, 8.73),
    ("Cruise with A/C pressure absent", 36.4, 1670, 11.14, 1, None, False, 27.47, 8.73),
    ("Cruise with A/C pressure invalid", 36.4, 1670, 11.14, 1, 119, True, 27.47, 8.73),
    ("Pumping loss exceeds gross power", 36.4, 1670, 1.0, 0, 119, False, -26.51, 0),
    ("Zero fuel flow during fuel cut", 36.4, 1670, 0, 0, 119, False, -31.83, 0),
    ("Fuel flow signal absent", 36.4, 1670, None, 0, 119, False, None, None),
    ("Fuel flow and cruise estimate recover", 36.4, 1670, 11.14, 0, 119, False, 27.47, 8.73),
)
# Columns: label, MAP kPa, RPM, steering rate in degrees/sec, angle status,
# expected lb-ft and hp. A None MAP keeps the original boosted inputs.
STEERING_LOAD_PHASES = (
    ("Steering held at 90 degrees", 36.4, 1670, 0, "valid", 27.47, 8.73),
    ("Steering left at 90 degrees/sec", 36.4, 1670, -90, "valid", 24.87, 7.91),
    ("Steering right at 90 degrees/sec", 36.4, 1670, 90, "valid", 24.87, 7.91),
    ("Fast steering below rated pump flow", 36.4, 600, 240, "valid", 116.58, 13.32),
    ("Steering correction tapers near baro", 93.5, 1670, 180, "valid", 52.16, 16.59),
    ("Steering under boost", None, None, 180, "valid", 921.30, 1208.11),
    ("Steering frame absent", 36.4, 1670, 0, "absent", 27.47, 8.73),
    ("Steering frame invalid", 36.4, 1670, 180, "invalid", 27.47, 8.73),
)
# Each vector holds accelerator %, GM brake flags, engine profile and both expected payloads.
# None omits the source or expects silence on the output, depending on the column.
TURBOLAMIK_PHASES = (
    ("Idle, foot brake released", 0, 0x00, "boost",
     "1A E7 07 29 00 00 00 00", "04 E1 00 00 82 08 00 00"),
    ("Idle, foot brake applied", 0, 0x02, "boost",
     "1A E7 07 29 00 00 00 00", "04 E1 00 00 82 0C 00 00"),
    ("Idle, applied brake marked invalid", 0, 0x03, "boost",
     "1A E7 07 29 00 00 00 00", "04 E1 00 00 82 08 00 00"),
    ("Part throttle, foot brake applied", 35, 0x02, "boost",
     "1A E7 07 29 01 5E 00 00", "04 E1 00 00 82 04 00 00"),
    ("Part throttle, brake sensing frame expires", 35, None, "boost",
     "1A E7 07 29 01 5E 00 00", "04 E1 00 00 82 00 00 00"),
    ("Part throttle, foot brake released", 35, 0x00, "boost",
     "1A E7 07 29 01 5E 00 00", "04 E1 00 00 82 00 00 00"),
    ("Fuel cut, negative torque and brake recovery", 0, 0x02, "cut",
     "06 86 01 6C 00 00 00 00", "FF D5 00 00 82 0C 00 00"),
    ("Fuel flow absent, TCU internal torque", 0, 0x02, "no-fuel",
     "06 86 01 6C 00 00 00 00", "80 00 00 00 82 0C 00 00"),
    ("Pedal signal absent", None, 0x00, "boost", None, None),
    ("Pedal signal recovers", 0, 0x00, "boost",
     "1A E7 07 29 00 00 00 00", "04 E1 00 00 82 08 00 00"),
)
SCENARIO_PHASE_COUNTS = {
    "status": len(STATUS_PHASES),
    "estimator-load": len(ESTIMATOR_LOAD_PHASES),
    "log-replay": 2,
    "steering-load": len(STEERING_LOAD_PHASES),
    "transmission": len(TRANSMISSION_PHASES),
    "converter": len(CONVERTER_PHASES),
    "turbolamik": len(TURBOLAMIK_PHASES),
    "wheel-faults": len(WHEEL_FAULT_PHASES),
    "rear-slip": len(SLIP_PHASES),
    "gm-recovery": len(AIR_PHASES),
}
SCENARIO_MIN_SECONDS = {"steady": 4.0, **{
    name: WARMUP_SECONDS + (LOG_REPLAY_MIN_PHASE_SECONDS if name == "log-replay" else PHASE_MIN_SECONDS) * count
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


def input_schedule(stimulus_hz=10.0):
    """Return (bus, ID, period, start offset, payload function) entries."""
    gm_inputs = [
        (0x4D1, bytes.fromhex("00 00 00 80 00 80 00 00")),
        (GM_AC_INDICATOR_ID, bytes.fromhex("00 00 00 00 20 00 00 00")),
        (GM_AC_PRESSURE_ID, bytes.fromhex("00 00 00 00 00 00 00 32")),
        (OUTSIDE_AIR_ID, bytes.fromhex("00 00 00 00 00 00 00 78")),
        (GM_STEERING_ID, bytes.fromhex("40 FA 60 00 00 00 00 00")),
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
    transient_tolerance: float = None
    previous_match: bool = False
    pending_transient: bool = False
    isolated_transients: int = 0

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
        if self.transient_tolerance is not None:
            # Treat only a single bounded sample between good frames as a transient.
            adjacent = bool(self.intervals and self.intervals[-1] <= 0.050)
            if match and adjacent and self.pending_transient:
                self.isolated_transients += 1
            self.pending_transient = (
                not match and self.previous_match and adjacent and len(payload) == 4
                and math.isclose(self.last, self.expected, rel_tol=0, abs_tol=self.transient_tolerance)
            )
            self.previous_match = match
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
        one_transient = self.count - self.matches == 1 and self.isolated_transients == 1
        passed = self.count > 0 and (self.count == self.matches or one_transient) and timing_ok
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
                kind = "Isolated deviation" if one_transient else "First mismatch"
                print(f"     {kind} at +{self.first_mismatch_time:.3f}s.")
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
        # Either axle can see a single bounded deviation in the rolling count window.
        WHEEL_OUTPUTS[0]: Check("Holley left front (MPH)", 30, 2, transient_tolerance=3),
        WHEEL_OUTPUTS[1]: Check("Holley right front (MPH)", 30, 2, transient_tolerance=3),
        WHEEL_OUTPUTS[2]: Check("Holley left rear (MPH)", 33, 2, transient_tolerance=3),
        WHEEL_OUTPUTS[3]: Check("Holley right rear (MPH)", 33, 2, transient_tolerance=3),
        REAR_SLIP_OUTPUT: Check("Holley rear slip (%)", 10, 7, transient_tolerance=9.5),
    }
    return {(0, i): check for i, check in gm.items()} | {
        (1, i | CAN_EFF_FLAG): check for i, check in holley.items()
    }


@dataclass
class LogReplayCheck:
    """Detect missing, held or implausible output during a logged drive segment."""

    label: str
    start: float
    bounds: tuple
    minimum_span: float
    maximum_hold: float
    times: list = field(default_factory=list)
    values: list = field(default_factory=list)

    def observe(self, payload, stamp):
        self.times.append(stamp)
        self.values.append(struct.unpack(">f", payload)[0] if len(payload) == 4 else math.nan)

    def print_result(self, observation_seconds):
        end = self.start + observation_seconds
        stamps = [self.start, *self.times, end]
        max_gap = max(b - a for a, b in zip(stamps, stamps[1:]))
        rate = len(self.times) / observation_seconds
        low, high = HOLLEY_RATE_BOUNDS
        problems = []
        if not self.times or not low * observation_seconds - 1 <= len(self.times) <= high * observation_seconds + 1:
            problems.append(f"{rate:.1f} Hz, expected {low:g}–{high:g} Hz")
        if max_gap > 0.10:
            problems.append(f"{max_gap * 1000:.0f} ms without a frame, limit 100 ms")

        lower, upper = self.bounds
        bad = sum(not lower <= value <= upper for value in self.values)
        if bad:
            problems.append(f"{bad} malformed or out-of-range frames, expected {lower:g} to {upper:g}")
        bounds = "no values"
        longest_hold = 0.0
        if self.values and not bad:
            minimum, maximum = min(self.values), max(self.values)
            bounds = f"range {minimum:.2f} to {maximum:.2f}"
            if maximum - minimum < self.minimum_span:
                problems.append(f"output changed by less than {self.minimum_span:g}")

            changed_at = self.times[0]
            for stamp, previous, value in zip(self.times[1:], self.values, self.values[1:]):
                if value != previous:
                    longest_hold = max(longest_hold, stamp - changed_at)
                    changed_at = stamp
            longest_hold = max(longest_hold, end - changed_at)
            if longest_hold > self.maximum_hold:
                problems.append(f"unchanged for {longest_hold:.3f}s, limit {self.maximum_hold:.3f}s")

        print(f"{'FAIL' if problems else 'PASS'} {self.label:30s} "
              f"{bounds}; {rate:.1f} Hz, max frame gap {max_gap * 1000:.0f} ms")
        for problem in problems:
            print(f"     {problem}")
        return not problems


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
            inputs[holley_key(FUEL_FLOW_ID)] = None if flow is None else holley_value(flow)
            if flow == 0:
                # Fuel cut can take the wideband outside the estimator's AFR range.
                inputs[holley_key(AVERAGE_AFR_ID)] = holley_value(25)
                inputs[holley_key(FLEX_FUEL_ID)] = None
        expected = {torque: (lbft, 0.10), power: (hp, 0.05 if hp else 0),
                    indicator: (command, 0.001), pressure: (pressure_psi, 0.02)}
        phase_outputs = phase_checks(checks, expected)
        # Check signed N·m independently against the same reference torque.
        phase_outputs[holley_key(TORQUE_NM_OUTPUT_ID)] = Check(
            "Holley torque (N·m)",
            None if lbft is None else lbft * NEWTON_METERS_PER_LB_FT,
            0.10 * NEWTON_METERS_PER_LB_FT,
            expect_silence=lbft is None,
        )
        phases.append(Phase(label, inputs, phase_outputs, STATUS_SETTLE_SECONDS))
    return phases


def turbolamik_stimulus(stimulus_hz):
    """Populate the additional inputs only during the TurboLamik scenario."""
    # Assert the comparison sources throughout. Only the brake sensing module
    # should affect the outgoing brake bit.
    gm_inputs = (
        (GM_BRAKE_SENSING_ID, bytes(4)),
        (GM_BRAKE_PRESSURE_ID, b"\x40" + bytes(7)),
        (GM_ECM_STATUS_ID, bytes(5) + b"\x01" + bytes(2)),
    )
    holley_inputs = ((PEDAL_POSITION_ID, holley_value(0, 23)),
                     (ENGINE_COOLANT_ID, holley_value(194, 23)))
    return [
        (bus, can_id, 1 / stimulus_hz, 0.006 + index * 0.013,
         lambda _, __, payload=payload: payload)
        for bus, inputs in enumerate((gm_inputs, holley_inputs))
        for index, (can_id, payload) in enumerate(inputs)
    ]


def turbolamik_phases(checks):
    torque, power = map(holley_key, POWER_OUTPUT_IDS)
    fuel_profiles = {"boost": (845.8, 921.30, 1208.11), "cut": (0, -31.83, 0),
                     "no-fuel": (None, None, None)}
    phases = []
    for label, pedal, brake_flags, profile, engine_frame, status_frame in TURBOLAMIK_PHASES:
        flow, lbft, hp = fuel_profiles[profile]
        inputs = {
            (0, GM_AC_INDICATOR_ID): bytes(8),
            (0, GM_BRAKE_SENSING_ID): None if brake_flags is None else bytes([brake_flags, 0, 0, 0x40]),
            holley_key(PEDAL_POSITION_ID): None if pedal is None else holley_value(pedal, 23),
        }
        if profile != "boost":
            inputs.update({
                holley_key(ENGINE_RPM_ID): holley_value(1670),
                holley_key(MAP_ID): holley_value(36.4),
                holley_key(BARO_ID): holley_value(98.5),
                holley_key(FUEL_FLOW_ID): None if flow is None else holley_value(flow),
            })
        outputs = phase_checks(checks, {
            torque: (lbft, 0.10), power: (hp, 0.05),
            holley_key(HOLLEY_AC_INDICATOR_ID): (0, 0.001),
        })
        for can_id, frame, name in (
            (TURBOLAMIK_ENGINE_ID, engine_frame, "RPM, MAP, pedal"),
            (TURBOLAMIK_STATUS_ID, status_frame, "torque, coolant, flags"),
        ):
            payload = None if frame is None else bytes.fromhex(frame)
            outputs[(1, can_id)] = Check(f"TurboLamik {can_id:03X} {name}", payload, expect_silence=payload is None)
        phases.append(Phase(label, inputs, outputs, STATUS_SETTLE_SECONDS))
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


def log_replay_phases(checks, phase_seconds):
    engine_ids = (ENGINE_RPM_ID, AVERAGE_AFR_ID, FUEL_FLOW_ID, MAP_ID, BARO_ID, FLEX_FUEL_ID)
    torque, power = map(holley_key, POWER_OUTPUT_IDS)
    indicator = holley_key(HOLLEY_AC_INDICATOR_ID)
    # Include margin for CAN inputs arriving at different times in a sample.
    segments = (
        ("112629 positive-fuel flat spot (93.916–99.666s)", LOG_REPLAY_FLAT_SPOT,
         (0, 340), (0, 135), 100, 40),
        ("112629 fuel cut (193.464–199.196s)", LOG_REPLAY_FUEL_CUT,
         (-40, -32), (0, 0), 1, 0),
    )
    phases = []
    for index, (label, raw, torque_range, power_range, torque_span, power_span) in enumerate(segments):
        trace = [tuple(map(float, row.split(","))) for row in raw.splitlines()]
        offsets = [row[0] for row in trace]
        phase_start = WARMUP_SECONDS + index * phase_seconds
        # Reserve the final 250 ms for the last logged values. Scale playback
        # if a longer run was requested, rather than padding with a long hold.
        trace_rate = offsets[-1] / (phase_seconds - 0.25)

        def sample(elapsed, column, offsets=offsets, trace=trace,
                   phase_start=phase_start, trace_rate=trace_rate):
            timestamp = max(0, elapsed - phase_start) * trace_rate
            return trace[bisect_right(offsets, timestamp) - 1][column]

        inputs = {(0, GM_AC_INDICATOR_ID): bytes(8)}
        for column, can_id in enumerate(engine_ids, 1):
            status = 23 if can_id == FLEX_FUEL_ID else 0

            def payload(elapsed, _, column=column, status=status, sample=sample):
                return holley_value(sample(elapsed, column), status)

            inputs[holley_key(can_id)] = payload

        start = phase_start + LOG_REPLAY_SETTLE_SECONDS
        hold_limit = 0.50 * phase_seconds / LOG_REPLAY_MIN_PHASE_SECONDS
        replay_checks = phase_checks(checks, {indicator: (0, 0.001)})
        replay_checks[torque] = LogReplayCheck("CrankTorque (lb-ft)", start, torque_range,
                                              torque_span, hold_limit)
        replay_checks[power] = LogReplayCheck("CrankHP (hp)", start, power_range, power_span,
                                              hold_limit if power_span else math.inf)
        phases.append(Phase(label, inputs, replay_checks, LOG_REPLAY_SETTLE_SECONDS))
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
    if scenario == "log-replay":
        return log_replay_phases(checks, phase_seconds)
    if scenario == "steering-load":
        return steering_load_phases(checks, stimulus_hz)
    if scenario == "transmission":
        return transmission_phases(checks, stimulus_hz)
    if scenario == "converter":
        return converter_phases(checks)
    if scenario == "turbolamik":
        return turbolamik_phases(checks)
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
    if scenario == "turbolamik":
        schedule.extend(turbolamik_stimulus(stimulus_hz))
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
                        help="duration of a single scenario (default: scenario minimum or 6s for steady)")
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


# Engine telemetry selected from the named CSV sections. Columns are relative
# milliseconds, RPM, gasoline-scale AFR, fuel lb/hr, MAP kPa, baro kPa, ethanol %.
LOG_REPLAY_FLAT_SPOT = """0,1807.54,14.005,42.841,64.428,97.891,79.15
44,1815.51,13.943,42.699,64.243,97.874,79.149
90,1826.24,13.853,42.709,64.087,97.871,79.15
136,1829.71,14.01,42.463,63.822,97.894,79.149
186,1829.05,14.037,42.336,63.788,97.894,79.15
232,1836.66,14.062,42.207,63.541,97.893,79.149
280,1849.12,14.151,42.382,63.41,97.895,79.149
328,1853.88,14.158,42.148,63.169,97.896,79.149
374,1854.66,14.07,42.013,63.122,97.877,79.149
420,1869.52,14.073,42.413,62.898,97.891,79.149
468,1876.6,14.154,45.016,62.789,97.888,79.149
514,1883.95,14.161,46.306,62.606,97.888,79.149
560,1897.1,14.138,45.692,63.24,97.874,79.149
608,1898.46,14.097,44.784,64.389,97.89,79.149
656,1908.08,14.146,47.514,65.842,97.869,79.149
704,1919.25,14.263,49.21,66.641,97.877,79.149
748,1918.73,14.369,50.864,67.564,97.871,79.149
796,1939.06,14.536,51.827,67.745,97.874,79.149
844,1956.36,14.7,52.941,68.06,97.879,79.149
890,1964.95,14.696,53.075,68.013,97.893,79.149
946,1974.53,14.933,53.481,67.986,97.886,79.149
982,1981.37,15.151,53.579,67.845,97.882,79.149
1030,1992.14,15.199,53.715,67.683,97.888,79.149
1076,1995.4,15.148,53.397,67.43,97.89,79.149
1124,1975.07,15.12,53.188,67.614,97.908,79.149
1170,1921.52,14.947,52.537,68.046,97.908,79.149
1216,1865.98,14.98,52.321,68.687,97.91,79.149
1266,1826,14.881,52.739,69.554,97.901,79.148
1310,1799,14.741,52.646,70.103,97.896,79.149
1358,1780.38,14.682,51.98,70.133,97.895,79.148
1404,1778.33,14.712,51.317,69.799,97.903,79.149
1452,1772.23,14.572,50.528,69.518,97.905,79.148
1498,1772.32,14.45,50.153,69.329,97.903,79.149
1548,1771.91,14.337,47.727,68.592,97.889,79.148
1592,1764.94,14.311,40.155,64.196,97.887,79.149
1638,1740.88,14.093,33.897,59.655,97.896,79.148
1686,1678.6,13.968,27.64,56.036,97.896,79.149
1732,1614.35,13.602,22.817,53.529,97.904,79.148
1782,1467.57,13.506,18.686,52.211,97.894,79.149
1828,1366.09,13.476,16.558,51.817,97.896,79.148
1876,1318.9,13.181,15.722,51.746,97.896,79.149
1920,1365.6,13.189,16.186,51.265,97.895,79.148
1968,1437.55,13.098,16.907,50.494,97.879,79.149
2014,1489.54,12.734,17.023,49.359,97.884,79.148
2060,1495.52,12.685,16.405,48.337,97.875,79.149
2106,1444.46,12.581,15.074,47.593,97.868,79.148
2156,1385.18,12.61,14,47.22,97.869,79.149
2200,1344.55,12.489,13.463,47.309,97.878,79.148
2248,1364.52,12.604,13.654,47.099,97.878,79.149
2296,1413.89,12.423,14.254,46.819,97.887,79.148
2342,1445.73,12.702,14.548,46.384,97.892,79.149
2390,1453.99,12.651,14.466,45.92,97.892,79.148
2436,1437.4,12.622,13.986,45.389,97.877,79.149
2480,1416.4,12.668,13.532,45.039,97.882,79.148
2532,1389.5,12.747,13.15,45.042,97.89,79.149
2576,1387.74,12.486,13.055,44.871,97.892,79.148
2622,1395.22,12.795,13.143,44.844,97.888,79.149
2670,1415.41,12.575,13.292,44.516,97.89,79.148
2716,1446.86,12.679,13.643,44.297,97.892,79.149
2766,1443.68,12.807,13.373,43.776,97.908,79.149
2810,1399.43,12.69,12.681,43.582,97.899,79.149
2858,1374.18,12.585,12.412,43.725,97.891,79.157
2906,1378.99,12.857,12.466,43.709,97.886,79.172
2956,1386.79,12.756,12.659,43.944,97.878,79.186
3006,1389.07,12.621,12.61,43.747,97.884,79.198
3064,1401.2,12.743,12.823,43.879,97.886,79.21
3108,1407.29,12.766,12.765,43.534,97.891,79.219
3152,1381.28,12.836,12.342,43.328,97.893,79.227
3204,1379.18,12.727,12.395,43.533,97.883,79.236
3248,1378.32,12.887,12.348,43.449,97.883,79.242
3296,1359.23,12.916,12.108,43.445,97.902,79.249
3344,1381.23,12.896,12.49,43.718,97.905,79.254
3390,1378.5,12.843,12.309,43.355,97.902,79.259
3438,1364.45,12.948,12.162,43.43,97.891,79.264
3482,1368.61,13.048,12.24,43.504,97.885,79.268
3534,1356.95,12.985,11.937,43.096,97.884,79.273
3578,1340.29,13.018,11.776,43.215,97.894,79.276
3624,1331.76,13.159,11.729,43.372,97.909,79.279
3672,1316.41,13.009,11.595,43.518,97.907,79.282
3718,1317.89,12.992,11.676,43.69,97.906,79.286
3766,1319.7,13.036,11.757,43.855,97.908,79.288
3810,1309,13.059,11.612,43.823,97.917,79.29
3858,1278.44,13.048,11.287,44.046,97.926,79.292
3904,1246.03,13.2,11.018,44.544,97.917,79.293
3952,1218.5,13.116,10.917,45.436,97.907,79.295
4002,1214.72,13.23,11.008,45.919,97.906,79.296
4044,1208.53,13.167,10.963,46.069,97.905,79.298
4092,1193.65,13.224,10.81,46.285,97.908,79.3
4140,1178.4,13.276,10.748,46.864,97.905,79.301
4190,1154.16,13.056,10.564,47.502,97.912,79.301
4238,1141.69,13.282,10.532,47.914,97.897,79.303
4282,1137.57,13.098,10.718,48.53,97.9,79.304
4326,1122.59,13.313,10.699,49.069,97.902,79.304
4372,1115.48,13.138,10.76,49.519,97.905,79.304
4422,1111.74,13.111,10.878,49.983,97.916,79.305
4466,1123.53,13.361,11.162,50.205,97.909,79.306
4526,1135.77,13.133,11.356,50.18,97.889,79.307
4578,1147.7,13.101,11.409,50.25,97.892,79.306
4622,1165.27,13.37,11.711,50.23,97.895,79.308
4672,1158.33,13.204,11.532,50.191,97.886,79.308
4716,1158.08,13.387,11.588,50.325,97.904,79.308
4762,1177.45,13.313,11.837,50.21,97.901,79.308
4810,1192.63,13.239,11.911,49.866,97.91,79.309
4858,1198.74,13.381,11.898,49.634,97.91,79.309
4904,1223.53,13.32,12.157,49.343,97.899,79.309
4954,1248.71,13.378,12.257,48.712,97.888,79.309
5002,1258.62,13.448,12.085,48.099,97.903,79.31
5046,1277.37,13.223,12.136,47.726,97.913,79.31
5090,1291.9,13.336,12.174,47.278,97.899,79.31
5138,1300.3,13.307,12.143,46.945,97.904,79.31
5186,1325.88,13.398,12.277,46.416,97.91,79.311
5232,1336.16,13.493,12.132,45.702,97.906,79.31
5278,1334.35,13.545,11.973,45.345,97.901,79.31
5326,1350.61,13.506,11.982,44.945,97.905,79.311
5376,1353.39,13.52,11.885,44.653,97.909,79.311
5422,1363.56,13.592,11.973,44.537,97.899,79.311
5466,1385.44,13.65,11.996,43.926,97.907,79.311
5516,1378.52,13.67,11.751,43.544,97.917,79.311
5562,1377.17,13.653,11.604,43.249,97.926,79.312
5606,1373.71,13.656,11.465,43.028,97.922,79.311
5656,1378.66,13.65,11.477,42.957,97.905,79.311
5702,1377.89,13.671,11.343,42.658,97.913,79.311
5750,1370.2,13.757,11.197,42.517,97.914,79.311"""

LOG_REPLAY_FUEL_CUT = """0,4196.69,10.145,0,17.531,97.867,79.201
44,4240.29,10.121,0,16.981,97.853,79.192
92,4296.72,10.251,0,16.523,97.872,79.183
140,4272.41,10.369,0,16.207,97.897,79.175
188,4224.26,10.963,0,15.958,97.893,79.167
234,4195.5,10.473,0,15.741,97.906,79.161
280,4190,10.565,0,15.513,97.891,79.155
330,4170.54,10.705,0,15.507,97.86,79.149
372,4137.96,10.85,0,15.565,97.862,79.145
422,4094.78,11.311,0,15.681,97.859,79.14
466,4058.4,11.867,0,15.648,97.856,79.136
516,4042.09,12.501,0,15.758,97.843,79.132
560,4034.28,13.048,0,15.844,97.858,79.129
608,4019.28,13.63,0,15.84,97.857,79.125
658,3999.64,14.311,0,15.898,97.847,79.123
702,3979.2,15.046,0,15.979,97.848,79.119
748,3951.73,16.711,0,16.043,97.859,79.118
794,3927.44,19.925,0,16.106,97.87,79.116
840,3924.62,22.279,0,16.17,97.893,79.113
888,3923.88,23.234,0,16.186,97.886,79.112
936,3900.67,24.507,0,16.216,97.889,79.101
982,3864.81,25.858,0,16.317,97.887,79.09
1028,3795.2,26.863,0,16.482,97.896,79.08
1076,3744.65,27.923,0,16.727,97.886,79.072
1124,3750.18,27.923,0,17.015,97.881,79.064
1172,3719.02,27.919,0,17.004,97.89,79.058
1216,3676.42,27.919,0,17.254,97.901,79.051
1264,3677.64,27.919,0,17.491,97.885,79.046
1312,3691.38,27.92,0,17.477,97.875,79.039
1356,3669.52,27.92,0,17.683,97.882,79.035
1404,3640.75,27.921,0,17.712,97.885,79.03
1450,3614.25,27.921,0,17.909,97.873,79.027
1496,3592.05,27.92,0,17.997,97.871,79.022
1544,3579.81,27.921,0,18.064,97.881,79.019
1592,3565.43,27.921,0,18.304,97.876,79.016
1642,3562.59,27.922,0,18.351,97.852,79.013
1684,3549.91,27.922,0,18.487,97.865,79.011
1732,3536,27.923,0,18.526,97.868,79.025
1778,3516.93,27.924,0,18.593,97.865,79.037
1828,3498.18,27.924,0,18.749,97.869,79.046
1872,3479.55,27.923,0,18.853,97.879,79.056
1920,3463.86,27.923,0,18.913,97.882,79.064
1966,3450.35,27.924,0,19.212,97.882,79.072
2012,3438.88,27.926,0,19.13,97.866,79.078
2058,3429.01,27.927,0,19.281,97.874,79.085
2090,3416.24,27.927,0,19.427,97.865,79.089
2122,3406.74,27.927,0,19.524,97.862,79.093
2170,3382.7,27.927,0,19.758,97.857,79.097
2216,3365.8,27.926,0,19.849,97.843,79.09
2262,3353.14,27.926,0,19.863,97.844,79.08
2310,3341.88,27.928,0,19.998,97.857,79.072
2358,3330.91,27.929,0,20.138,97.865,79.064
2404,3318.93,27.93,0,20.247,97.865,79.057
2450,3306.57,27.93,0,20.366,97.851,79.051
2496,3288.78,27.931,0,20.547,97.841,79.045
2544,3277.18,27.932,0,20.646,97.837,79.039
2592,3266.92,27.932,0,20.765,97.832,79.034
2640,3260.26,27.933,0,20.894,97.84,79.03
2686,3254.9,27.933,0,20.946,97.848,79.026
2732,3246.85,27.934,0,20.998,97.857,79.023
2780,3224.98,27.933,0,21.093,97.857,79.018
2824,3204.42,27.933,0,21.287,97.863,79.016
2872,3178.89,27.934,0,21.468,97.86,79.013
2920,3159.2,27.936,0,21.669,97.837,79.011
2974,3142.1,27.937,0,21.869,97.85,79.011
3012,3135.33,27.935,0,21.981,97.87,79.021
3044,3131.05,27.937,0,22.066,97.864,79.029
3090,3131.73,27.939,0,22.165,97.857,79.035
3142,3121.55,27.94,0,22.302,97.836,79.035
3184,3113.72,27.939,0,22.337,97.835,79.035
3232,3099.15,27.939,0,22.481,97.826,79.036
3286,3082.11,27.94,0,22.529,97.829,79.036
3324,3072.5,27.94,0,22.615,97.814,79.037
3374,3060.43,27.943,0,22.732,97.823,79.037
3420,3053.86,27.943,0,22.937,97.822,79.037
3466,3047.27,27.943,0,22.978,97.839,79.038
3514,3039.49,27.943,0,23.002,97.861,79.038
3560,3029.26,27.943,0,23.115,97.847,79.038
3606,3020.64,27.943,0,23.183,97.846,79.038
3654,3010.04,27.944,0,23.313,97.83,79.038
3700,3003.64,27.946,0,23.391,97.824,79.039
3746,2996.01,27.945,0,23.551,97.831,79.039
3794,2988.96,27.945,0,23.468,97.82,79.049
3842,2985.69,27.945,0,23.602,97.819,79.062
3890,2978.69,27.947,0,23.581,97.819,79.075
3936,2974.85,27.948,0,23.677,97.833,79.087
3982,2967.3,27.948,0,23.749,97.845,79.097
4028,2955.16,27.948,0,23.878,97.843,79.106
4076,2945.56,27.949,0,23.841,97.841,79.11
4124,2935.86,27.947,0,23.889,97.835,79.104
4170,2928.01,27.948,0,24.002,97.814,79.098
4214,2921.02,27.948,0,24.052,97.811,79.093
4262,2916.24,27.948,0,24.148,97.828,79.088
4310,2909.89,27.95,0,24.185,97.831,79.084
4356,2901.19,27.95,0,24.297,97.831,79.08
4404,2895.68,27.952,0,24.237,97.845,79.076
4450,2886.94,27.952,0,24.165,97.841,79.073
4498,2877.39,27.952,0,24.42,97.839,79.07
4542,2869.51,27.953,0,24.428,97.852,79.067
4576,2863.16,27.952,0,24.356,97.84,79.065
4622,2853.05,27.952,0,24.501,97.83,79.063
4670,2839.65,27.953,0,24.553,97.836,79.061
4714,2827.9,27.953,0,24.645,97.838,79.059
4748,2822.91,27.953,0,24.675,97.843,79.058
4794,2811.22,27.953,0,24.803,97.835,79.057
4842,2798.19,27.953,0,24.841,97.832,79.055
4890,2781.93,27.953,0,24.886,97.825,79.054
4936,2765.39,27.954,0,24.996,97.834,79.053
4986,2746.33,27.954,0,25.102,97.837,79.051
5028,2729.43,27.954,0,25.187,97.837,79.05
5078,2701.45,27.955,0,25.244,97.842,79.049
5122,2679.85,27.956,0,25.308,97.846,79.049
5174,2647.63,27.956,0,25.332,97.851,79.048
5216,2622.08,27.955,0,25.486,97.864,79.047
5262,2591.12,27.955,0,25.543,97.856,79.047
5312,2550.23,27.956,0,25.647,97.855,79.046
5358,2502.92,27.956,0,25.77,97.857,79.045
5406,2451.78,27.956,0,25.833,97.861,79.045
5452,2393.27,27.955,0,25.941,97.861,79.044
5498,2327.46,27.957,0,26.133,97.875,79.044
5542,2266.85,27.957,0,26.292,97.87,79.044
5592,2192.18,27.956,0,26.764,97.86,79.044
5638,2127.34,27.956,0,27.251,97.861,79.043
5688,2048.03,27.956,0,27.921,97.865,79.043
5732,1985.64,27.955,0,28.792,97.851,79.042"""


if __name__ == "__main__":
    sys.exit(main())
