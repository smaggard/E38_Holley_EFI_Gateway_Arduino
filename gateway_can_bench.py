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
SCENARIO_MIN_SECONDS = {
    "steady": 4.0,
    "status": WARMUP_SECONDS + PHASE_MIN_SECONDS * len(STATUS_PHASES),
    "transmission": WARMUP_SECONDS + PHASE_MIN_SECONDS * len(TRANSMISSION_PHASES),
}


def frame_bytes(can_id, payload, extended=False):
    """Pack Linux's classic SocketCAN struct can_frame."""
    return CAN_FRAME.pack(can_id | (CAN_EFF_FLAG if extended else 0), len(payload), payload)


def holley_value(value, status=0):
    return struct.pack(">f3xB", value, status)


def wheel_packet(mph, counts_per_mile, elapsed, sequence):
    # The gateway measures elapsed time on receipt; the simulated timestamp
    # here uses an arbitrary 4 us tick and is not a vehicle calibration.
    total = int(mph * counts_per_mile * elapsed / 3600)
    ticks = int(total * 3600 / (mph * counts_per_mile) / 0.000004)
    flags = ((ticks >> 16) & 3) << 6 | (sequence & 3) << 4
    return struct.pack(">HH", (flags << 8) | (total & 1023), ticks & 65535)


def input_schedule(stimulus_hz=10.0):
    """Return (bus, ID, period, start offset, payload function) entries."""
    gm_inputs = [
        (0x4D1, bytes.fromhex("00 00 00 80 00 80 00 00")),
        (0x3D1, bytes.fromhex("00 00 00 00 20 00 00 00")),
        (0x3F9, bytes.fromhex("00 00 00 00 00 00 00 32")),
        (0x3F1, bytes.fromhex("00 00 00 00 00 00 00 78")),
        (0x1E5, bytes.fromhex("40 FA 60 00 00 00 00 00")),
    ]
    holley_inputs = [
        (0x1E005000, 6887, 0),    # Engine RPM
        (0x1E021000, 12.2, 0),  # Gasoline-scale measured AFR
        (0x1E045000, 845.8, 0),  # Fuel flow
        (0x1E071000, 183.3336, 0),
        (0x1E081000, 101.3529, 0),
        (FLEX_FUEL_ID, FLEX_FUEL_PERCENT, 23),
        (0x1E079000, 125, 0),    # Post-rotor MAT
        (PARK_ID, 0, 0),      # Park off
        (GEAR_ID, 3, 0),      # Actual gear 3
        (0x1E4F9000, 17, 0),     # Input #21, fluid temp in Celsius
        (CONVERTER_SLIP_ID, 2.5, 0),    # Input #28, converter slip %
        (0x1E51D000, 3000, 0),   # Input #30, shaft RPM
        (0x1E521000, 40, 0),     # Input #31, converter apply pressure %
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
            (0x0C1, 0.000, 33, 20225.35),
            (0x0C5, 0.005, 30, 34762.31),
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
        GEAR_STATUS_ID: Check("GM 1F5 third gear, locked", bytes.fromhex("63 03 00 04 00 00 03 00"),
                     rate_bounds=(38, 42)),
        0x4C9: Check("GM 4C9 transmission temp", bytes.fromhex("40 39 00 00"),
                     rate_bounds=(1.8, 2.2)),
        0x77F: Check("GM 77F diagnostics", bytes.fromhex("00 18 00 00 00 00 00"),
                     rate_bounds=(0.9, 1.1)),
    }
    holley = {
        0x1E202001: Check("Holley fuel level (%)", 50.1961, 0.02),
        0x1E206001: Check("Holley A/C command", 1, 0.001),
        0x1E20A001: Check("Holley A/C pressure (psi)", 101.5228, 0.02),
        0x1E20E001: Check("Holley reduced power", 1, 0.001),
        0x1E212001: Check("Holley outside air (F)", 68, 0.02),
        0x1E216001: Check("Holley steering angle (deg)", -90, 0.02),
        POWER_OUTPUT_IDS[0]: Check("Holley torque (lb-ft)", 921.30, 0.5),
        POWER_OUTPUT_IDS[1]: Check("Holley horsepower", 1208.11, 0.5),
        0x1E202002: Check("Holley left front (MPH)", 30, 2),
        0x1E206002: Check("Holley right front (MPH)", 30, 2),
        0x1E20A002: Check("Holley left rear (MPH)", 33, 2),
        0x1E20E002: Check("Holley right rear (MPH)", 33, 2),
        0x1E212002: Check("Holley rear slip (%)", 10, 7),
    }
    return {(0, i): check for i, check in gm.items()} | {
        (1, i | CAN_EFF_FLAG): check for i, check in holley.items()
    }


@dataclass
class Phase:
    label: str
    holley_inputs: dict
    checks: dict


@dataclass
class ShiftHoldCheck:
    sent_at: float = None
    frames: list = field(default_factory=list)

    def observe(self, payload, stamp):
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


def build_phases(scenario, checks):
    """Move phase-dependent outputs out of the whole-run checks."""
    if scenario == "status":
        power_checks = {}
        for can_id in POWER_OUTPUT_IDS:
            key = (1, can_id | CAN_EFF_FLAG)
            power_checks[key] = checks.pop(key)
        return [
            Phase(
                label,
                {FLEX_FUEL_ID: None if status is None else holley_value(FLEX_FUEL_PERCENT, status)},
                {key: Check(check.label, check.expected, check.tolerance,
                            rate_bounds=check.rate_bounds, expect_silence=not should_publish)
                 for key, check in power_checks.items()},
            )
            for label, status, should_publish in STATUS_PHASES
        ], STATUS_SETTLE_SECONDS

    if scenario == "transmission":
        gear_key = (0, GEAR_STATUS_ID)
        shaft_key = (0, SHAFT_STATUS_ID)
        gear_check = checks.pop(gear_key)
        shaft_check = checks.pop(shaft_key)
        return [
            Phase(
                label,
                {PARK_ID: holley_value(park), GEAR_ID: holley_value(gear),
                 CONVERTER_SLIP_ID: holley_value(slip)},
                {gear_key: Check("GM 1F5 gear and converter", bytes.fromhex(gear_payload),
                                 rate_bounds=gear_check.rate_bounds),
                 shaft_key: Check(shaft_check.label, bytes.fromhex(shaft_payload),
                                  rate_bounds=shaft_check.rate_bounds)},
            )
            for label, park, gear, slip, gear_payload, shaft_payload in TRANSMISSION_PHASES
        ], TRANSMISSION_SETTLE_SECONDS

    return [], 0.0


def phase_index_at(elapsed, phase_seconds, phase_count):
    index = math.floor((elapsed - WARMUP_SECONDS) / phase_seconds)
    return index if 0 <= index < phase_count else None


def run(gm_interface, holley_interface, duration, verbose, stimulus_hz=10.0, scenario="steady"):
    checks = expected_outputs()
    phases, settle_seconds = build_phases(scenario, checks)
    observation_seconds = duration - WARMUP_SECONDS
    phase_seconds = observation_seconds / max(1, len(phases))
    shift_hold = ShiftHoldCheck() if scenario == "transmission" else None
    phase_settling = [settle_seconds] * len(phases)
    if shift_hold is not None:
        # The final phase's regular checks start after the new gear stimulus
        # and the complete capture window. The hold check covers that window.
        phase_settling[-1] = SHIFT_CAPTURE_SECONDS + 1.0 / stimulus_hz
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
            holley_overrides = phases[phase_index].holley_inputs if phase_index is not None else {}
            for i, (bus, can_id, period, _, payload_at) in enumerate(schedule):
                if elapsed < due[i]:
                    continue
                sample = sequence[i]
                skipped = int((elapsed - due[i]) / period) + 1
                due[i] += skipped * period
                sequence[i] += skipped
                if bus == 1 and can_id in holley_overrides:
                    payload = holley_overrides[can_id]
                    if payload is None:
                        continue
                else:
                    payload = payload_at(elapsed, sample)
                # Mark the first third-gear stimulus in the final, locked phase.
                starts_hold = (shift_hold is not None and shift_hold.sent_at is None
                               and phase_index == len(phases) - 1 and bus == 1 and can_id == GEAR_ID)
                try:
                    packet = frame_bytes(can_id, payload, extended=bus == 1)
                    if starts_hold:
                        send_stamp = time.monotonic() - start
                    buses[bus].send(packet)
                    if starts_hold:
                        shift_hold.sent_at = send_stamp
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
                    if shift_hold is not None and key == (0, SHAFT_STATUS_ID):
                        shift_hold.observe(payload, stamp)
                    check = checks.get(key)
                    if phases and check is None:
                        phase_index = phase_index_at(stamp, phase_seconds, len(phases))
                        if phase_index is not None:
                            phase_start = WARMUP_SECONDS + phase_index * phase_seconds
                            if stamp >= phase_start + phase_settling[phase_index]:
                                check = phases[phase_index].checks.get(key)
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
    for phase, settling in zip(phases, phase_settling):
        print(phase.label)
        for check in phase.checks.values():
            results.append(check.print_result(phase_seconds - settling))
    if shift_hold is not None:
        results.append(shift_hold.print_result())
    return 0 if all(results) and not any(drops) else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gm", default="can0", help="GM SocketCAN interface (default: can0)")
    parser.add_argument("--holley", default="can1", help="Holley SocketCAN interface (default: can1)")
    parser.add_argument("--scenario", choices=SCENARIO_MIN_SECONDS, default="steady",
                        help="check steady traffic, Flex Fuel recovery, or transmission states")
    parser.add_argument("--seconds", type=float,
                        help="test duration (default: 6 steady, 25.25 status, 15.25 transmission)")
    parser.add_argument("--stimulus-hz", type=float, choices=(5.0, 10.0), default=10.0,
                        help="change the non-wheel source rate to isolate input-triggered frames")
    parser.add_argument("--verbose", action="store_true", help="print matching raw receive frames")
    args = parser.parse_args()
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
