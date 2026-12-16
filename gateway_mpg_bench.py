#!/usr/bin/env python3
"""Verify the 300-mile MPG, flash restore and distance to empty on an isolated Pi bench."""

import argparse
import math
import statistics
import socket
import struct
import sys
import time

from gateway_can_bench import (
    AF_CAN,
    CAN_RAW,
    CAN_FRAME,
    CAN_EFF_FLAG,
    CAN_ID_MASK,
    FRONT_COUNTS_PER_MILE,
    FRONT_WHEEL_ID,
    FUEL_FLOW_ID,
    REAR_COUNTS_PER_MILE,
    REAR_WHEEL_ID,
    frame_bytes,
    holley_value,
    wheel_packet,
    run_all,
)

SIMULATED_MPH = 2400.0
POUNDS_PER_GALLON = 0.750 * 8.3454
WHEEL_PERIOD = 0.010
STATUS_INTERVAL = 1.25
ROLLING_MPG_ID = 0x1E216002
DISTANCE_TO_EMPTY_ID = 0x1E21A002
GM_FUEL_LEVEL_ID = 0x4D1
HOLLEY_FUEL_LEVEL_ID = 0x1E202001
FLASH_SETTLE_SECONDS = 65.0
FUEL_ECONOMY_OBSERVATION_SECONDS = 8.0


def configure_receiver(holley, *input_ids):
    sol_can_raw = getattr(socket, "SOL_CAN_RAW", 101)
    can_raw_filter = getattr(socket, "CAN_RAW_FILTER", 1)
    # CAN_ERR_FLAG in a SocketCAN mask selects the error-frame receive list.
    mask = CAN_ID_MASK | CAN_EFF_FLAG | getattr(socket, "CAN_RTR_FLAG", 0x40000000)
    filters = b"".join(struct.pack("=II", input_id | CAN_EFF_FLAG, mask) for input_id in input_ids)
    holley.setsockopt(sol_can_raw, can_raw_filter, filters)


def read_holley_float(holley, input_id, timeout):
    # Discard frames buffered during the previous drive or power transition.
    holley.setblocking(False)
    while True:
        try:
            holley.recv(CAN_FRAME.size)
        except BlockingIOError:
            break
    holley.settimeout(timeout)
    try:
        frame = holley.recv(CAN_FRAME.size)
    except TimeoutError:
        return None
    received_id, value = decode_holley_float(frame)
    if received_id != input_id:
        raise RuntimeError(f"Expected Holley CAN ID 0x{input_id:08X}, received 0x{received_id:08X}.")
    return value


def decode_holley_float(frame):
    can_id, length, payload = CAN_FRAME.unpack(frame)
    input_id = can_id & CAN_ID_MASK
    if can_id != (input_id | CAN_EFF_FLAG) or length != 4:
        raise RuntimeError(f"Unexpected frame on Holley CAN ID 0x{input_id:08X}.")
    value = struct.unpack(">f", payload[:4])[0]
    if not math.isfinite(value) or value < 0 or (input_id == ROLLING_MPG_ID and value == 0):
        raise RuntimeError(f"Invalid value on Holley CAN ID 0x{input_id:08X}: {value}")
    return input_id, value


def drive(gm, holley, miles, mpg):
    """Send continuous synthetic wheel pulses and gasoline-referenced fuel flow."""
    duration = miles * 3600 / SIMULATED_MPH
    flow = SIMULATED_MPH / mpg * POUNDS_PER_GALLON
    fuel_frame = frame_bytes(FUEL_FLOW_ID, holley_value(flow), extended=True)
    start = time.monotonic()
    tick = 0
    previous_elapsed = 0.0
    while tick * WHEEL_PERIOD < duration:
        due = start + tick * WHEEL_PERIOD
        delay = due - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        elapsed = time.monotonic() - start
        if elapsed >= duration:
            break
        if (elapsed - previous_elapsed) * SIMULATED_MPH * FRONT_COUNTS_PER_MILE / 3600 >= 1023:
            raise RuntimeError("Pi wheel-frame timing gap would wrap the simulated pulse counter.")
        previous_elapsed = elapsed
        # Skip missed scheduler ticks and let the cumulative pulse count catch up.
        tick = max(tick, int(elapsed / WHEEL_PERIOD))
        for can_id, counts_per_mile in (
            (FRONT_WHEEL_ID, FRONT_COUNTS_PER_MILE),
            (REAR_WHEEL_ID, REAR_COUNTS_PER_MILE),
        ):
            wheel = wheel_packet(SIMULATED_MPH, counts_per_mile, elapsed, tick)
            gm.send(frame_bytes(can_id, wheel * 2))
        holley.send(fuel_frame)
        tick += 1


def check_window(holley, expected):
    measured = read_holley_float(holley, ROLLING_MPG_ID, 4.0)
    if measured is None:
        raise RuntimeError("No rolling MPG received on Holley CAN ID 0x1E216002.")
    if not math.isclose(measured, expected, rel_tol=0.03):
        raise RuntimeError(f"Expected {expected:.2f} MPG, got {measured:.2f} MPG.")
    print(f"PASS received {measured:.2f} MPG (expected {expected:.2f})", flush=True)
    return measured


def send_fuel_level(gm, raw_level):
    payload = bytes([0, 0, 0, 0, 0, raw_level, 0, 0])
    frame = frame_bytes(GM_FUEL_LEVEL_ID, payload)
    # Keep the level fresh across a one-second gateway publish interval.
    for _ in range(20):
        gm.send(frame)
        time.sleep(0.1)


def check_distance_to_empty(gm, holley):
    configure_receiver(holley, HOLLEY_FUEL_LEVEL_ID)
    probe_level = 192
    send_fuel_level(gm, probe_level)
    echoed_level = read_holley_float(holley, HOLLEY_FUEL_LEVEL_ID, 1.3)
    if echoed_level is None or not math.isclose(echoed_level, probe_level * 100 / 255, abs_tol=0.05):
        raise RuntimeError("GM fuel-level probe failed. The gateway did not echo can0 frame 0x4D1 "
                           "on Holley ID 0x1E202001. Check GM CAN1 and Pi can0 at 500 kbps.")
    print(f"PASS GM fuel level reached gateway CAN1 ({echoed_level:.2f}%)", flush=True)
    configure_receiver(holley, ROLLING_MPG_ID)
    print("Building a valid rolling MPG reference", flush=True)
    drive(gm, holley, 5.8, 30.0)
    time.sleep(STATUS_INTERVAL)
    mpg = read_holley_float(holley, ROLLING_MPG_ID, 4.0)
    if mpg is None or mpg * 26 <= 40:
        raise RuntimeError("A valid rolling MPG with more than 40 miles of full-tank range is required.")

    print(f"Using {mpg:.2f} MPG from Holley CAN Input #6", flush=True)
    configure_receiver(holley, DISTANCE_TO_EMPTY_ID)
    # Choose a nonzero fuel level with less than 20 miles of unreserved range.
    low = int(10.0 * 255 / (mpg * 26))
    levels = [("Full tank", 255), ("Half tank", 128)]
    if low:
        levels.append(("Below reserve", low))
    levels.append(("Empty", 0))
    for label, raw_level in levels:
        send_fuel_level(gm, raw_level)

        measured = read_holley_float(holley, DISTANCE_TO_EMPTY_ID, 1.35)
        expected = max(0.0, 26.0 * raw_level / 255.0 * mpg - 20.0)
        if measured is None:
            raise RuntimeError("GM fuel level and rolling MPG passed, but no distance-to-empty frame "
                               "appeared on Holley CAN Input #7 (0x1E21A002). Verify the gateway "
                               "dashboard has the Distance to empty (20 mi reserve) row.")
        if not math.isclose(measured, expected, rel_tol=0, abs_tol=0.10):
            raise RuntimeError(f"{label}: expected {expected:.2f} mi, received {measured:.2f} mi.")
        print(f"PASS Input #7 {label}: {measured:.2f} mi (expected {expected:.2f})", flush=True)

    time.sleep(2.75)
    if read_holley_float(holley, DISTANCE_TO_EMPTY_ID, 2.0) is not None:
        raise RuntimeError("Distance to empty continued transmitting after GM fuel level expired.")
    print("PASS Input #7 stops when GM fuel level expires", flush=True)
    check_fuel_economy_timing(gm, holley)


def check_output_timing(label, samples):
    if len(samples) < 2 or samples[-1][0] <= samples[0][0]:
        raise RuntimeError(f"{label}: too few timed CAN frames to measure transmit timing.")
    gaps = [current[0] - previous[0] for previous, current in zip(samples, samples[1:])]
    hz = len(gaps) / sum(gaps)
    expected_count = 10 * FUEL_ECONOMY_OBSERVATION_SECONDS
    if (abs(len(samples) - expected_count) > 8 or not 9.0 <= hz <= 10.8
            or not all(0.060 <= gap <= 0.160 for gap in gaps)):
        raise RuntimeError(f"{label}: expected 10 Hz, received {len(samples)} frames at {hz:.2f} Hz "
                           f"with gaps of {min(gaps) * 1000:.1f}–{max(gaps) * 1000:.1f} ms.")

    changes = [current[0] for previous, current in zip(samples, samples[1:]) if current[1] != previous[1]]
    intervals = [current - previous for previous, current in zip(changes, changes[1:])]
    if len(changes) < 6 or not all(0.75 <= gap <= 1.25 for gap in intervals):
        observed = ", ".join(f"{gap:.2f}" for gap in intervals[:8]) or "none"
        raise RuntimeError(f"{label}: expected one value change per second. Saw {len(changes)} changes "
                           f"with intervals in seconds of {observed}.")
    print(f"PASS {label}: {hz:.2f} Hz, median recalculation interval {statistics.median(intervals):.2f} s",
          flush=True)


def check_fuel_economy_timing(gm, holley):
    print("Checking Inputs #6 and #7 while simulated idle burns fuel", flush=True)
    configure_receiver(holley, ROLLING_MPG_ID, DISTANCE_TO_EMPTY_ID)
    holley.setblocking(False)
    samples = {ROLLING_MPG_ID: [], DISTANCE_TO_EMPTY_ID: []}
    fuel_level = frame_bytes(GM_FUEL_LEVEL_ID, bytes([0, 0, 0, 0, 0, 255, 0, 0]))
    fuel_flow = frame_bytes(FUEL_FLOW_ID, holley_value(30.0 * POUNDS_PER_GALLON), extended=True)
    settle, observation = 1.5, FUEL_ECONOMY_OBSERVATION_SECONDS
    start = time.monotonic()
    for tick in range(int((settle + observation) / WHEEL_PERIOD)):
        due = start + tick * WHEEL_PERIOD
        delay = due - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        front = wheel_packet(0, FRONT_COUNTS_PER_MILE, 0, tick)
        gm.send(frame_bytes(FRONT_WHEEL_ID, front * 2))
        gm.send(fuel_level)
        holley.send(fuel_flow)

        while True:
            try:
                frame = holley.recv(CAN_FRAME.size)
            except BlockingIOError:
                break
            elapsed = time.monotonic() - start
            if settle <= elapsed < settle + observation:
                input_id, value = decode_holley_float(frame)
                if input_id in samples:
                    samples[input_id].append((elapsed, value))

    check_output_timing("Holley Input #6 rolling MPG", samples[ROLLING_MPG_ID])
    check_output_timing("Holley Input #7 distance to empty", samples[DISTANCE_TO_EMPTY_ID])


def confirm_power_step(args, step, message):
    if args.browser:
        print(f"BENCH_PROMPT {step}", flush=True)
        input()
    else:
        input(message)


def run(args):
    with socket.socket(AF_CAN, socket.SOCK_RAW, CAN_RAW) as gm, \
         socket.socket(AF_CAN, socket.SOCK_RAW, CAN_RAW) as holley:
        gm.bind((args.gm,))
        holley.bind((args.holley,))
        configure_receiver(holley, ROLLING_MPG_ID)
        if args.distance_to_empty:
            check_distance_to_empty(gm, holley)
            return
        print("Checking rolling MPG replies on Holley CAN", flush=True)
        drive(gm, holley, 3.0, 30.0)
        if args.fresh_history and read_holley_float(holley, ROLLING_MPG_ID, 3.0) is not None:
            raise RuntimeError("Rolling MPG appeared before five miles on an empty history.")
        time.sleep(STATUS_INTERVAL)
        drive(gm, holley, 2.8, 30.0)
        if args.fresh_history:
            check_window(holley, 30.0)
            print("PASS rolling MPG became available after five miles", flush=True)
        elif read_holley_float(holley, ROLLING_MPG_ID, 4.0) is None:
            raise RuntimeError("No rolling MPG frames after five miles. Check the test firmware and CAN wiring.")
        time.sleep(STATUS_INTERVAL)
        for miles, stimulus_mpg, expected, label in (
            (302.0, 30.0, 30.0, "Fill the 300-mile window"),
            (150.0, 15.0, 20.0, "Mix 150 miles at each fuel rate"),
            (152.0, 15.0, 15.0, "Replace the older fuel history"),
        ):
            print(f"{label} ({miles:g} synthetic miles at {stimulus_mpg:g} MPG)", flush=True)
            drive(gm, holley, miles, stimulus_mpg)
            time.sleep(STATUS_INTERVAL)
            check_window(holley, expected)

        print("Waiting 65 seconds for a flash checkpoint. Keep the gateway powered.", flush=True)
        time.sleep(FLASH_SETTLE_SECONDS)
        saved = check_window(holley, 15.0)

        confirm_power_step(args, "off", "Turn the gateway off, then press Enter while it is still off. ")
        if read_holley_float(holley, ROLLING_MPG_ID, 3.0) is not None:
            raise RuntimeError("Rolling MPG was still transmitting with the gateway expected to be off.")
        confirm_power_step(args, "on", "Turn the gateway back on, then press Enter. ")
        restored = read_holley_float(holley, ROLLING_MPG_ID, 20.0)
        if restored is None:
            raise RuntimeError("No rolling MPG received after power returned.")
        if not math.isclose(restored, saved, rel_tol=0, abs_tol=0.02):
            raise RuntimeError(f"Expected saved {saved:.2f} MPG after reboot, got {restored:.2f} MPG.")
        print(f"PASS restored {restored:.2f} MPG on Holley CAN before any new stimulus", flush=True)


def run_mpg_test(args):
    try:
        run(args)
    except (OSError, RuntimeError, ValueError, EOFError) as error:
        print(f"FAIL MPG bench: {error}", file=sys.stderr, flush=True)
        return 1
    return 0


def run_full_suite(args):
    try:
        standard = run_all(args.gm, args.holley, False, args.stimulus_hz)
    except OSError as error:
        print(f"FAIL standard gateway regression: {error}", file=sys.stderr, flush=True)
        standard = 1
    results = [("Standard gateway regression", standard)]
    for label, distance_to_empty in (("Distance to empty", True), ("Rolling MPG and power-cycle restore", False)):
        print(f"\n=== {label} ===", flush=True)
        scenario = argparse.Namespace(**vars(args))
        scenario.distance_to_empty = distance_to_empty
        results.append((label, run_mpg_test(scenario)))
    print("\nRegression summary", flush=True)
    for label, result in results:
        print(f"{'PASS' if result == 0 else 'FAIL'} {label}", flush=True)
    return int(any(result for _, result in results))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gm", default="can0", help="GM SocketCAN interface (default: can0)")
    parser.add_argument("--holley", default="can1", help="Holley SocketCAN interface (default: can1)")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--distance-to-empty", action="store_true",
                      help="check the 20-mile reserve and Holley CAN Input #7")
    mode.add_argument("--all-tests", action="store_true", help="run standard, range and rolling MPG tests")
    mode.add_argument("--fresh-history", action="store_true",
                        help="verify the five-mile threshold on a gateway with empty MPG history")
    parser.add_argument("--stimulus-hz", type=float, choices=(5, 10), default=10,
                        help="standard regression stimulus rate with --all-tests")
    parser.add_argument("--browser", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not sys.platform.startswith("linux"):
        parser.error("this test opens Linux SocketCAN interfaces")
    if args.gm == args.holley:
        parser.error("GM and Holley must use separate interfaces")
    return run_full_suite(args) if args.all_tests else run_mpg_test(args)


if __name__ == "__main__":
    raise SystemExit(main())
