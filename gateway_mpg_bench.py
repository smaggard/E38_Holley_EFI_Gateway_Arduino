#!/usr/bin/env python3
"""Verify the gateway's rolling MPG and flash restore on an isolated Pi bench."""

import argparse
import json
import math
import socket
import sys
import time
from urllib.request import ProxyHandler, build_opener

from gateway_can_bench import (
    AF_CAN,
    CAN_RAW,
    FRONT_COUNTS_PER_MILE,
    FRONT_WHEEL_ID,
    FUEL_FLOW_ID,
    REAR_COUNTS_PER_MILE,
    REAR_WHEEL_ID,
    frame_bytes,
    holley_value,
    wheel_packet,
)

SIMULATED_MPH = 240.0
POUNDS_PER_GALLON = 0.750 * 8.3454
WHEEL_PERIOD = 0.010
STATUS_INTERVAL = 1.25


def read_status(opener, url):
    with opener.open(url, timeout=2) as response:
        status = json.load(response)
    try:
        mpg = status["rollingMpg"]
        for key in ("miles", "gallons", "mpg", "saves", "saved", "restored"):
            mpg[key]
        return mpg if status["ready"] else None
    except KeyError as error:
        raise RuntimeError("Flash firmware with rolling MPG diagnostics before running this test.") from error


def wait_for_status(opener, url, predicate, timeout, description):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            mpg = read_status(opener, url)
        except OSError:
            mpg = None
        if mpg is not None and predicate(mpg):
            return mpg
        time.sleep(STATUS_INTERVAL)
    raise RuntimeError(f"Timed out waiting for {description}.")


def drive(gm, holley, miles, mpg):
    """Send continuous synthetic wheel pulses and gasoline-referenced fuel flow."""
    duration = miles * 3600 / SIMULATED_MPH
    flow = SIMULATED_MPH / mpg * POUNDS_PER_GALLON
    fuel_frame = frame_bytes(FUEL_FLOW_ID, holley_value(flow), extended=True)
    start = time.monotonic()
    tick = 0
    while tick * WHEEL_PERIOD < duration:
        due = start + tick * WHEEL_PERIOD
        delay = due - time.monotonic()
        if delay > 0:
            time.sleep(delay)
        elapsed = time.monotonic() - start
        if elapsed >= duration:
            break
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


def check_window(mpg, expected):
    miles, gallons = mpg["miles"], mpg["gallons"]
    if not math.isclose(miles, 10.0, abs_tol=0.02) or gallons <= 0.0:
        raise RuntimeError(f"Expected a full 10-mile window with fuel used, got {miles:.3f} mi and {gallons:.6f} gal.")
    measured = mpg["mpg"]
    if measured is None or not math.isclose(measured, miles / gallons, abs_tol=0.002):
        raise RuntimeError("Dashboard MPG differs from the rolling distance and fuel totals.")
    if not math.isclose(measured, expected, rel_tol=0.03):
        raise RuntimeError(f"Expected {expected:.2f} MPG, got {measured:.2f} MPG.")
    print(f"PASS {miles:.3f} mi / {gallons:.6f} gal = {measured:.2f} MPG (expected {expected:.2f})",
          flush=True)


def run(args, opener):
    url = args.dashboard.rstrip("/") + "/api/status"
    wait_for_status(opener, url, lambda _: True, 15, "the gateway dashboard")
    with socket.socket(AF_CAN, socket.SOCK_RAW, CAN_RAW) as gm, \
         socket.socket(AF_CAN, socket.SOCK_RAW, CAN_RAW) as holley:
        gm.bind((args.gm,))
        holley.bind((args.holley,))
        for miles, stimulus_mpg, expected, label in (
            (10.4, 30.0, 30.0, "Fill the 10-mile window"),
            (5.0, 15.0, 20.0, "Mix five miles at each fuel rate"),
            (5.4, 15.0, 15.0, "Replace the older fuel history"),
        ):
            print(f"{label} ({miles:g} synthetic miles at {stimulus_mpg:g} MPG)", flush=True)
            drive(gm, holley, miles, stimulus_mpg)
            time.sleep(STATUS_INTERVAL)
            status = wait_for_status(opener, url, lambda _: True, 10, "the MPG calculation")
            check_window(status, expected)

    print("Waiting for the final MPG checkpoint in flash (up to 75 seconds).", flush=True)
    saved = wait_for_status(opener, url, lambda s: s["saved"] and s["saves"] > 0, 75, "a saved window")
    check_window(saved, 15.0)
    input("Turn gateway power off and back on, reconnect the Pi to its Wi-Fi, then press Enter. ")
    restored = wait_for_status(
        opener, url, lambda s: s["restored"] and s["saves"] == 0, 90,
        "the restored window after reboot",
    )
    for key in ("miles", "gallons", "mpg"):
        if not math.isclose(restored[key], saved[key], rel_tol=0, abs_tol=0.000002):
            raise RuntimeError(f"Restored {key} differs from the checkpoint: {saved[key]} → {restored[key]}")
    check_window(restored, 15.0)
    print("PASS rolling MPG restored from flash after power cycle", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gm", default="can0", help="GM SocketCAN interface (default: can0)")
    parser.add_argument("--holley", default="can1", help="Holley SocketCAN interface (default: can1)")
    parser.add_argument("--dashboard", default="http://192.168.4.1", help="gateway dashboard base URL")
    args = parser.parse_args()
    if not sys.platform.startswith("linux"):
        parser.error("this test opens Linux SocketCAN interfaces")
    if args.gm == args.holley:
        parser.error("GM and Holley must use separate interfaces")
    try:
        run(args, build_opener(ProxyHandler({})))
    except (OSError, RuntimeError, ValueError, EOFError) as error:
        print(f"FAIL rolling MPG bench: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
