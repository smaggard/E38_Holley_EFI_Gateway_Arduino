#!/usr/bin/env python3
"""Browser controls for the Raspberry Pi gateway bench tester."""

import argparse
from collections import deque
from dataclasses import dataclass, field
import math
import os
from pathlib import Path
import re
import secrets
import subprocess
import sys
from threading import Lock, Thread
import time

from flask import Flask, Response, jsonify, render_template, request
from waitress import serve

from gateway_can_bench import SCENARIO_MIN_SECONDS


BENCH_SCRIPT = Path(__file__).with_name("gateway_can_bench.py")
MPG_SCRIPT = Path(__file__).with_name("gateway_mpg_bench.py")
MPG_SCENARIO_FLAGS = {
    "all": "--all-tests",
    "distance-to-empty": "--distance-to-empty",
    "rolling-mpg": None,
    "rolling-mpg-fresh": "--fresh-history",
}
POWER_STEPS = {"off", "on"}
INTERFACE = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,14}")
ACTIVE_STATES = {"running", "stopping"}
SCENARIO_LABELS = {
    "all": "Full regression suite",
    "distance-to-empty": "Distance to empty",
    "rolling-mpg": "Rolling MPG and power-cycle restore",
    "rolling-mpg-fresh": "Rolling MPG from empty history",
    "steady": "Steady traffic",
    "status": "Holley status and recovery",
    "estimator-load": "Horsepower and torque calculations",
    "log-replay": "112629 fuel cut and flat spot",
    "steering-load": "Power steering load",
    "transmission": "Transmission and locked-shift hold",
    "converter": "Converter slip and pressure",
    "turbolamik": "TurboLamik Stream V2 and GM brake",
    "wheel-faults": "Wheel sensor faults",
    "rear-slip": "Rear-slip boundaries",
    "gm-recovery": "GM outside-air recovery",
}


def bench_command(options):
    """Validate browser input and build the existing CLI's argument vector."""
    if not isinstance(options, dict):
        raise ValueError("Send a JSON object with the bench settings.")
    scenario = options.get("scenario", "all")
    if not isinstance(scenario, str) or scenario not in SCENARIO_LABELS:
        raise ValueError("Choose a valid test scenario.")

    gm = options.get("gm", "can0")
    holley = options.get("holley", "can1")
    for interface in (gm, holley):
        if not isinstance(interface, str) or not INTERFACE.fullmatch(interface):
            raise ValueError("Enter valid SocketCAN interface names.")
    if gm == holley:
        raise ValueError("GM and Holley must use separate interfaces.")

    rate = options.get("stimulus_hz", 10)
    if rate not in (5, 10):
        raise ValueError("Choose a 5 Hz or 10 Hz stimulus rate.")
    if scenario in MPG_SCENARIO_FLAGS:
        if options.get("seconds") is not None:
            raise ValueError("This test uses a fixed sequence.")
        command = [sys.executable, "-u", str(MPG_SCRIPT), f"--gm={gm}", f"--holley={holley}", "--browser"]
        flag = MPG_SCENARIO_FLAGS[scenario]
        if flag:
            command.append(flag)
        if scenario == "all":
            command.append(f"--stimulus-hz={rate}")
        return command, SCENARIO_LABELS[scenario]

    command = [sys.executable, "-u", str(BENCH_SCRIPT),
               f"--gm={gm}", f"--holley={holley}", f"--stimulus-hz={rate}", "--scenario", scenario]

    seconds = options.get("seconds")
    if seconds is not None:
        minimum = SCENARIO_MIN_SECONDS[scenario]
        try:
            duration = float(seconds) if type(seconds) in (float, int) else math.nan
        except OverflowError:
            duration = math.inf
        if not math.isfinite(duration) or duration < minimum:
            raise ValueError(f"Enter a finite duration of at least {minimum:g} seconds.")
        command.extend(["--seconds", str(duration)])
    return command, SCENARIO_LABELS[scenario]


@dataclass
class BenchRun:
    run_id: int
    label: str
    process: subprocess.Popen
    started: float = field(default_factory=time.monotonic)
    finished: float = None
    status: str = "running"
    exit_code: int = None
    lines: deque = field(default_factory=lambda: deque(maxlen=1500))
    next_line: int = 0
    passed: int = 0
    failed: int = 0
    in_summary: bool = False
    prompt: dict = None

    def append(self, line):
        marker, _, step = line.partition(" ")
        if marker == "BENCH_PROMPT" and step in POWER_STEPS:
            if self.status == "running":
                self.prompt = {"id": self.next_line, "step": step}
            line = "Waiting for you to turn gateway power " + step
        if line == "Regression summary":
            self.in_summary = True
        elif line.startswith("==="):
            self.in_summary = False
        if not self.in_summary:
            self.passed += line.startswith("PASS ")
            self.failed += line.startswith("FAIL ")
        self.lines.append(line)
        self.next_line += 1

    def snapshot(self, offset):
        first_line = self.next_line - len(self.lines)
        end_time = self.finished if self.finished is not None else time.monotonic()
        return {
            "id": self.run_id, "label": self.label, "status": self.status,
            "elapsed": round(end_time - self.started, 1),
            "exit_code": self.exit_code, "passed": self.passed, "failed": self.failed,
            "lines": list(self.lines)[max(0, offset - first_line):],
            "next": self.next_line, "truncated": offset < first_line, "prompt": self.prompt,
        }


class BenchRunner:
    def __init__(self):
        self.lock = Lock()
        self.current = None
        self.last_id = 0

    def start(self, command, label):
        with self.lock:
            if self.current and self.current.status in ACTIVE_STATES:
                raise RuntimeError("A bench test is already active.")
            process = subprocess.Popen(
                command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace",
                env={**os.environ, "PYTHONIOENCODING": "utf-8"},
            )
            self.last_id += 1
            run = BenchRun(self.last_id, label, process)
            self.current = run
            Thread(target=self.collect, args=(run,), daemon=True).start()
            return run.run_id

    def collect(self, run):
        with run.process.stdout as output:
            for line in output:
                with self.lock:
                    run.append(line.rstrip("\r\n"))
        exit_code = run.process.wait()
        with self.lock:
            run.process.stdin.close()
            run.prompt = None
            run.exit_code = exit_code
            run.finished = time.monotonic()
            run.status = ("stopped" if run.status == "stopping" else
                          {0: "passed", 1: "failed"}.get(exit_code, "error"))

    def stop(self, run_id):
        with self.lock:
            run = self.current
            if not run or run.run_id != run_id or run.status != "running":
                return False
            if run.process.poll() is not None:
                return False
            try:
                run.process.terminate()
            except ProcessLookupError:
                return False
            run.status = "stopping"
            run.prompt = None
            return True

    def confirm_power(self, run_id, prompt_id):
        with self.lock:
            run = self.current
            if (not run or run.run_id != run_id or run.status != "running" or
                    not run.prompt or run.prompt["id"] != prompt_id or run.process.poll() is not None):
                return False
            try:
                run.process.stdin.write("\n")
                run.process.stdin.flush()
            except OSError:
                return False
            run.prompt = None
            return True

    def snapshot(self, run_id, offset):
        with self.lock:
            run = self.current
            if run is None:
                return {"status": "idle"}
            return run.snapshot(offset if run.run_id == run_id else 0)


def create_app(password):
    app = Flask(__name__)
    app.config["MAX_CONTENT_LENGTH"] = 4096
    runner = BenchRunner()

    @app.before_request
    def authorize():
        auth = request.authorization
        if (not auth or auth.type != "basic" or auth.username != "bench" or
                not secrets.compare_digest((auth.password or "").encode(), password.encode())):
            return Response("Bench login required.", 401,
                            {"WWW-Authenticate": 'Basic realm="Gateway bench"'})

    @app.after_request
    def no_cache(response):
        response.headers["Cache-Control"] = "no-store"
        return response

    @app.get("/")
    def index():
        return render_template("bench.html", scenarios=SCENARIO_LABELS,
                               minimums=SCENARIO_MIN_SECONDS)

    @app.get("/api/run")
    def read_run():
        run_id = request.args.get("id", type=int)
        offset = max(0, request.args.get("offset", default=0, type=int))
        return jsonify(runner.snapshot(run_id, offset))

    @app.post("/api/run")
    def start_run():
        try:
            command, label = bench_command(request.get_json(silent=True))
            return jsonify(id=runner.start(command, label)), 202
        except ValueError as error:
            return jsonify(error=str(error)), 400
        except RuntimeError as error:
            return jsonify(error=str(error)), 409
        except OSError as error:
            return jsonify(error=f"Could not start the bench script: {error}"), 500

    @app.post("/api/run/<int:run_id>/confirm-power")
    def confirm_power(run_id):
        body = request.get_json(silent=True)
        prompt_id = body.get("prompt_id") if isinstance(body, dict) else None
        if type(prompt_id) is not int:
            return jsonify(error="Send the current power prompt ID."), 400
        if not runner.confirm_power(run_id, prompt_id):
            return jsonify(error="This power prompt is no longer active."), 409
        return jsonify(id=run_id), 202

    @app.post("/api/run/<int:run_id>/stop")
    def stop_run(run_id):
        # Require JSON so a cross-origin HTML form cannot stop a run.
        if not request.is_json:
            return jsonify(error="Send a JSON stop request."), 400
        if not runner.stop(run_id):
            return jsonify(error="This test is no longer running."), 409
        return jsonify(id=run_id), 202

    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8000, help="HTTP port (default: 8000)")
    args = parser.parse_args()
    password = os.getenv("BENCH_WEB_PASSWORD")
    print("Browser username: bench", flush=True)
    if not password:
        password = secrets.token_urlsafe(18)
        print(f"Browser password: {password}", flush=True)

    print(f"Gateway bench listening on all IPv4 interfaces at port {args.port}", flush=True)
    serve(create_app(password), host="0.0.0.0", port=args.port)


if __name__ == "__main__":
    main()
