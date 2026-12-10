#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Measure Lionel RTC drift relative to the PC's UTC clock using read-only CAT."""
import argparse
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import socket
import time

import serial
from serial.tools import list_ports

from set_lionel_utc import command, find_lionel_port


@dataclass(frozen=True)
class Tick:
    rtc: int       # UTC second that just started
    earliest: float  # PC Unix times bracketing the physical RTC transition
    latest: float

    @property
    def midpoint(self):
        return (self.earliest + self.latest) / 2

    @property
    def error(self):
        return (self.latest - self.earliest) / 2


def observe(link):
    previous = None
    ticks = []
    deadline = time.monotonic() + 10
    start_pc, start_mono = time.time(), time.monotonic()
    while len(ticks) < 3 and time.monotonic() < deadline:
        before = time.time()
        second = int(command(link, "ZZUT").timestamp())
        after = time.time()
        if abs((after - start_pc) - (time.monotonic() - start_mono)) > 0.02 or after < before:
            raise RuntimeError("PC clock stepped while reading RTC ticks. Repeat the measurement.")
        if previous is not None and second != previous[0]:
            if second != previous[0] + 1:
                raise RuntimeError("RTC jumped or CAT missed a second. Repeat the observation.")
            # The old value was sampled after its request began. The new
            # value was sampled before its reply ended. Both delays matter.
            ticks.append(Tick(second, previous[1], after))
        previous = second, before
        time.sleep(0.025)
    if len(ticks) < 3:
        raise RuntimeError("could not observe three consecutive RTC ticks")
    return min(ticks, key=lambda tick: tick.error)


def capture(port):
    with serial.Serial(port, 115200, timeout=1, write_timeout=1, exclusive=True) as link:
        tick = observe(link)
    stamp = datetime.fromtimestamp(tick.midpoint, timezone.utc).isoformat(timespec="milliseconds")
    print(f"{stamp}  Lionel minus PC: {tick.rtc - tick.midpoint:+.3f} s "
          f"(CAT timing bound ±{tick.error:.3f} s)", flush=True)
    return tick


def rate(first, last):
    seconds = last.rtc - first.rtc
    shortest = last.earliest - first.latest
    longest = last.latest - first.earliest
    if shortest <= 0 or seconds <= 0:
        raise ValueError("the second observation must follow the first with both clocks running")
    elapsed = last.midpoint - first.midpoint
    ppm = (seconds - elapsed) / elapsed * 1e6
    lower = (seconds - longest) / longest * 1e6
    upper = (seconds - shortest) / shortest * 1e6
    return ppm, lower, upper


def report(first, last):
    ppm, lower, upper = rate(first, last)
    print(f"Elapsed: {(last.midpoint - first.midpoint) / 3600:.3f} h")
    print(f"RTC drift: {ppm:+.2f} ppm  ({ppm * .0864:+.3f} s/day; positive = gains)")
    print(f"Range from CAT timing: {lower:+.2f} to {upper:+.2f} ppm")
    if lower <= 0 <= upper:
        print("Timing uncertainty includes zero. A longer interval can resolve smaller drift.")


def duration_arg(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError("duration must be a positive number of seconds")
    return seconds


def main():
    parser = argparse.ArgumentParser(description=__doc__, epilog=(
        "Use an NTP-synchronized PC. Turn off Settings > Time > Autoset during the test "
        "and keep the RTC powered. Any clock set between observations invalidates the result."))
    parser.add_argument("--port", help="Lionel CAT device (default: autodetect)")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--baseline", type=Path, metavar="FILE",
                       help="first run creates a baseline; repeat with the same file to compare")
    group.add_argument("--duration", type=duration_arg, metavar="SECONDS",
                       help="wait between observations in one run (default: 86400)")
    args = parser.parse_args()
    try:
        port = args.port or find_lionel_port()
        print("Use the same synchronized PC and keep RTC Autoset off throughout.", flush=True)
        if args.baseline:
            identity = next((p.serial_number for p in list_ports.comports()
                             if Path(p.device).resolve() == Path(port).resolve()), None)
            source = {"pc": socket.gethostname(), "receiver": identity or str(Path(port).resolve())}
            if args.baseline.exists():
                data = json.loads(args.baseline.read_text())
                if data["source"] != source:
                    raise ValueError("baseline belongs to another PC or receiver")
                report(Tick(**data["tick"]), capture(port))
            else:
                first = capture(port)
                with args.baseline.open("x") as f:
                    json.dump({"source": source, "tick": asdict(first)}, f, indent=2)
                    f.write("\n")
                print(f"Baseline saved to {args.baseline}. Repeat after 24–48 hours.")
        else:
            duration = args.duration or 86400
            # CLOCK_BOOTTIME includes suspend on Linux, like the RTC.
            elapsed_clock = time.CLOCK_BOOTTIME if hasattr(time, "CLOCK_BOOTTIME") else time.CLOCK_MONOTONIC
            start_gap = time.time() - time.clock_gettime(elapsed_clock)
            first = capture(port)
            print(f"Waiting {duration:g} s with CAT released.", flush=True)
            time.sleep(duration)
            last = capture(port)
            if abs(time.time() - time.clock_gettime(elapsed_clock) - start_gap) > 0.1:
                raise RuntimeError("PC wall clock stepped or elapsed time was discontinuous. Repeat the test.")
            report(first, last)
    except (OSError, ValueError, RuntimeError, TypeError, KeyError) as error:
        parser.exit(1, f"RTC drift measurement failed: {error}\n")


if __name__ == "__main__":
    main()
