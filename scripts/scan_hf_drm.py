#!/usr/bin/env python3
"""Scan HF DRM continuously over Lionel USB CAT and archive to its microSD."""

import argparse
from dataclasses import dataclass
from datetime import datetime, timezone
from decimal import Decimal, InvalidOperation
import math
from pathlib import Path
import re
import signal
import sys
import time
from urllib.request import Request, urlopen

import serial

from set_lionel_utc import find_lionel_port
from update_drm_schedule import SHORTWAVE_SOURCE, read_schedule, utc_minute


@dataclass(frozen=True)
class Slot:
    hz: int
    name: str
    start: int
    end: int
    days: frozenset[int]

    def active(self, now):
        minute = now.hour * 60 + now.minute
        weekday = now.weekday()
        if self.end < self.start:
            return (minute >= self.start and weekday in self.days
                    or minute < self.end and (weekday - 1) % 7 in self.days)
        return self.start <= minute < self.end and weekday in self.days


def hf_frequency(value):
    try:
        hz = Decimal(value) * 1000
        if hz.is_finite() and 3_000_000 <= hz < 30_000_000 and hz == int(hz):
            return int(hz)
    except (InvalidOperation, ValueError):
        pass
    raise argparse.ArgumentTypeError("enter a frequency from 3000 to below 30000 kHz, in whole Hz")


def positive_seconds(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError("enter a positive number of seconds")
    return seconds


def utc_now():
    return datetime.now(timezone.utc)


def log(message):
    stamp = utc_now().isoformat(timespec="seconds").replace("+00:00", "Z")
    print(f"{stamp} {message}", flush=True)


def schedule_days(label):
    if label == "Daily":
        return frozenset(range(7))
    weekdays = {name: index for index, name in enumerate(("Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"))}
    days = set()
    for token in re.split(r"[,\s]+", label):
        start, sep, end = token.partition("-")
        if start not in weekdays or sep and end not in weekdays:
            return frozenset()
        first = weekdays[start]
        count = (weekdays[end] - first) % 7 + 1 if sep else 1
        days.update((first + step) % 7 for step in range(count))
    return frozenset(days)


def local_schedule(path):
    text = path.read_text(encoding="utf-8-sig")
    if "[DRMSchedule]" not in text:
        raise ValueError(f"{path} is missing the [DRMSchedule] header")
    slots = []
    for block in re.split(r"(?m)^[ \t]*StartStopTimeUTC[ \t]*=", text)[1:]:
        window, *lines = block.splitlines()
        fields = dict(tuple(part.strip() for part in line.split("=", 1)) for line in lines if "=" in line)
        hz = Decimal(fields["Frequency"]) * 1000
        if not hz.is_finite() or not 3_000_000 <= hz < 30_000_000:
            continue
        if hz != int(hz):
            raise ValueError(f"{path}: frequency must resolve to whole Hz")
        mask = fields["Days[SMTWTFS]"]
        if not re.fullmatch(r"[01]{7}", mask) or not re.fullmatch(r"\d{4}-\d{4}", window.strip()):
            raise ValueError(f"{path}: invalid time or day mask for {hz / 1000} kHz")
        start, end = map(utc_minute, window.strip().split("-"))
        days = frozenset((i + 6) % 7 for i, bit in enumerate(mask) if bit == "1")
        slots.append(Slot(int(hz), fields["Programme"], start, end, days))
    return slots


def online_schedule():
    request = Request(SHORTWAVE_SOURCE, headers={"User-Agent": "Lionel DRM schedule scanner"})
    with urlopen(request, timeout=15) as response:
        edition, updated, rows = read_schedule(response.read().decode("utf-8"))
    log(f"Loaded DRM Reception Project {edition} schedule, updated {updated}")
    return [Slot(khz * 1000, name, start, end, schedule_days(days))
            for khz, name, _, start, end, days in rows if 3000 <= khz < 30000]


@dataclass(frozen=True)
class Status:
    hz: int
    locked: bool
    card_ready: bool
    files_saved: int
    name: str


class Monitor:
    def __init__(self, link):
        self.link = link
        self.tuned = False

    def read(self):
        raw = self.link.read_until(b";", 64)
        if raw == b"?;":
            raise RuntimeError("Lionel rejected the command. Use the DRM microSD build with PSRAM and leave it at Home.")
        if raw == b"ZZDRERR;":
            return None
        if not raw.startswith(b"ZZDR,") or not raw.endswith(b";"):
            raise RuntimeError(f"No valid DRM monitor reply from Lionel ({raw!r})")
        hz, locked, card, files, name = raw[5:-1].decode("utf-8").split(",", 4)
        return Status(int(hz), locked == "1", card == "1", int(files), name.strip())

    def status(self):
        self.link.write(b"ZZDR;")
        state = self.read()
        if state is None:
            raise RuntimeError("Unexpected tune error in status reply")
        return state

    def tune(self, hz):
        self.tuned = True
        self.link.write(f"ZZDR{hz:011};".encode("ascii"))
        state = self.read()
        if state is None:
            return False
        if state.hz != hz:
            raise RuntimeError("Lionel did not select the requested frequency")
        return True

    def stop(self):
        if not self.tuned:
            return
        self.link.write(b"ZZDR0;")
        # A Ctrl-C during tuning can leave one earlier reply ahead of Stop.
        for _ in range(2):
            state = self.read()
            if state is not None and state.hz == 0:
                self.tuned = False
                return
        raise RuntimeError("Lionel did not confirm stopping")


def scan(monitor, args, slots):
    initial = monitor.status()
    if initial.hz:
        raise RuntimeError("Lionel already has an HF DRM monitor running")
    last_saved = initial.files_saved
    log("Scanning HF DRM. Press Ctrl-C to stop. Broadcast files are saved on Lionel's microSD.")
    while True:
        now = utc_now()
        frequencies = dict.fromkeys(args.frequency, "Manual frequency")
        for slot in slots:
            if slot.active(now):
                frequencies.setdefault(slot.hz, slot.name)
        log(f"Scan pass: {len(frequencies)} candidate frequencies")
        for hz, scheduled_name in frequencies.items():
            if hz not in args.frequency and not any(slot.hz == hz and slot.active(utc_now()) for slot in slots):
                continue
            frequency = f"{hz / 1000:g} kHz"
            log(f"Checking {frequency}  {scheduled_name}")
            if not monitor.tune(hz):
                log(f"Unable to tune {frequency}")
                continue
            deadline = time.monotonic() + args.probe_seconds
            seen = locked = card_warned = False
            while time.monotonic() < deadline:
                state = monitor.status()
                if state.hz != hz:
                    raise RuntimeError("Lionel left the monitor session")
                if state.locked and not locked:
                    log(f"FOUND {frequency}  {state.name or scheduled_name}")
                    if not seen:
                        deadline = time.monotonic() + args.dwell_seconds
                    seen = True
                elif locked and not state.locked:
                    log(f"Signal faded at {frequency}")
                locked = state.locked
                if seen and not state.card_ready and not card_warned:
                    log("microSD archive is waiting for the card")
                    card_warned = True
                if state.files_saved != last_saved:
                    added = (state.files_saved - last_saved) % 2**32
                    total = (state.files_saved - initial.files_saved) % 2**32
                    log(f"microSD saved {added} new file(s), {total} this run")
                    last_saved = state.files_saved
                time.sleep(min(1.0, max(0.0, deadline - time.monotonic())))
            if not seen:
                log(f"No DRM lock at {frequency}")
        monitor.stop()
        time.sleep(args.pause_seconds)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="USB CAT port, for example /dev/ttyACM0")
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--schedule", type=Path, help="Local Dream-format DRMSchedule.ini")
    source.add_argument("--frequency", type=hf_frequency, action="append", default=[],
                        metavar="KHZ", help="Scan only this frequency. Repeat for multiple frequencies.")
    parser.add_argument("--probe-seconds", type=positive_seconds, default=10, help="Wait for DRM lock (default 10)")
    parser.add_argument("--dwell-seconds", type=positive_seconds, default=180,
                        help="Stay on a detected station so its files can arrive (default 180)")
    parser.add_argument("--pause-seconds", type=positive_seconds, default=15, help="Pause between passes (default 15)")
    args = parser.parse_args()

    def stop_on_signal(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop_on_signal)
    try:
        slots = [] if args.frequency else local_schedule(args.schedule) if args.schedule else online_schedule()
        if not (slots or args.frequency):
            raise ValueError("No HF entries in the schedule")
        with serial.Serial(args.port or find_lionel_port(), 115200, timeout=3, write_timeout=3,
                           exclusive=True) as link:
            monitor = Monitor(link)
            try:
                scan(monitor, args, slots)
            finally:
                monitor.stop()
    except KeyboardInterrupt:
        log("Stopped HF DRM scan")
        return 0
    except (OSError, ValueError, RuntimeError, InvalidOperation, KeyError) as error:
        print(f"HF DRM scan: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
