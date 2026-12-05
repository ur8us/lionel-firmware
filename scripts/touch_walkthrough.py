#!/usr/bin/env python3
"""Guide a physical touch test and record the receiver's live debug trace."""

import argparse
import hashlib
import json
import os
from datetime import datetime, timezone
from pathlib import Path
import shutil
import signal
import subprocess
import threading
import time


PROJECT = Path(__file__).resolve().parents[1]
STEPS = [
    ("idle", "Start at Home. Leave the screen untouched for five seconds.", "No screen or button changes."),
    ("more", "Tap More once, then lift your finger.", "The More menu opens."),
    ("settings", "Tap Settings once.", "Settings opens."),
    ("back", "Tap Back to More, then Back to Home.", "Each tap returns one screen."),
    ("am", "Open Mode. Tap AM once, then lift.", "Only AM highlights and the receiver returns home in AM."),
    ("drag", "Open Mode. Press USB, drag over CW, then lift.", "USB keeps its frame while held and is selected on release."),
    ("keypad", "From Home tap the frequency. Tap 2, then 4 quickly. Check the digits, then tap Cancel.", "Both digits appear in order and Cancel preserves the frequency."),
    ("audio", "From Home tap Audio. Drag the volume slider up and down several times. Restore the volume, then tap Back.", "The slider follows the finger and Back returns home."),
    ("rapid", "From Home repeat More, Back, Audio, Back at your normal speed three times.", "Every tap opens the right screen once."),
    ("rotation", "Turn Lionel another way, if practical. Once the display settles, repeat More, Back and Audio, Back.", "The visible buttons still respond correctly."),
    ("restore", "Return to your original mode and orientation. Add any final observations.", "The receiver is back in your original setup."),
]


def utc():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--elf", type=Path, default=PROJECT / "artifacts/lionel.elf",
                        help="ELF matching the firmware currently on Lionel")
    parser.add_argument("--out", type=Path, help="directory for this capture")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--capture-only", type=float, metavar="SECONDS",
                        help="record for this long without walkthrough prompts")
    modes.add_argument("--continuous", action="store_true",
                       help="record normal menu use without prompts until interrupted")
    args = parser.parse_args()
    if args.capture_only is not None and args.capture_only <= 0:
        parser.error("--capture-only must be positive")
    return args


def main():
    args = arguments()
    elf = args.elf.expanduser().resolve()
    if not elf.is_file():
        raise SystemExit(f"Firmware ELF missing at {elf}. Pass the ELF for the installed build with --elf.")
    probe_rs = shutil.which("probe-rs")
    if probe_rs is None:
        raise SystemExit("probe-rs is required. Connect Lionel's USB debug probe before running the script.")

    output = args.out or PROJECT / "artifacts/touch" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    output = output.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    trace_path = output / "firmware.log"
    steps_path = output / "steps.jsonl"
    command = [
        probe_rs, "attach", "--chip", "RP235x", "--protocol", "swd", "--speed", "4000",
        "--no-catch-reset", "--no-catch-hardfault", str(elf),
    ]
    received = threading.Event()
    with (output / "session.json").open("x", encoding="utf-8") as session:
        json.dump({
            "started_utc": utc(), "elf": str(elf),
            "elf_sha256": hashlib.sha256(elf.read_bytes()).hexdigest(),
            "command": command,
        }, session, indent=2)
        session.write("\n")
    with trace_path.open("x", encoding="utf-8", buffering=1) as trace, \
            steps_path.open("x", encoding="utf-8", buffering=1) as steps:
        process = subprocess.Popen(
            command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, encoding="utf-8", errors="replace", bufsize=1,
            start_new_session=True, env={**os.environ, "NO_COLOR": "1"},
        )

        def mark(step, event, **details):
            record = {"utc": utc(), "elapsed_ms": round((time.monotonic() - started) * 1000),
                      "step": step, "event": event, **details}
            steps.write(json.dumps(record, ensure_ascii=False) + "\n")

        def collect():
            for line in process.stdout:
                trace.write(f"{utc()} +{(time.monotonic() - started) * 1000:09.1f} ms {line}")
                if any(marker in line for marker in ("UI stats:", "panel touch:", "panel shown:", "touch I2C:", "touch wire:")):
                    received.set()

        reader = threading.Thread(target=collect, daemon=True)
        reader.start()
        print(f"Recording to {output}", flush=True)
        try:
            deadline = time.monotonic() + 12
            while not received.wait(.2):
                if process.poll() is not None:
                    raise RuntimeError(f"The debug probe stopped. See {trace_path}.")
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"No receiver trace arrived. Check the probe and matching ELF. See {trace_path}.")
            mark("session", "attached")
            if args.continuous:
                mark("passive", "start")
                process.wait()
                raise RuntimeError(f"The debug probe stopped. See {trace_path}.")
            elif args.capture_only is not None:
                mark("passive", "start")
                time.sleep(args.capture_only)
                mark("passive", "end")
            else:
                print("Use your finger on Lionel. This script does not send touches, reset the receiver, or flash it.")
                print("After each step, press Enter or type what went wrong. Type q to stop.")
                for step, action, expected in STEPS:
                    if process.poll() is not None:
                        raise RuntimeError(f"The debug probe stopped. See {trace_path}.")
                    mark(step, "start", action=action, expected=expected)
                    print(f"\n{action}\nExpected: {expected}")
                    note = input("Observation, or Enter: ").strip()
                    mark(step, "end", observation=note)
                    if note.lower() == "q":
                        break
            if process.poll() is not None:
                raise RuntimeError(f"The debug probe stopped. See {trace_path}.")
            mark("session", "finished")
        except (KeyboardInterrupt, EOFError):
            mark("session", "stopped")
        except RuntimeError as error:
            mark("session", "error", message=str(error))
            print(error)
            return 1
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    try:
                        process.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
            reader.join()
            process.stdout.close()
    print(f"Saved {trace_path.name}, {steps_path.name} and session.json in {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
