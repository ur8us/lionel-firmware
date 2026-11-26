#!/usr/bin/env python3
"""Run a real Hamlib TS-480 client against the production Lionel CAT parser."""
import os
import pty
import selectors
import shutil
import subprocess
import sys
import tempfile
import time
import tty
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RIGCTL = shutil.which("rigctl") or shutil.which("rigctl-wsjtx")
if not RIGCTL:
    sys.exit("Install Hamlib rigctl or rigctl-wsjtx to run this optional integration test")
subprocess.run(["cargo", "build", "--locked", "-p", "astra918-host", "--bin", "lionel-cat-sim"], cwd=ROOT, check=True)
master, slave = pty.openpty()
tty.setraw(slave)
name = os.ttyname(slave)
trace = bytearray()
simulator = subprocess.Popen([str(ROOT / "target/debug/lionel-cat-sim")], stdin=subprocess.PIPE, stdout=subprocess.PIPE)
with tempfile.TemporaryFile() as stdout, tempfile.TemporaryFile() as stderr:
    rig = subprocess.Popen([RIGCTL, "-m", "2028", "-r", name, "-s", "115200", "-C", "cache_timeout=0", "-vvvv", "f", "m", "F", "7074000", "f", "M", "LSB", "2400", "m"], stdout=stdout, stderr=stderr)
    selector = selectors.DefaultSelector()
    selector.register(master, selectors.EVENT_READ, "rig")
    selector.register(simulator.stdout, selectors.EVENT_READ, "sim")
    deadline = time.monotonic() + 30
    try:
        while rig.poll() is None and time.monotonic() < deadline:
            for key, _ in selector.select(0.1):
                data = os.read(key.fd, 512)
                if not data:
                    raise RuntimeError("CAT simulator disconnected")
                if key.data == "rig":
                    trace.extend(b"> " + data + b"\n")
                    simulator.stdin.write(data)
                    simulator.stdin.flush()
                else:
                    trace.extend(b"< " + data + b"\n")
                    os.write(master, data)
        if rig.poll() is None:
            rig.kill()
            rig.wait()
            raise TimeoutError("Hamlib did not finish within 30 seconds")
        stdout.seek(0)
        stderr.seek(0)
        out = stdout.read().decode(errors="replace")
        err = stderr.read().decode(errors="replace")
        # Query the production model again after rigctl exits. This verifies
        # applied state independently of Hamlib's internal readback cache.
        os.write(slave, b"FA;MD;FW;")
        readback = bytearray()
        until = time.monotonic() + 3
        expected = b"FA00007074000;MD1;FW2400;"
        while expected not in readback and time.monotonic() < until:
            for key, _ in selector.select(0.1):
                data = os.read(key.fd, 512)
                if not data:
                    raise RuntimeError("CAT simulator disconnected during readback")
                if key.data == "rig":
                    trace.extend(b"> " + data + b"\n")
                    simulator.stdin.write(data)
                    simulator.stdin.flush()
                else:
                    trace.extend(b"< " + data + b"\n")
                    readback.extend(data)
                    os.write(master, data)
        print("Hamlib output:\n" + out)
        print("CAT trace:\n" + trace.decode(errors="replace"))
        if rig.returncode != 0 or "7074000" not in out or "LSB" not in out or expected not in readback:
            print("Hamlib diagnostics:\n" + err, file=sys.stderr)
            raise SystemExit(rig.returncode or 1)
        # Startup is now WFM with a 12 kHz filter, which cannot be encoded by
        # Lionel's documented four-digit-Hz FW query. Its ?; reply is expected;
        # errors after normal-filter selection, or on other commands, are not.
        last_request = b""
        normal_filter_sent = False
        startup_width_errors = 0
        for line in trace.splitlines():
            if line.startswith(b"> "):
                last_request = line[2:]
                normal_filter_sent |= b"FW0000;" in last_request
            elif line.startswith(b"< ") and b"?;" in line:
                if last_request != b"FW;" or normal_filter_sent or startup_width_errors:
                    raise SystemExit("Unexpected CAT error: " + line.decode(errors="replace"))
                startup_width_errors += 1
        if not normal_filter_sent:
            raise SystemExit("Hamlib did not select the normal filter cleanly")
    finally:
        if rig.poll() is None:
            rig.kill()
            rig.wait()
        simulator.terminate()
        simulator.wait(timeout=3)
        selector.close()
        os.close(master)
        os.close(slave)
