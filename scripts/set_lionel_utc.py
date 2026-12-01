#!/usr/bin/env python3
"""Set or read Lionel's battery-backed UTC clock via USB CAT."""

import argparse
from datetime import datetime, timezone

import serial
from serial.tools import list_ports


def find_lionel_port():
    matches = [p.device for p in list_ports.comports()
               if p.vid == 0xC0DE and p.pid == 0x091A and "Lionel" in (p.product or "")]
    if len(matches) != 1:
        raise RuntimeError("connect one Lionel with USB CAT available, or specify --port")
    return matches[0]


def command(link, payload):
    link.write(payload.encode("ascii") + b";")
    reply = link.read_until(b";", 32)
    if not reply.startswith(b"ZZUT") or len(reply) != 19 or not reply.endswith(b";"):
        raise RuntimeError(f"clock command rejected or unavailable ({reply!r})")
    return datetime.strptime(reply[4:-1].decode("ascii"), "%Y%m%d%H%M%S").replace(tzinfo=timezone.utc)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="USB CAT port, for example /dev/ttyACM0")
    parser.add_argument("--read", action="store_true", help="Read the clock without setting it")
    args = parser.parse_args()
    port = args.port
    try:
        port = port or find_lionel_port()
    except RuntimeError as error:
        parser.error(str(error))
    try:
        with serial.Serial(port, 115200, timeout=2, write_timeout=2) as link:
            if not args.read:
                desired = datetime.now(timezone.utc).replace(microsecond=0)
                set_value = command(link, desired.strftime("ZZUT%Y%m%d%H%M%S"))
                if not 0 <= (set_value - desired).total_seconds() <= 2:
                    raise RuntimeError(f"unexpected clock readback {set_value.isoformat()}")
            observed = command(link, "ZZUT")
            print(observed.strftime("Lionel UTC %Y-%m-%d %H:%M:%S"))
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f"{port}: {error}\n")


if __name__ == "__main__":
    main()
