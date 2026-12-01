#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Capture Lionel's current LCD over USB CAT to a timestamped PNG."""

import argparse
from contextlib import contextmanager
import ctypes
from datetime import datetime, timezone
import os
from pathlib import Path
import select
import struct
import sys
import tempfile
from time import monotonic

from PIL import Image
import serial

from set_lionel_utc import find_lionel_port


OUTPUT = Path(__file__).resolve().parents[1] / "screenshots"
NATIVE_SIZE = (172, 640)
PIXEL_COUNT = NATIVE_SIZE[0] * NATIVE_SIZE[1]


class FrameError(RuntimeError):
    """Retryable interruption of a single capture."""


class CatActivity:
    """Observe Linux tty access events without consuming another client's data."""

    READ = 1  # IN_ACCESS
    WRITE = 2  # IN_MODIFY

    def __init__(self, path):
        libc = ctypes.CDLL(None, use_errno=True)
        self.fd = libc.inotify_init1(os.O_NONBLOCK | os.O_CLOEXEC)
        if self.fd < 0:
            raise OSError(ctypes.get_errno(), "cannot monitor CAT polling")
        if libc.inotify_add_watch(self.fd, os.fsencode(path), self.READ | self.WRITE) < 0:
            os.close(self.fd)
            raise OSError(ctypes.get_errno(), "cannot watch the CAT port")

    def events(self, timeout=0):
        if not select.select([self.fd], [], [], max(0, timeout))[0]:
            return []
        # Watching a single device node gives nameless, 16-byte events.
        return [mask for _, mask, _, _ in struct.iter_unpack("iIII", os.read(self.fd, 65536))]

    def wait_for_gap(self):
        # Wait for the end of a read/write burst. Hamlib polls can contain
        # several request/reply pairs separated by about 30 ms.
        deadline = monotonic() + 5.0
        quiet_until = monotonic() + 1.15
        while monotonic() < deadline:
            events = self.events(min(quiet_until, deadline) - monotonic())
            if not events and monotonic() >= quiet_until:
                return
            if events:
                quiet_until = monotonic() + (0.06 if events[-1] & self.READ else 0.4)
        raise FrameError("no quiet interval between CAT requests")


class TtyReader:
    """Read available bursts without flushing the tty or changing its DTR."""

    def __init__(self, fd, activity):
        self.fd = fd
        self.activity = activity
        self.buffer = bytearray()

    def write(self, data):
        if os.write(self.fd, data) != len(data):
            raise FrameError("incomplete CAT request")
        # Discard the notification for our own write. Subsequent writes
        # originate with another CAT client.
        self.activity.events()

    def check_collision(self):
        if any(event & CatActivity.WRITE for event in self.activity.events()):
            raise FrameError("another CAT poll overlapped the capture")

    def read(self, size):
        deadline = monotonic() + 3.5
        while len(self.buffer) < size:
            ready = select.select([self.fd, self.activity.fd], [], [], max(0, deadline - monotonic()))[0]
            if not ready:
                raise FrameError("receiver timed out")
            self.check_collision()
            if self.fd in ready:
                try:
                    data = os.read(self.fd, 16384)
                except BlockingIOError:
                    continue
                if not data:
                    # VMIN=0 also returns an empty read when Hamlib wins
                    # the race for data. A real unplug reports a tty error.
                    import termios
                    termios.tcgetattr(self.fd)
                    raise FrameError("another CAT reader took pending data")
                self.buffer.extend(data)
        data = bytes(self.buffer[:size])
        del self.buffer[:size]
        return data


@contextmanager
def linux_tty(path):
    import fcntl
    import termios
    import tty

    activity = CatActivity(path)
    try:
        fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            # Serialize screenshot scripts. WSJT-X keeps its existing open
            # descriptor and can continue its ordinary CAT polling.
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            attrs = termios.tcgetattr(fd)
            if attrs[3] & (termios.ICANON | termios.ECHO) or attrs[1] & termios.OPOST:
                tty.setraw(fd, termios.TCSANOW)
                attrs = termios.tcgetattr(fd)
                attrs[4:6] = [termios.B115200, termios.B115200]
                termios.tcsetattr(fd, termios.TCSANOW, attrs)
            yield TtyReader(fd, activity)
        finally:
            os.close(fd)
    finally:
        os.close(activity.fd)


def capture(link):
    link.write(b"ZZSC;")
    # A previous interrupted transfer can leave a tail in the tty. The
    # receiver serializes commands, so its new header follows that tail.
    header = bytearray()
    deadline = monotonic() + 4
    while monotonic() < deadline:
        byte = link.read(1)
        if not byte:
            raise FrameError("no screenshot header received")
        header.extend(byte)
        if header == b"?;":
            raise RuntimeError("Lionel needs firmware with the ZZSC screenshot command")
        if len(header) > 7:
            del header[0]
        if header.startswith(b"ZZSC1") and len(header) == 7 and header[-1:] == b";":
            break
    if len(header) != 7 or header[:5] != b"ZZSC1" or header[5:6] not in (
        b"0", b"1", b"2", b"3"
    ) or header[-1:] != b";":
        raise FrameError("invalid or missing screenshot header")
    orientation = int(header[5:6])
    deadline = monotonic() + 30

    def read_exact(size):
        data = link.read(size)
        if len(data) != size or monotonic() > deadline:
            raise FrameError("incomplete screenshot transfer")
        return data

    encoded = bytearray()
    while True:
        length = read_exact(1)[0]
        if length == 0:
            if read_exact(1) != b";":
                raise FrameError("receiver did not complete the screen capture")
            if isinstance(link, TtyReader):
                link.check_collision()
            break
        if length % 3 or length > 60:
            raise FrameError("invalid screenshot packet length")
        encoded.extend(read_exact(length))
        if len(encoded) > 3 * PIXEL_COUNT:
            raise FrameError("screenshot exceeds the panel size")
    # Convert pixels after the serial transaction has finished.
    rgb = bytearray()
    for i in range(0, len(encoded), 3):
        run, high, low = encoded[i:i + 3]
        red, green, blue = high >> 3, ((high & 7) << 3) | (low >> 5), low & 31
        if len(rgb) + (run + 1) * 3 > 3 * PIXEL_COUNT:
            raise FrameError("screenshot exceeds the panel size")
        rgb.extend(bytes(((red << 3) | (red >> 2), (green << 2) | (green >> 4),
                          (blue << 3) | (blue >> 2))) * (run + 1))
    if len(rgb) != 3 * PIXEL_COUNT:
        raise FrameError("incomplete screenshot pixels")
    image = Image.frombytes("RGB", NATIVE_SIZE, bytes(rgb))
    rotation = (Image.Transpose.ROTATE_270, None, Image.Transpose.ROTATE_90,
                Image.Transpose.ROTATE_180)[orientation]
    return image if rotation is None else image.transpose(rotation)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="USB CAT port, for example /dev/ttyACM0")
    args = parser.parse_args()
    try:
        port = args.port or find_lionel_port()
        if sys.platform.startswith("linux"):
            with linux_tty(port) as link:
                for attempt in range(6):
                    link.buffer.clear()
                    try:
                        link.activity.wait_for_gap()
                        image = capture(link)
                        break
                    except FrameError as error:
                        if attempt == 5:
                            raise FrameError(f"could not capture in six CAT polling gaps ({error})") from error
        else:
            with serial.Serial(port, 115200, timeout=4, write_timeout=1, exclusive=True) as link:
                image = capture(link)
        OUTPUT.mkdir(exist_ok=True)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
        path = OUTPUT / f"lionel-{stamp}.png"
        with tempfile.NamedTemporaryFile(dir=OUTPUT, suffix=".tmp") as tmp:
            image.save(tmp, format="PNG")
            tmp.flush()
            path.hardlink_to(tmp.name)
        print(path)
    except (OSError, RuntimeError) as error:
        parser.exit(1, f"Screenshot failed: {error}\n")


if __name__ == "__main__":
    main()
