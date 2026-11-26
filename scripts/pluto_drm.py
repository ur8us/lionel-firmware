#!/usr/bin/env python3
"""Transmit a carrier or stereo DRM I/Q WAV through an ADALM-Pluto."""
import argparse
import math
from pathlib import Path
import signal
import subprocess
import sys
import tempfile

MAX_IQ_BYTES = 64 * 1024 * 1024


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--uri", default="ip:192.168.2.1", help="libiio URI")
    commands = parser.add_subparsers(dest="command", required=True)
    for command in ("carrier", "replay"):
        options = commands.add_parser(command)
        if command == "replay":
            options.add_argument("wav", type=Path, help="stereo WAV with I then Q")
            options.add_argument("--start", type=float, default=0, help="start in the WAV in seconds")
            options.add_argument("--segment", type=float, default=None,
                                 help="length to upload in seconds, before cycling")
            options.add_argument("--conjugate", action="store_true", help="invert the I/Q spectrum")
        else:
            options.add_argument("--am-tone", type=float, default=0,
                                 help="optional audio modulation in Hz")
        options.add_argument("rf_hz", type=int, help="desired RF center in Hz")
        options.add_argument("--lo-hz", type=int, help="Pluto LO in Hz, default is the RF center")
        options.add_argument("--rate", type=int, help="Pluto sample rate in Hz")
        options.add_argument("--bandwidth", type=int, help="Pluto TX filter bandwidth in Hz")
        options.add_argument("--gain", type=float, default=-60,
                             help="Pluto TX gain in dB, default -60 for a direct cable")
        options.add_argument("--seconds", type=int, default=10, help="duration of transmission")
    args = parser.parse_args()
    args.lo_hz = args.rf_hz if args.lo_hz is None else args.lo_hz
    args.offset = args.rf_hz - args.lo_hz
    args.rate = args.rate or (61_440_000 if args.offset else 2_304_000)
    args.bandwidth = args.bandwidth or max(1_500_000, 2 * (abs(args.offset) + 500_000))
    if not (args.rf_hz > 0 and args.lo_hz > 0 and 2_083_333 <= args.rate <= 61_440_000):
        parser.error("frequency and sample rate are out of range")
    if not (200_000 <= args.bandwidth <= 40_000_000 and -89.75 <= args.gain <= 0.0
            and 1 <= args.seconds <= 3600):
        parser.error("bandwidth, gain, or duration is out of range")
    occupied_half_width = 100_000 if args.command == "replay" else args.am_tone
    if not (0 <= occupied_half_width and 2 * (abs(args.offset) + occupied_half_width)
            < min(args.rate, args.bandwidth)):
        parser.error("the waveform exceeds the chosen sample rate or transmit bandwidth")
    if args.command == "replay" and (
        not math.isfinite(args.start) or args.start < 0
        or args.segment is not None and (not math.isfinite(args.segment) or args.segment <= 0)
    ):
        parser.error("start and segment must be valid times")
    return args


def prepare(args, output):
    import numpy as np
    from scipy.io import wavfile
    from scipy.signal import resample_poly

    max_frames = MAX_IQ_BYTES // 4
    if args.command == "carrier":
        frames = args.rate // 125
        # Close the carrier and AM waveform at the same phase at the loop boundary.
        offset_cycles = round(args.offset * frames / args.rate)
        tone_cycles = round(args.am_tone * frames / args.rate)
        if (offset_cycles * args.rate != args.offset * frames
                or tone_cycles * args.rate != args.am_tone * frames):
            raise ValueError("for carriers use offset and AM tone multiples of 125 Hz")
        angles = np.arange(frames) * (2 * np.pi / frames)
        pcm = (0.64 + 0.29 * np.sin(tone_cycles * angles)) * np.exp(1j * offset_cycles * angles)
    else:
        try:
            rate, wav = wavfile.read(args.wav, mmap=True)
        except ValueError:
            rate, wav = wavfile.read(args.wav)
        if wav.ndim != 2 or wav.shape[1] != 2:
            raise ValueError("expected a stereo I/Q WAV")
        count = int((min(2.0, max_frames / args.rate) if args.segment is None else args.segment) * rate)
        common = math.gcd(args.rate, rate)
        up, down = args.rate // common, rate // common
        if (count * up + down - 1) // down > max_frames:
            raise ValueError("the cyclic buffer exceeds 64 MiB, shorten --segment or lower --rate")
        start = int(args.start * rate)
        part = wav[start:start + count]
        if len(part) < (rate + 99) // 100:
            raise ValueError("the selected WAV segment contains less than 10 ms of data")
        if wav.dtype.kind == "u":
            part = part.astype(np.float32) - (1 << (wav.dtype.itemsize * 8 - 1))
        pcm = part[:, 0].astype(np.complex64)
        pcm.imag = part[:, 1]
        if args.conjugate:
            np.conjugate(pcm, out=pcm)
        pcm = resample_poly(pcm, up, down)
        peak = max(float(np.max(np.abs(pcm.real))), float(np.max(np.abs(pcm.imag))))
        if not math.isfinite(peak) or peak <= 0:
            raise ValueError("the WAV segment contains invalid or silent I/Q data")
        # Bound the complex envelope before frequency translation.
        if args.offset:
            peak = float(np.max(np.abs(pcm)))
            pcm *= np.exp(2j * np.pi * args.offset / args.rate * np.arange(len(pcm)))
        pcm *= 0.86 / peak
    iq = np.empty((len(pcm), 2), dtype="<i2")
    iq[:, 0] = np.rint(pcm.real * 32767)
    iq[:, 1] = np.rint(pcm.imag * 32767)
    iq.tofile(output)
    return len(iq)


def stop_requested(_signal, _frame):
    raise KeyboardInterrupt


def main():
    args = arguments()
    with tempfile.TemporaryDirectory(prefix="lionel-pluto-") as folder:
        root = Path(folder)
        iq, sender = root / "waveform.iq", root / "pluto_tx_iq"
        try:
            frames = prepare(args, iq)
            subprocess.run(
                ["cc", "-std=c11", "-D_POSIX_C_SOURCE=200809L", "-O2",
                 str(Path(__file__).with_name("pluto_tx_iq.c")), "-liio", "-o", str(sender)],
                check=True,
            )
            print(f"Uploading {frames / args.rate:.3f} s of I/Q for {args.rf_hz:,} Hz RF", flush=True)
            command = [str(sender), args.uri, str(args.lo_hz), str(args.rate), str(iq),
                       str(args.gain), str(args.seconds), str(args.bandwidth)]
            with subprocess.Popen(command) as tx:
                previous = signal.signal(signal.SIGTERM, stop_requested)
                try:
                    return tx.wait()
                except KeyboardInterrupt:
                    if tx.poll() is None:
                        tx.terminate()
                    return tx.wait()
                finally:
                    signal.signal(signal.SIGTERM, previous)
        except (ImportError, OSError, ValueError, subprocess.CalledProcessError) as error:
            print(f"Pluto replay failed. {error}", file=sys.stderr)
            return 1


if __name__ == "__main__":
    raise SystemExit(main())
