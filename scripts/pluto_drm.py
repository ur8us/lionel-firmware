#!/usr/bin/env python3
"""Transmit RF test signals or a DRM I/Q WAV through an ADALM-Pluto."""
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
    for command in ("carrier", "fm", "replay"):
        options = commands.add_parser(command)
        if command == "replay":
            options.add_argument("wav", type=Path, help="stereo WAV with I then Q")
            options.add_argument("--start", type=float, default=0, help="start in the WAV in seconds")
            options.add_argument("--segment", type=float, default=None,
                                 help="length to upload in seconds, before cycling")
            options.add_argument("--loop", action="store_true",
                                 help="repeat until Ctrl-C unless --seconds is set")
            options.add_argument("--conjugate", action="store_true", help="invert the I/Q spectrum")
        elif command == "fm":
            options.add_argument("--pilot-percent", type=float,
                                 help="19 kHz pilot as a percentage of 75 kHz deviation")
            options.add_argument("--audio-percent", type=float,
                                 help="audio deviation in percent (MPX sum component)")
            options.add_argument("--tone-hz", type=int, default=1000,
                                 help="FM audio test tone in Hz")
            options.add_argument("--rds-percent", type=float,
                                 help="equivalent peak injection of the RDS data signal (default 5 percent)")
            options.add_argument("--rds-text", help="include ASCII RadioText with --rds (up to 63 characters)")
            options.add_argument("--channel", choices=("left", "right", "mono"), default="left",
                                 help="1 kHz stereo isolation tone or a mono reference")
            rds = options.add_mutually_exclusive_group()
            rds.add_argument("--rds", action="store_true", help="send PI 1234 and PS LIONEL")
            rds.add_argument("--rds-reference", type=float, metavar="PERCENT",
                             help="send the IEC RDS two-sideband reference at this peak deviation, "
                                  "as a percentage of 75 kHz")
        else:
            options.add_argument("--am-tone", type=float, default=0,
                                 help="optional audio modulation in Hz")
        options.add_argument("rf_hz", type=int, help="desired RF center in Hz")
        options.add_argument("--lo-hz", type=int, help="Pluto LO in Hz, default is the RF center")
        options.add_argument("--rate", type=int, help="Pluto sample rate in Hz")
        options.add_argument("--bandwidth", type=int, help="Pluto TX filter bandwidth in Hz")
        options.add_argument("--gain", type=float, default=-60,
                             help="Pluto TX gain in dB, default -60 for a direct cable")
        options.add_argument("--seconds", type=int,
                             help="limit transmission length (default: whole recording or 10 s for cyclic TX)")
        options.add_argument("--output-iq", type=Path,
                             help="save raw signed 16-bit little-endian I/Q and exit without transmitting")
    args = parser.parse_args()
    args.lo_hz = args.rf_hz if args.lo_hz is None else args.lo_hz
    args.offset = args.rf_hz - args.lo_hz
    args.rate = args.rate or (61_440_000 if args.offset and args.command != "fm" else 2_304_000)
    args.bandwidth = args.bandwidth or max(1_500_000, 2 * (abs(args.offset) + 500_000))
    minimum_rate = 480_000 if args.output_iq else 2_083_333
    if not (args.rf_hz > 0 and args.lo_hz > 0 and minimum_rate <= args.rate <= 61_440_000):
        parser.error("frequency and sample rate are out of range")
    if not (200_000 <= args.bandwidth <= 40_000_000 and -89.75 <= args.gain <= 0.0
            and (args.seconds is None or 1 <= args.seconds <= 3600)):
        parser.error("bandwidth, gain, or duration is out of range")
    occupied_half_width = args.am_tone if args.command == "carrier" else 140_000
    if not (0 <= occupied_half_width and 2 * (abs(args.offset) + occupied_half_width)
            < min(args.rate, args.bandwidth)):
        parser.error("the waveform exceeds the chosen sample rate or transmit bandwidth")
    if args.command == "fm":
        if args.rds_reference is not None and not 0 < args.rds_reference <= 10:
            parser.error("--rds-reference must be greater than 0 and at most 10 percent")
        if args.rds_percent is not None and (not args.rds or not 0 < args.rds_percent <= 10):
            parser.error("--rds-percent requires --rds and must be greater than 0 and at most 10 percent")
        if args.rds_text is not None and (not args.rds or not args.rds_text.isascii()
                or not args.rds_text.isprintable() or len(args.rds_text) > 63):
            parser.error("--rds-text requires --rds and 1 to 63 printable ASCII characters")
        if not 100 <= args.tone_hz <= 15_000:
            parser.error("--tone-hz must be 100 to 15000 Hz")
        if args.pilot_percent is not None and not 0 <= args.pilot_percent <= 15:
            parser.error("--pilot-percent must be 0 to 15 percent")
        limit = 100 if args.channel == "mono" else 45
        if args.audio_percent is not None and not 0 <= args.audio_percent <= limit:
            parser.error(f"--audio-percent must be 0 to {limit} percent")
    if args.command == "replay" and (
        not math.isfinite(args.start) or args.start < 0
        or args.segment is not None and (not math.isfinite(args.segment) or args.segment <= 0)
    ):
        parser.error("start and segment must be valid times")
    return args


def rds_symbols(text=None):
    """Encode PS group 0B and optional RadioText group 2A."""
    def word(data, offset):
        dividend = data << 10
        remainder = dividend
        for bit in range(25, 9, -1):
            if remainder & (1 << bit):
                remainder ^= 0x5B9 << (bit - 10)
        return dividend | (remainder ^ offset)

    name = b"LIONEL  "
    groups = [
        ((0x1234, 0x0800 | segment, 0x1234,
          int.from_bytes(name[segment * 2:segment * 2 + 2], "big")), 0x350)
        for segment in range(4)
    ]
    if text:
        encoded = text.encode("ascii") + b"\r"
        for segment in range((len(encoded) + 3) // 4):
            chunk = encoded[segment * 4:segment * 4 + 4].ljust(4, b" ")
            groups.append(((0x1234, 0x2000 | segment,
                            int.from_bytes(chunk[:2], "big"),
                            int.from_bytes(chunk[2:], "big")), 0x168))

    differential = 0
    symbols = []
    for data, offset_c in groups:
        for value, offset in zip(data, (0x0FC, 0x198, offset_c, 0x1B4)):
            block = word(value, offset)
            for bit in range(25, -1, -1):
                differential ^= (block >> bit) & 1
                symbols.extend((1 - 2 * differential, 2 * differential - 1))
    # Repeat after an even number of parity flips so differential coding is
    # continuous across each program-name group cycle.
    if differential:
        symbols.extend(-value for value in symbols[:])
    return symbols


def fm_waveform(args):
    import numpy as np

    # Two seconds close an even number of 1187.5 Hz reference cycles.
    symbols = np.asarray(rds_symbols(args.rds_text)) if args.rds else None
    if symbols is not None:
        frames = max(1, math.ceil(len(symbols) / 2375)) * args.rate
    elif args.rds_reference is not None:
        frames = 2 * args.rate
    else:
        frames = args.rate // math.gcd(100, args.tone_hz)
    if frames * 4 > MAX_IQ_BYTES:
        raise ValueError("RDS cyclic buffer exceeds 64 MiB, use a lower --rate")
    if args.offset * frames % args.rate:
        raise ValueError("FM RF offset must close at the cyclic buffer boundary")
    time = np.arange(frames) / args.rate
    tau = 2 * np.pi
    level = args.audio_percent if args.audio_percent is not None else (
        65 if args.channel == "mono" else 40)
    pilot = args.pilot_percent if args.pilot_percent is not None else (
        0 if args.channel == "mono" else 10)
    audio = (level / 100) * np.sin(tau * args.tone_hz * time)
    multiplex = audio.copy()
    if args.channel != "mono":
        difference = 1 if args.channel == "left" else -1
        multiplex += audio * difference * np.sin(tau * 38_000 * time)
    multiplex += (pilot / 100) * np.sin(tau * 19_000 * time)
    if args.rds_reference is not None:
        # IEC 62106-1 all-zeroes biphase reference. Each sideband
        # is half the specified injection amplitude.
        multiplex += (args.rds_reference / 100) * (
            np.sin(tau * 1187.5 * time) * np.sin(tau * 57_000 * time))
    elif symbols is not None:
        # Shape the chips with the IEC raised-cosine transmitter response.
        # Cancel the rectangular chip hold's sinc response in the passband.
        base_rate = 48_000
        base_time = np.arange((frames // args.rate) * base_rate) / base_rate
        chips = symbols[(np.arange(len(base_time), dtype=np.int64) * 2375 // base_rate)
                        % len(symbols)]
        frequencies = np.fft.rfftfreq(len(chips), 1 / base_rate)
        shaping = np.zeros_like(frequencies)
        useful = frequencies < 2375
        f = frequencies[useful]
        shaping[useful] = np.cos(np.pi * f / 4750) / np.sinc(f / 2375)
        shaped = np.fft.irfft(np.fft.rfft(chips) * shaping, n=len(chips))
        envelope = np.interp(time, base_time, shaped, period=frames / args.rate)
        # A 1.0-peak IEC reference envelope has 1/sqrt(2) RMS.
        injection = (args.rds_percent or 5) / 100
        envelope *= injection / np.sqrt(2 * np.mean(envelope ** 2))
        multiplex += envelope * np.sin(tau * 57_000 * time)
    # Force exactly whole turns of FM phase across the cyclic buffer.
    deviation = 75_000 * (multiplex - multiplex.mean())
    phase = np.empty(frames)
    phase[0] = 0
    phase[1:] = np.cumsum(deviation[:-1]) * (tau / args.rate)
    return 0.75 * np.exp(1j * (phase + tau * args.offset * time))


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
    elif args.command == "fm":
        pcm = fm_waveform(args)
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


def prepare_recording(args, output):
    """Convert the entire recording in blocks without FIR or RF phase jumps."""
    import numpy as np
    from scipy.io import wavfile
    from scipy.signal import resample_poly

    try:
        source_rate, wav = wavfile.read(args.wav, mmap=True)
    except ValueError:
        source_rate, wav = wavfile.read(args.wav)
    if wav.ndim != 2 or wav.shape[1] != 2:
        raise ValueError("expected a stereo I/Q WAV")
    wav = wav[int(args.start * source_rate):]
    if args.seconds is not None:
        wav = wav[:args.seconds * source_rate]
    if len(wav) < (source_rate + 99) // 100:
        raise ValueError("the selected recording contains less than 10 ms of data")

    common = math.gcd(args.rate, source_rate)
    up, down = args.rate // common, source_rate // common
    block = down * max(1, 262144 // up)
    # scipy's default FIR has a half length of 10*max(up, down) at the
    # intermediate rate. Round the overlap to whole polyphase periods.
    overlap = down * math.ceil(10 * max(up, down) / (up * down))

    def segments():
        for start in range(0, len(wav), block):
            end = min(start + block, len(wav))
            left = max(0, start - overlap)
            part = wav[left:min(len(wav), end + overlap)]
            pcm = part[:, 0].astype(np.complex64)
            pcm.imag = part[:, 1]
            if wav.dtype.kind == "u":
                bias = 1 << (wav.dtype.itemsize * 8 - 1)
                pcm -= complex(bias, bias)
            if args.conjugate:
                np.conjugate(pcm, out=pcm)
            pcm = resample_poly(pcm, up, down)
            offset = (start - left) * up // down
            count = ((end - start) * up + down - 1) // down
            yield start * up // down, pcm[offset:offset + count]

    peak = 0.
    for _, pcm in segments():
        block_peak = np.max(np.abs(pcm)) if args.offset else max(
            np.max(np.abs(pcm.real)), np.max(np.abs(pcm.imag)))
        if not math.isfinite(block_peak):
            raise ValueError("the WAV contains invalid I/Q data")
        peak = max(peak, float(block_peak))
    if peak <= 0:
        raise ValueError("the WAV contains silent I/Q data")

    frames = 0
    with output.open("wb") as raw:
        for position, pcm in segments():
            if args.offset:
                phase = (position * args.offset) % args.rate
                phase = phase + args.offset * np.arange(len(pcm), dtype=np.int64)
                pcm *= np.exp(2j * np.pi / args.rate * phase)
            pcm *= 0.86 / peak
            iq = np.empty((len(pcm), 2), dtype="<i2")
            iq[:, 0] = np.rint(pcm.real * 32767)
            iq[:, 1] = np.rint(pcm.imag * 32767)
            iq.tofile(raw)
            frames += len(iq)
    return frames


def stop_requested(_signal, _frame):
    raise KeyboardInterrupt


def main():
    args = arguments()
    stream = args.command == "replay" and args.segment is None
    generate = prepare_recording if stream else prepare
    if args.output_iq:
        try:
            if args.output_iq.exists():
                raise FileExistsError(args.output_iq)
            frames = generate(args, args.output_iq)
            print(f"Saved {frames} complex samples at {args.rate} Hz to {args.output_iq}")
            return 0
        except (ImportError, OSError, ValueError) as error:
            print(f"I/Q generation failed. {error}", file=sys.stderr)
            return 1
    with tempfile.TemporaryDirectory(prefix="lionel-pluto-") as folder:
        root = Path(folder)
        iq, sender = root / "waveform.iq", root / "pluto_tx_iq"
        try:
            if stream:
                print(f"Preparing I/Q from {args.wav.name}", flush=True)
            frames = generate(args, iq)
            subprocess.run(
                ["cc", "-std=c11", "-D_POSIX_C_SOURCE=200809L", "-D_FILE_OFFSET_BITS=64", "-O2",
                 str(Path(__file__).with_name("pluto_tx_iq.c")), "-liio", "-o", str(sender)],
                check=True,
            )
            print(f"Prepared {frames / args.rate:.3f} s of I/Q for {args.rf_hz:,} Hz RF", flush=True)
            repeat = args.command == "replay" and args.loop and args.seconds is None
            seconds = 0 if repeat else args.seconds or 10
            command = [str(sender), args.uri, str(args.lo_hz), str(args.rate), str(iq),
                       str(args.gain), str(seconds), str(args.bandwidth)]
            if stream:
                command.append("--stream")
            # Let the sender finish restoring Pluto after the parent handles Ctrl-C.
            with subprocess.Popen(command, start_new_session=True) as tx:
                try:
                    return tx.wait()
                except KeyboardInterrupt:
                    if tx.poll() is None:
                        tx.terminate()
                    return tx.wait()
        except (ImportError, OSError, ValueError, subprocess.CalledProcessError) as error:
            print(f"Pluto replay failed. {error}", file=sys.stderr)
            return 1


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, stop_requested)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
