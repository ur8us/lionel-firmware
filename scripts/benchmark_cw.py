#!/usr/bin/env python3
"""Score the baseline and candidate cw_replay binaries against known traffic."""

import argparse
import concurrent.futures
import json
from pathlib import Path
import subprocess

import numpy as np

RATE = 12_000
PITCH = 700
CODE = dict(zip('ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789', '''
.- -... -.-. -.. . ..-. --. .... .. .--- -.- .-.. -- -. --- .--. --.- .-.
... - ..- ...- .-- -..- -.-- --.. ----- .---- ..--- ...-- ....- .....
-.... --... ---.. ----.
'''.split(), strict=True))
MESSAGES = (
    'CQ TEST DE K4QZY K4QZY K',
    'DL7PM H5 RST 599 017 TU',
    'CQ DE ZL2BVK ZL2BVK QSP K',
    'S57RD DE W9PXW 5NN 14 TU',
    'G3MNO DE VE2LDK 5NN 318 K',
    'N8TA DE HB9FP R R 5NN 42',
)


def keyed(message, wpm, rng, jitter):
    lengths = []
    unit = 1.2 * RATE / wpm
    for wi, word in enumerate(message.split()):
        for ci, letter in enumerate(word):
            if ci or wi:
                lengths.append((False, 3 if ci else 7))
            for mi, mark in enumerate(CODE[letter]):
                if mi:
                    lengths.append((False, 1))
                lengths.append((True, 1 if mark == '.' else 3))
    blocks = []
    for on, units in lengths:
        count = round(unit * units * rng.uniform(1 - jitter, 1 + jitter))
        block = np.full(count, float(on))
        if on:
            edge = min(count // 2, 36)
            ramp = 0.5 - 0.5 * np.cos(np.pi * np.arange(edge) / edge)
            block[:edge] = ramp
            block[-edge:] = ramp[::-1]
        blocks.append(block)
    return np.concatenate(blocks)


def create_cases(directory, seed, random_text=False):
    rng = np.random.default_rng(seed)
    cases = (
        # (audio Hz, wpm, peak complex amplitude), noise rms per component,
        # maximum fade in dB, maximum timing error fraction, steady interferer Hz/amplitude.
        ('clean-edges', [(80, 14, 2200), (520, 20, 2200), (1090, 25, 2200),
                         (1715, 33, 2200), (2290, 38, 2200), (2930, 42, 2200)],
         45, 0, 0, None),
        ('weak', [(180, 17, 440), (1542, 24, 405), (2868, 31, 470)], 1100, 0, 0.04, None),
        ('fading', [(240, 16, 870), (1025, 22, 1070), (2600, 35, 1260)],
         700, 16, 0.11, None),
        ('near-far', [(820, 18, 455), (900, 28, 5200), (983, 33, 490)],
         360, 8, 0.08, None),
        ('pileup', [(386, 23, 2600), (464, 28, 720), (563, 33, 1280),
                    (661, 38, 3100), (740, 21, 700), (852, 31, 1160)],
         560, 11, 0.1, (1275, 2400)),
        ('flutter', [(282, 20, 1700), (1900, 35, 2100), (2530, 27, 1800)],
         670, 17, 0.17, (1120, 8500)),
        ('empty', [], 1100, 0, 0, (850, 2000)),
    )
    fixtures = []
    directory.mkdir(parents=True, exist_ok=True)
    for name, stations, noise, fading, jitter, interferer in cases:
        tracks = []
        for ix, (hz, wpm, amplitude) in enumerate(stations):
            if random_text:
                # Exercise arbitrary copy and timing without reusing the
                # tuning transcripts. No callsign or word scoring is used.
                text = ' '.join(''.join(rng.choice(tuple(CODE), size=5)) for _ in range(4))
            else:
                text = MESSAGES[(ix + seed) % len(MESSAGES)]
            envelope = keyed(text, wpm, rng, jitter)
            start = round(RATE * rng.uniform(0.35, 1.6))
            time = np.arange(len(envelope)) / RATE
            fade_interval = 0.22 if name == 'flutter' else 0.67
            fade_times = np.arange(0, time[-1] + fade_interval, fade_interval)
            fade = 10 ** (np.interp(time, fade_times, -fading * rng.random(len(fade_times))) / 20)
            # Keep the actual center within a few Hz of the labeled frequency.
            phase = 2 * np.pi * ((hz - PITCH) * time + 0.3 * np.sin(time * 0.7))
            tracks.append((hz, text, start, amplitude * envelope * fade * np.exp(1j * phase)))
        count = max((start + len(z) for _, _, start, z in tracks), default=12 * RATE) + RATE
        time = np.arange(count) / RATE
        iq = noise * (rng.standard_normal(count) + 1j * rng.standard_normal(count))
        for _, _, start, z in tracks:
            iq[start:start + len(z)] += z
        if interferer:
            hz, amplitude = interferer
            iq += amplitude * np.exp(2j * np.pi * (hz - PITCH) * time)
        if name in ('fading', 'pileup', 'flutter'):
            for start in rng.integers(0, count - 30, 48):
                iq[start:start + 30] += (4000 + 3000j) * rng.uniform(-1, 1)
        path = directory / f'{name}-{seed}.iq'
        np.stack([iq.real, iq.imag], axis=1).round().clip(-32768, 32767).astype('<i2').tofile(path)
        fixtures.append((path, [(hz, text) for hz, text, _, _ in tracks]))
    return fixtures


def normalize(text):
    return ''.join(ch for ch in text.upper() if ch.isascii() and ch.isalnum())


def score(expected, observed):
    """Minimum edit distance, then maximum exact matches among ties."""
    expected, observed = normalize(expected), normalize(observed)
    previous = [(index, 0) for index in range(len(observed) + 1)]
    for i, char in enumerate(expected, 1):
        row = [(i, 0)]
        for j, candidate in enumerate(observed, 1):
            deletion, insertion, diagonal = previous[j], row[-1], previous[j - 1]
            row.append(min((deletion[0] + 1, deletion[1]),
                           (insertion[0] + 1, insertion[1]),
                           (diagonal[0] + (char != candidate), diagonal[1] - (char == candidate))))
        previous = row
    errors, matches = previous[-1]
    return -matches, len(expected), errors


def replay(executable, path):
    params = [executable, str(path)]
    if path.suffix == '.iq':
        params.append(str(PITCH))
    out = subprocess.run(params, capture_output=True, text=True, check=True).stdout
    return [(float(t), int(hz), message)
            for t, hz, message in (line.split('\t', 2) for line in out.splitlines())]


def test(executable, path, truth):
    reports = replay(executable, path)
    measurements = []
    for hz, expected in truth:
        # Small known-transcript fixtures fit within one receiver history.
        nearby = [text for _, frequency, text in reports if abs(frequency - hz) <= 25]
        observed = max(nearby, key=len, default='')
        measurements.append((hz, expected, observed, score(expected, observed)))
    false_tracks = {frequency // 25 * 25 for _, frequency, text in reports
                    if normalize(text) and all(abs(frequency - hz) > 25 for hz, _ in truth)}
    return path.stem, measurements, sorted(false_tracks)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('executables', nargs='+', help='paths to compiled cw_replay examples')
    parser.add_argument('--seed', type=int, action='append')
    parser.add_argument('--random-text', action='store_true', help='use independently seeded code groups')
    parser.add_argument('--directory', type=Path, default=Path('artifacts/cw-improvement/synthetic'))
    args = parser.parse_args()
    fixtures = [item for seed in args.seed or [119, 241, 507, 913]
                for item in create_cases(args.directory, seed, args.random_text)]
    for executable in args.executables:
        with concurrent.futures.ThreadPoolExecutor(4) as pool:
            results = list(pool.map(lambda f: test(executable, *f), fixtures))
        output = args.directory / (Path(executable).name + '.json')
        output.write_text(json.dumps(results, indent=2) + '\n')
        grouped = {}
        print(executable)
        for name, measurements, false_tracks in results:
            group = grouped.setdefault(name.rsplit('-', 1)[0], [0, 0, 0, 0])
            for _, _, _, values in measurements:
                for i, value in enumerate(values):
                    group[i] += value
            group[3] += len(false_tracks)
        for name, (matches, reference, errors, false_tracks) in grouped.items():
            print(f'{name:12s} {matches:3d}/{reference:3d} correct, {errors:3d} edits, {false_tracks} off-target bins')
        print(f'total        {sum(x[0] for x in grouped.values())}/{sum(x[1] for x in grouped.values())} correct')


if __name__ == '__main__':
    main()
