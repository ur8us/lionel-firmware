#!/usr/bin/env python3
"""Generate a deterministic, two-slot DMR Tier II downlink for shielded RF tests."""
import argparse
import re
from pathlib import Path

import numpy as np
from scipy.signal import fftconvolve

TACT_POS = (0, 4, 8, 12, 14, 18, 22)
TACT_ROWS = (0x45, 0x27, 0x16, 0x0B)
GOLAY_ROWS = (0x803DA, 0x40D99, 0x206CD, 0x10367, 0x08DC6, 0x04A97, 0x0293E, 0x018EB)
ROW = (9, 13, 15, 14, 7, 10, 5, 11, 12, 6, 3)
COLUMN = (15, 14, 7, 10, 5, 11, 12, 6, 3)
QR = (0x804F, 0x411E, 0x21B7, 0x11E2, 0x09C9, 0x04E5, 0x0273)
EMB_ROW = (19, 26, 31, 30, 14, 21, 11, 22, 25, 13, 7)
BS_DATA = 0xDFF57D75DF5D
BS_VOICE = 0x755FD7DF75F7
CALLS = ((2931234, 2931), (2935678, 91))
# Use the ISC-licensed DSD interleave table shared with the firmware.
def voice_positions():
    path = (Path(__file__).resolve().parents[1]
            / "firmware/src/third_party/mbelib/dsd_dmr_interleave.h")
    header = path.read_text()
    arrays = re.findall(r"^const int r[WXYZ]\[36\] = \{([^}]+)\};", header, re.MULTILINE)
    rows_top, columns_top, rows_bottom, columns_bottom = [
        [int(value) for value in array.split(",")] for array in arrays
    ]
    return (
        tuple(row * 24 + column for row, column in zip(rows_top, columns_top, strict=True)),
        tuple(row * 24 + column for row, column in zip(rows_bottom, columns_bottom, strict=True)),
    )


VOICE_TOP, VOICE_BOTTOM = voice_positions()


def bits(value, width):
    return [(value >> j) & 1 for j in reversed(range(width))]


def parity(data, rows):
    result = 0
    for bit, row in zip(data, rows, strict=True):
        if bit:
            result ^= row
    return result


def code(value, rows, width):
    return bits(parity(bits(value, len(rows)), rows), width)


def gf(a, b):
    result = 0
    while b:
        if b & 1:
            result ^= a
        a = ((a << 1) ^ (0x11D if a & 0x80 else 0)) & 255
        b >>= 1
    return result


def full_lc(source, group, mask):
    data = list(bytes((0, 0, 0)) + group.to_bytes(3, 'big') + source.to_bytes(3, 'big'))
    working = data + [0] * 3
    for n in range(9):
        for offset, coefficient in enumerate((0x0E, 0x38, 0x40), 1):
            working[n + offset] ^= gf(working[n], coefficient)
    return bytes(data + [value ^ mask for value in working[-3:]])


def bptc(data):
    payload = [0, 0, 0] + [bit for value in data for bit in bits(value, 8)]
    matrix = [payload[11*i:11*(i+1)] + bits(parity(payload[11*i:11*(i+1)], ROW), 4)
              for i in range(9)] + [[0]*15 for _ in range(4)]
    for col in range(15):
        check = bits(parity([row[col] for row in matrix[:9]], COLUMN), 4)
        for i, bit in enumerate(check):
            matrix[i+9][col] = bit
    positions = [0] + [bit for row in matrix for bit in row]
    over_air = [0]*196
    for i, bit in enumerate(positions):
        over_air[(181*i)%196] = bit
    return over_air


def cach(slot):
    burst = [0]*24
    for i, bit in zip(TACT_POS, code(8 | (slot<<2), TACT_ROWS, 7), strict=True):
        burst[i] = bit
    return burst


def header(slot, end=False):
    data_type = 2 if end else 1
    payload = bptc(full_lc(*CALLS[slot], 0x99 if end else 0x96))
    slot_type = code(0x10 | data_type, GOLAY_ROWS, 20)
    return cach(slot) + payload[:98] + slot_type[:10] + bits(BS_DATA, 48) + slot_type[10:] + payload[98:]


def ambe(slot):
    # Construct deterministic voiced parameters at different pitches, and
    # then encode the protected channels as AMBE Golay code words.
    pitch = 28 if slot == 0 else 112
    first = (pitch // 8 << 8) | 0x75
    parity_rows = (0x63A, 0x31D, 0x7B4, 0x3DA, 0x1ED, 0x6CC,
                   0x366, 0x1B3, 0x6E3, 0x54B, 0x49F, 0x475)
    protected = first << 11 | parity(bits(first, 12), parity_rows)
    protected = protected << 1 | (protected.bit_count() & 1)
    matrix = [0]*96
    matrix[:24] = bits(protected, 24)[::-1]
    state = first << 4
    for column in reversed(range(23)):
        state = (173 * state + 13849) & 65535
        matrix[24+column] = state >> 15
    if slot:
        matrix[48:59] = bits(0x04F, 11)
        matrix[72:86] = bits(0x1F3, 14)
    else:
        matrix[72+12] = 1
    matrix[81:84] = bits(pitch & 7, 3)[::-1]
    return [matrix[value] for pair in zip(VOICE_TOP, VOICE_BOTTOM, strict=True) for value in pair]


def burst(slot, number):
    payload = ambe(slot)*3
    if number == 0:
        centre = bits(BS_VOICE, 48)
    else:
        lcss = (1, 3, 3, 2, 0)[number-1]
        emb = code(8 | lcss, QR, 16)
        data = embedded(slot)[32*(number-1):32*number] if lcss else [0]*32
        centre = emb[:8] + data + emb[8:]
    return cach(slot) + payload[:108] + centre + payload[108:]


def embedded(slot):
    message = full_lc(*CALLS[slot], 0)[:9]
    payload = [bit for value in message for bit in bits(value, 8)]
    checksum = bits(sum(message) % 31, 5)
    matrix = []
    index = 0
    for row in range(7):
        width = 11 if row < 2 else 10
        data = payload[index:index+width]
        index += width
        if row >= 2:
            data.append(checksum[row-2])
        matrix.append(data + bits(parity(data, EMB_ROW), 5))
    matrix.append([sum(column) % 2 for column in zip(*matrix)])
    return [bit for column in zip(*matrix) for bit in column]


def superframe():
    result = header(0)+header(1)+header(0)+header(1)
    for _ in range(2):
        for frame in range(6):
            result += burst(0, frame)+burst(1, frame)
    return result+header(0,True)+header(1,True)


def samples(rate, offset=0, invert=False):
    if rate % 4800:
        raise ValueError('sample rate must be a multiple of 4800')
    step = rate//4800
    labels = np.asarray(superframe()).reshape(-1,2)
    symbols = np.asarray([648,1944,-648,-1944])[2*labels[:,0]+labels[:,1]]
    if invert:
        symbols = -symbols
    t = np.arange(-5*step, 5*step+1)/step
    beta = .2
    h = np.empty_like(t)
    zero = t == 0
    singular = np.isclose(abs(t), 1/(4*beta))
    ordinary = ~(zero | singular)
    x = t[ordinary]
    h[ordinary] = (np.sin(np.pi*x*(1-beta)) + 4*beta*x*np.cos(np.pi*x*(1+beta))) / (np.pi*x*(1-(4*beta*x)**2))
    h[zero] = 1+beta*(4/np.pi-1)
    h[singular] = beta/np.sqrt(2)*((1+2/np.pi)*np.sin(np.pi/(4*beta)) + (1-2/np.pi)*np.cos(np.pi/(4*beta)))
    up = np.zeros(len(symbols)*step)
    up[::step] = symbols
    padded = np.pad(up,len(h)//2,mode='wrap')
    deviation = fftconvolve(padded, h, mode='same')[len(h)//2:-len(h)//2+1]
    deviation += offset
    deviation -= (deviation.sum()/rate-round(deviation.sum()/rate))*rate/len(deviation)
    phase = np.cumsum(deviation)*2*np.pi/rate
    iq = np.empty((len(phase),2),dtype='<i2')
    iq[:,0] = np.rint(19000*np.cos(phase)).astype('<i2')
    iq[:,1] = np.rint(19000*np.sin(phase)).astype('<i2')
    return iq, deviation


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--rate', type=int, default=2_400_000)
    parser.add_argument('--offset-hz', type=float, default=0)
    parser.add_argument('--invert', action='store_true')
    args = parser.parse_args()
    iq, _ = samples(args.rate,args.offset_hz,args.invert)
    iq.tofile(args.output)
    print(f'{len(iq)/args.rate:.3f} seconds, {args.rate} samples/s, slot IDs {CALLS}')


if __name__ == '__main__':
    main()
