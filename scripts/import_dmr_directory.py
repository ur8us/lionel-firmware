#!/usr/bin/env python3
"""Prepare a private Lionel DMR directory on a mounted FAT16/FAT32 card."""
import argparse
import csv
import json
import os
from pathlib import Path
import struct
import unicodedata
import zlib

ALPHABET = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789/-"


def u24(value):
    return value.to_bytes(3, "little")


def radio_id(value):
    value = int(value)
    if not 0 < value <= 0xFFFFFF:
        raise ValueError(f"DMR ID out of range: {value}")
    return value


def read_callsigns(path):
    records = {}
    with path.open(encoding="utf-8-sig", newline="") as file:
        for row in csv.DictReader(file):
            name = row["CALLSIGN"].strip().upper()
            if not name:
                continue
            if len(name) > 9 or any(character not in ALPHABET for character in name):
                raise ValueError(f"Unsupported callsign: {name!r}")
            packed = 0
            for character in reversed(name):
                packed = packed * 39 + ALPHABET.index(character) + 1
            records[radio_id(row["RADIO_ID"])] = packed
    if not 0 < len(records) <= 400_000:
        raise ValueError(f"Unsupported callsign count: {len(records)}")
    return records


def read_talkgroups(path):
    records = {}
    punctuation = str.maketrans({"Ð": "D", "ð": "d", "Ø": "O", "ø": "o", "ł": "l", "–": "-", "—": "-"})
    for number, title in json.loads(path.read_text(encoding="utf-8")).items():
        folded = unicodedata.normalize("NFKD", title.translate(punctuation))
        title = " ".join(folded.encode("ascii", "ignore").decode().split())
        title = "".join(c for c in title if " " <= c <= "~")
        if title:
            records[radio_id(number)] = title[:48].encode("ascii")
    if not 0 < len(records) <= 8_192:
        raise ValueError(f"Unsupported talkgroup count: {len(records)}")
    return records


def save(directory, filename, magic, count, payload):
    output = directory / filename
    temporary = output.with_suffix(".TMP")
    with temporary.open("xb") as file:
        try:
            file.write(struct.pack("<4sIII", magic, count, len(payload), zlib.crc32(payload)))
            file.write(payload)
            file.flush()
            os.fsync(file.fileno())
        except BaseException:
            temporary.unlink()
            raise
    temporary.replace(output)
    print(f"{output}: {count:,} entries, {len(payload) + 16:,} bytes")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("radioid", type=Path, help="RadioID personal user.csv export")
    parser.add_argument("talkgroups", type=Path, help="BrandMeister v2/talkgroup JSON")
    parser.add_argument("destination", type=Path, help="mounted card root or output directory")
    args = parser.parse_args()
    callsigns = read_callsigns(args.radioid)
    groups = read_talkgroups(args.talkgroups)
    calls = b"".join(u24(i) + code.to_bytes(6, "little") for i, code in sorted(callsigns.items()))
    index, strings = bytearray(), bytearray()
    for i, name in sorted(groups.items()):
        index.extend(u24(i) + u24(len(strings)))
        strings.append(len(name))
        strings.extend(name)
    save(args.destination, "DMRID.BIN", b"LID1", len(callsigns), calls)
    save(args.destination, "DMRTG.BIN", b"LTG1", len(groups), index + strings)


if __name__ == "__main__":
    main()
