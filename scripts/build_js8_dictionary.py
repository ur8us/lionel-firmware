#!/usr/bin/env python3
"""Pack the pinned JS8Call protocol dictionary for direct flash lookup."""

import ast
from pathlib import Path
import re
import sys


def main():
    source, output = map(Path, sys.argv[1:])
    rows = re.findall(r'\{\s*"((?:[^"\\]|\\.)*)"\s*(?:/\*[^*]*\*/\s*)?,\s*(\d+)\s*,\s*(\d+)\s*\}',
                      source.read_text(encoding="utf-8"))
    count = 262_144
    words = [None] * count
    for value, _, raw_index in rows:
        index = int(raw_index)
        if words[index] is not None:
            raise ValueError(f"duplicate dictionary index {index}")
        words[index] = ast.literal_eval('"' + value + '"').encode("utf-8")
    if any(word is None for word in words):
        raise ValueError(f"{source} does not contain the full protocol dictionary")

    offsets = bytearray()
    contents = bytearray()
    for word in words:
        offsets.extend(len(contents).to_bytes(3, "little"))
        contents.extend(word)
    offsets.extend(len(contents).to_bytes(3, "little"))
    output.write_bytes(offsets + contents)


if __name__ == "__main__":
    main()
