#!/usr/bin/env python3
"""Build, validate and package a Lionel firmware image."""
import hashlib
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import time
from pathlib import Path

FLASH_START = 0x10000000
SETTINGS_START = FLASH_START + 16 * 1024 * 1024 - 8192
RP2350_ARM_S_FAMILY = 0xE48BFF59
RECEIVER_STACK_TOP = 0x20082000


def usb_identity(environ):
    vid, pid = (environ.get("LIONEL_USB_VID"), environ.get("LIONEL_USB_PID"))
    if vid is None and pid is None:
        return 0xc0de, 0x091a
    if vid is None or pid is None:
        raise ValueError("LIONEL_USB_VID and LIONEL_USB_PID must be set together")
    result = []
    for name, value in (("LIONEL_USB_VID", vid), ("LIONEL_USB_PID", pid)):
        if re.fullmatch(r"0x[0-9a-fA-F]+", value):
            number = int(value[2:], 16)
        elif re.fullmatch(r"\+?[0-9]+", value):
            number = int(value, 10)
        else:
            raise ValueError(f"{name} must be a decimal or 0x-prefixed 16-bit integer")
        if not 0 < number < 65535:
            raise ValueError(f"{name} must be between 1 and 65534")
        result.append(number)
    return tuple(result)


def source_hash(root):
    """Hash paths and bytes of source, lockfile, build scripts and toolchain config."""
    files = [root / name for name in ("Cargo.toml", "Cargo.lock", "rust-toolchain.toml")]
    for name in (".cargo", "firmware", "host", "scripts", "third_party"):
        files.extend(path for path in (root / name).rglob("*")
                     if path.is_file() and "__pycache__" not in path.parts and path.suffix != ".pyc")
    digest = hashlib.sha256()
    for path in sorted(files, key=lambda item: item.relative_to(root).as_posix()):
        name = path.relative_to(root).as_posix().encode()
        content = path.read_bytes()
        digest.update(len(name).to_bytes(4, "little"))
        digest.update(name)
        digest.update(len(content).to_bytes(8, "little"))
        digest.update(content)
    return digest.hexdigest()


def cargo_executable(messages, manifest_path, *, required=True):
    """Find Cargo's actual Lionel binary, including custom target directories."""
    matches = set()
    for line in messages.splitlines():
        try:
            message = json.loads(line)
        except json.JSONDecodeError:
            continue
        if message.get("reason") == "compiler-message":
            rendered = message.get("message", {}).get("rendered")
            if rendered:
                sys.stderr.write(rendered)
        if (message.get("reason") == "compiler-artifact"
                and message.get("manifest_path") == str(manifest_path)
                and message.get("target", {}).get("name") == "lionel"
                and "bin" in message.get("target", {}).get("kind", [])
                and message.get("executable")):
            matches.add(message["executable"])
    if not required and not matches:
        return None
    if len(matches) != 1:
        raise RuntimeError("Cargo did not report exactly one Lionel executable")
    return Path(matches.pop())


def validate_uf2(data):
    """Reject malformed/wrong-family blocks, overlapping writes and settings erasure."""
    if not data or len(data) % 512:
        raise ValueError("UF2 length is not a nonempty multiple of 512")
    total = len(data) // 512
    numbers = set()
    intervals = []
    for index in range(total):
        block = data[index * 512:(index + 1) * 512]
        magic0, magic1, flags, address, size, number, declared, family = struct.unpack_from("<8I", block)
        if (magic0, magic1, struct.unpack_from("<I", block, 508)[0]) != (0x0A324655, 0x9E5D5157, 0x0AB16F30):
            raise ValueError(f"UF2 block {index} has an invalid magic value")
        if flags & 1 or not flags & 0x2000 or family != RP2350_ARM_S_FAMILY:
            raise ValueError(f"UF2 block {index} is not RP2350 secure ARM flash data")
        if not 0 < size <= 476 or declared != total or number >= total or number in numbers:
            raise ValueError(f"UF2 block {index} has an invalid length or sequence number")
        if address < FLASH_START or address + size > SETTINGS_START:
            raise ValueError(f"UF2 block {index} is outside code flash or overlaps settings")
        if address == FLASH_START and (size < 4 or struct.unpack_from("<I", block, 32)[0] != RECEIVER_STACK_TOP):
            raise ValueError("UF2 initial stack pointer is outside the Lionel receiver RAM layout")
        numbers.add(number)
        intervals.append((address, address + size))
    intervals.sort()
    if intervals[0][0] != FLASH_START or any(a[1] > b[0] for a, b in zip(intervals, intervals[1:])):
        raise ValueError("UF2 does not start at flash base or has overlapping writes")
    return {"blocks": total, "flash_first": hex(intervals[0][0]),
            "flash_end_exclusive": hex(max(end for _, end in intervals)),
            "settings_first": hex(SETTINGS_START), "family_id": hex(RP2350_ARM_S_FAMILY),
            "initial_stack": hex(RECEIVER_STACK_TOP)}


def build_variant(environ):
    requested_drm = environ.get("LIONEL_DRM")
    basic_requested = environ.get("LIONEL_BASIC_RECEIVER") == "1"
    drm = requested_drm if requested_drm is not None else "off"
    drm_features = {"off": (), "receive": ("drm-sd",), "audio": ("drm-hf-audio",)}
    if drm not in drm_features:
        raise ValueError("LIONEL_DRM must be off, receive or audio")
    clock_mhz = environ.get("LIONEL_CLOCK_MHZ", "150")
    if clock_mhz not in ("150", "180", "240", "252", "288"):
        raise ValueError("LIONEL_CLOCK_MHZ must be 150, 180, 240, 252 or 288")
    codec2 = bool(environ.get("LIONEL_CODEC2_LIB_DIR"))
    js8_dictionary = bool(environ.get("LIONEL_JS8_SOURCE"))
    basic = basic_requested and drm == "off" and not codec2 and not js8_dictionary
    if basic:
        directory = "lionel-basic"
    elif drm == "off" and requested_drm is not None:
        directory = "lionel-full"
    elif drm != "off":
        directory = "drm-" + drm
    else:
        directory = ""
    if codec2 or js8_dictionary:
        suffix = ("-freedv" if codec2 else "") + ("-js8" if js8_dictionary else "")
        directory = ("lionel" if drm == "off" else directory) + suffix
    if clock_mhz != "150":
        directory = f"{directory or 'lionel'}-{clock_mhz}mhz"
    features = ["device", "board-lionel", *drm_features[drm]]
    if basic:
        features.append("basic-receiver")
    elif drm == "off":
        features.append("usb-drive")
    if codec2:
        features.append("freedv")
    return directory, features, drm, clock_mhz, basic, codec2, js8_dictionary


def main():
    root = Path(__file__).resolve().parents[1]
    vid, pid = usb_identity(os.environ)
    directory, features, drm, clock_mhz, basic, codec2, js8_dictionary = build_variant(os.environ)
    artifacts = root / "artifacts" / directory
    artifacts.mkdir(parents=True, exist_ok=True)
    (artifacts / "build.json").unlink(missing_ok=True)
    before = source_hash(root)
    linker_map = artifacts / "lionel.map"
    build_env = os.environ.copy()
    build_env["LIONEL_CLOCK_MHZ"] = clock_mhz
    build_env.setdefault("SOURCE_DATE_EPOCH", str(int(time.time())))
    build = subprocess.run(
        [
            "cargo", "rustc", "--locked", "--release", "--message-format=json-render-diagnostics", "-p", "astra918-firmware",
            "--bin", "lionel", "--target", "thumbv8m.main-none-eabihf",
            "--features", ",".join(features), "--",
            "-C", f"link-arg=-Map={linker_map}",
        ],
        cwd=root,
        env=build_env,
        stdout=subprocess.PIPE,
        text=True,
    )
    executable = cargo_executable(build.stdout, root / "firmware/Cargo.toml", required=build.returncode == 0)
    build.check_returncode()
    elf = artifacts / "lionel.elf"
    uf2 = artifacts / "lionel.uf2"
    shutil.copy2(executable, elf)
    subprocess.run(["picotool", "uf2", "convert", str(elf), str(uf2)], check=True)
    uf2_info = validate_uf2(uf2.read_bytes())
    subprocess.run(["picotool", "info", "-a", str(elf)], check=True)
    if source_hash(root) != before:
        raise RuntimeError("Source changed during the build; refusing to create a manifest")
    revision = subprocess.run(
        ["git", "rev-parse", "HEAD"], cwd=root, text=True, capture_output=True,
    )
    dirty = subprocess.run(
        ["git", "status", "--porcelain"], cwd=root, text=True, capture_output=True,
    )
    manifest = {
        "board": "lionel",
        "drm": drm,
        "codec2": codec2,
        "js8_dictionary": js8_dictionary,
        "target": "thumbv8m.main-none-eabihf",
        "basic_receiver": basic,
        "features": features,
        "system_clock_hz": int(clock_mhz) * 1_000_000,
        "usb_vid": f"0x{vid:04x}",
        "usb_pid": f"0x{pid:04x}",
        "hardware_tested": False,
        "source_revision": revision.stdout.strip() if revision.returncode == 0 else None,
        "dirty": bool(dirty.stdout) if dirty.returncode == 0 else None,
        "source_sha256": before,
        "rustc": subprocess.check_output(["rustc", "--version"], cwd=root, text=True).strip(),
        "uf2_validation": uf2_info,
        "sha256": {
            path.name: hashlib.sha256(path.read_bytes()).hexdigest()
            for path in (elf, uf2, linker_map)
        },
    }
    (artifacts / "build.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(uf2)


if __name__ == "__main__":
    main()
