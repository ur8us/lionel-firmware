#!/usr/bin/env python3
"""Program Lionel over SWD while holding the speaker amplifier in shutdown."""

import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile

from build_firmware import validate_uf2


MUTE_AMPLIFIER = """
proc lionel_stop_dma {} {
    # A debug core reset can leave the old image's DMA running across boot.
    # Disable chains before aborting so they cannot restart another channel.
    for {set channel 0} {$channel < 16} {incr channel} {
        set control [expr {0x50000010 + 64 * $channel}]
        set word [lindex [read_memory $control 32 1] 0]
        write_memory $control 32 [list [expr {$word & ~1}]]
    }
    write_memory 0x50000464 32 {0xffff}
    for {set attempt 0} {$attempt < 50} {incr attempt} {
        if {[lindex [read_memory 0x50000464 32 1] 0] == 0} {
            echo "Lionel DMA stopped before programming"
            return
        }
        sleep 1
    }
    error "Lionel DMA did not stop"
}

proc lionel_mute_speaker {} {
    # GPIO0_CTRL. Force OUTOVER low and OEOVER enabled.
    set control [lindex [read_memory 0x40028004 32 1] 0]
    write_memory 0x40028004 32 [list [expr {($control & ~0xf000) | 0xe000}]]
    # PADS_BANK0_GPIO0. Remove isolation, output disable and pull-up.
    # Enable the pad input for readback, and keep the pulldown enabled.
    set pad [lindex [read_memory 0x40038004 32 1] 0]
    write_memory 0x40038004 32 [list [expr {($pad & ~0x188) | 0x44}]]
    lionel_check_speaker_muted
}

proc lionel_check_speaker_muted {} {
    set status [lindex [read_memory 0x40028000 32 1] 0]
    # OETOPAD set, OUTTOPAD and INFROMPAD clear.
    if {($status & 0x22200) != 0x2000} {
        error "Lionel speaker enable did not read back low"
    }
    echo "Lionel speaker amplifier held in shutdown"
}

proc lionel_mute_after_reset {} {
    # A reset may leave IO_BANK0 and PADS_BANK0 held in reset. Release
    # just those two blocks so GPIO0 can drive low while the core is halted.
    write_memory 0x40023000 32 {0x240}
    sleep 1
    set done [lindex [read_memory 0x40020008 32 1] 0]
    if {($done & 0x240) != 0x240} {
        error "Lionel GPIO banks are still in reset"
    }
    lionel_mute_speaker
}
"""


def tcl_path(path):
    return '"' + "".join(
        "\\" + ch if ch in '\\$"[]' else ch for ch in str(path)
    ) + '"'


def main():
    pico_openocd = Path.home() / ".pico-sdk/openocd/0.12.0+dev/openocd"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("elf", type=Path, help="Lionel ELF produced by build_firmware.py")
    parser.add_argument("--openocd", default=str(pico_openocd) if pico_openocd.is_file() else None)
    parser.add_argument("--scripts", type=Path, help="OpenOCD scripts directory")
    args = parser.parse_args()
    openocd = args.openocd or shutil.which("openocd")
    if not openocd:
        parser.error("OpenOCD with RP2350 support is required")
    elf = args.elf.expanduser().resolve(strict=True)
    with tempfile.TemporaryDirectory(prefix="lionel-flash-") as tmp:
        # Verify the actual ELF payload fits the receiver's program flash.
        uf2 = Path(tmp) / "verify.uf2"
        subprocess.run(["picotool", "uf2", "convert", str(elf), str(uf2)], check=True)
        validate_uf2(uf2.read_bytes())
    scripts = args.scripts or Path(openocd).parent / "scripts"
    command = [openocd]
    if scripts.is_dir() or args.scripts is not None:
        command += ["-s", str(scripts)]
    command += [
        "-f", "interface/cmsis-dap.cfg",
        "-c", "set USE_CORE cm0",
        "-f", "target/rp2350.cfg",
        "-c", "adapter speed 2000",
        "-c", "gdb port disabled; tcl port disabled; telnet port disabled",
        "-c", MUTE_AMPLIFIER,
        "-c", "init",
        # Shutdown takes about 80 ms. Give the amp time before disturbing I²S.
        "-c", "lionel_mute_speaker; sleep 120",
        "-c", "poll",
        "-c", "halt",
        "-c", "lionel_stop_dma",
        "-c", "reset halt; sleep 300; lionel_mute_after_reset",
        "-c", f"flash write_image erase {tcl_path(elf)}",
        "-c", f"verify_image {tcl_path(elf)}",
        "-c", "lionel_check_speaker_muted; reset run; shutdown",
    ]
    subprocess.run(command, check=True, timeout=90)


if __name__ == "__main__":
    main()
