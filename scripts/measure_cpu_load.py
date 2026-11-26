#!/usr/bin/env python3
"""Sample both running Cortex-M33 cores through a connected SWD probe."""

import argparse
import json
import shutil
import subprocess
import time
from pathlib import Path


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--openocd", type=Path, help="OpenOCD executable with RP2350 support")
    parser.add_argument("--scripts", type=Path, help="OpenOCD script directory")
    parser.add_argument("--elf", type=Path, help="matching Lionel ELF to also measure the receive-DSP share")
    parser.add_argument("--samples", type=int, default=1200, help="sample pairs to read")
    parser.add_argument("--seed", type=int, default=601, help="seed for sampling jitter")
    args = parser.parse_args()
    if not 1 <= args.samples <= 20_000:
        parser.error("--samples must be between 1 and 20000")
    if args.openocd is None:
        bundled = sorted((Path.home() / ".pico-sdk" / "openocd").glob("*/openocd"))
        executable = shutil.which("openocd")
        if bundled and args.scripts is None:
            args.openocd = bundled[-1]
            args.scripts = args.openocd.parent / "scripts"
        elif executable:
            args.openocd = Path(executable)
        else:
            parser.error("OpenOCD is required")
    return args


def measure(args):
    # DHCSR S_SLEEP/S_HALT/S_LOCKUP are architectural status bits. Read them
    # without halting either core. Vary the interval to avoid sampling at the
    # same phase of a periodic DSP or USB workload.
    dsp_begin = ""
    dsp_end = ""
    if args.elf:
        symbols = subprocess.check_output(
            ["arm-none-eabi-nm", "--demangle=rust", str(args.elf)], text=True,
        )
        address = next((f"0x{row.split()[0]}" for row in symbols.splitlines()
                        if row.endswith(" lionel::DSP_BLOCK_US_TOTAL")), None)
        if address is None:
            raise ValueError("the ELF has no Lionel receive-DSP counter")
        dsp_begin = f"""
targets rp2350.cm0
set dsp_start [lindex [read_memory {address} 32 1] 0]
set start_ms [clock milliseconds]
"""
        dsp_end = f"""
set elapsed_ms [expr {{[clock milliseconds] - $start_ms}}]
targets rp2350.cm0
set dsp_end [lindex [read_memory {address} 32 1] 0]
echo "LIONEL_DSP [expr {{($dsp_end - $dsp_start) & 0xffffffff}}] $elapsed_ms"
"""
    program = f"""
set seed {args.seed & 0x7fffffff}
set idle {{0 0}}
set unavailable {{0 0}}
{dsp_begin}
for {{set i 0}} {{$i < {args.samples}}} {{incr i}} {{
    set seed [expr {{($seed * 1103515245 + 12345) & 0x7fffffff}}]
    foreach core [expr {{($seed & 0x10000) == 0 ? "0 1" : "1 0"}}] {{
        targets rp2350.cm$core
        set status [lindex [read_memory 0xe000edf0 32 1] 0]
        if {{($status & 0xa0000) != 0}} {{
            lset unavailable $core [expr {{[lindex $unavailable $core] + 1}}]
        }} elseif {{($status & 0x40000) != 0}} {{
            lset idle $core [expr {{[lindex $idle $core] + 1}}]
        }}
    }}
    sleep [expr {{1 + (($seed >> 12) % 5)}}]
}}
{dsp_end}
echo "LIONEL_LOAD $idle $unavailable"
"""
    command = [str(args.openocd)]
    if args.scripts:
        command += ["-s", str(args.scripts)]
    command += [
        "-f", "interface/cmsis-dap.cfg", "-f", "target/rp2350.cfg",
        "-c", "adapter speed 4000", "-c", "gdb port disabled",
        "-c", "tcl port disabled", "-c", "telnet port disabled",
        "-c", "init", "-c", program, "-c", "shutdown",
    ]
    started = time.monotonic()
    result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, timeout=args.samples * 0.02 + 10)
    elapsed = time.monotonic() - started
    marker = next((line for line in result.stdout.splitlines() if line.startswith("LIONEL_LOAD ")), "")
    if result.returncode != 0 or not marker:
        raise RuntimeError(result.stdout)
    idle0, idle1, unavailable0, unavailable1 = map(int, marker.split()[1:])
    cores = []
    for core, (idle, unavailable) in enumerate(zip((idle0, idle1), (unavailable0, unavailable1))):
        awake = args.samples - idle - unavailable
        cores.append({
            "core": core,
            "awake": awake,
            "sleeping": idle,
            "halted_or_locked": unavailable,
            "busy_percent": round(100 * awake / args.samples, 1) if unavailable == 0 else None,
        })
    report = {"sample_pairs": args.samples, "seconds": round(elapsed, 2), "cores": cores}
    dsp = next((line for line in result.stdout.splitlines() if line.startswith("LIONEL_DSP ")), "")
    if dsp:
        dsp_us, elapsed_ms = map(int, dsp.split()[1:])
        report["core0_rx_dsp_wall_percent"] = round(dsp_us / (10 * elapsed_ms), 1)
    return report


if __name__ == "__main__":
    print(json.dumps(measure(arguments()), indent=2))
